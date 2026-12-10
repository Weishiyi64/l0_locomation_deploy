#!/usr/bin/env python3
"""Select a target-specific OTA package and send it over TCP or UART."""

from __future__ import annotations

import argparse
import contextlib
import errno
import hashlib
import math
import re
import secrets
import socket
import struct
import sys
import time
import zlib
from pathlib import Path


MAGIC = b"HPMOTA1\n"
DEFAULT_HOST = "192.168.1.10"
OTA_DIR = Path(__file__).resolve().parents[2] / "ota"
PROGRESS_WIDTH = 30


BOOT_QUERY = b"HPMVER1\n"
SLOTS = {"hpm6e80": (0x44000, 0x144000), "hpm5151": (0x44000, 0x84000)}
STATUS = re.compile(rb"HPM_BOOT1 running=0x([0-9a-f]+) boot=([12]) version=([^\s]+) "
                    rb"package_version=([0-9]+) sha256=([0-9a-f]{64})\n")


class BootUnconfirmed(RuntimeError):
    """The writer verified the image, but the running App was not confirmed."""


def target_slot(receipt, board):
    match = re.fullmatch(rb"OTA_SLOT:0x([0-9a-f]+)\n", receipt)
    if not match or int(match[1], 16) not in SLOTS[board]:
        raise BootUnconfirmed(f"设备返回了无效的写入槽位: {receipt!r}")
    return int(match[1], 16)


def read_status(read, deadline):
    # The 5151 shares UART0 with binary tactile telemetry. Keep only a bounded window.
    data = bytearray()
    while time.monotonic() < deadline:
        byte = read(max(0.001, deadline - time.monotonic()))
        if not byte:
            continue
        data.extend(byte)
        if len(data) > 512:
            del data[:-512]
        if byte == b"\n":
            start = data.rfind(b"HPM_BOOT1 ")
            if start >= 0:
                return bytes(data[start:])
            if b"OTA_ERR:" in data:
                raise ValueError(bytes(data[-64:]))
            data.clear()
    raise TimeoutError("未收到新版 App 的 HPM_BOOT1 应答")


def tcp_status(host, port, deadline):
    with socket.create_connection((host, port), timeout=max(0.001, deadline - time.monotonic())) as sock:
        sock.sendall(BOOT_QUERY)

        def read(remaining):
            sock.settimeout(remaining)
            byte = sock.recv(1)
            if not byte:
                raise ConnectionError("TCP 已关闭")
            return byte

        return read_status(read, deadline)


def serial_status(serial_port, deadline):
    with serial_port() as port:
        print(f"串口 {port.name} 已打开，查询 HPM5151 运行镜像...", flush=True)
        port.reset_input_buffer()
        port.write_timeout = max(0.001, deadline - time.monotonic())
        port.write(BOOT_QUERY)

        def read(remaining):
            port.timeout = min(0.1, remaining)
            return port.read(1)

        return read_status(read, deadline)


def confirm_boot(board, package, written_slot, timeout, probe, *, query_only=False):
    compare_package = query_only and package is not None
    if compare_package:
        digest = hashlib.sha256(package).hexdigest()
        package_version = struct.unpack_from("<I", package, 16)[0]
        label = "hpm6e80_core0" if board == "hpm6e80" else "hpm5151"
        version = re.search(rb"\[VERSION\] " + label.encode() + rb" version=([^\s\x00]+)[\r\n]",
                            package[4096:])
    action = "查询当前运行镜像" if query_only else "等待重启并读取当前版本"
    destination = f"，本次写入槽 0x{written_slot:x}" if written_slot is not None else ""
    print(f"{board} {action}{destination}，最多 {timeout:g} 秒...", flush=True)
    deadline = time.monotonic() + timeout
    last = ""
    next_report = 0
    while time.monotonic() < deadline:
        try:
            reply = probe(min(deadline, time.monotonic() + 2.0))
            match = STATUS.fullmatch(reply)
            if not match:
                raise ValueError(f"无效的启动应答: {reply!r}")
            addr, slot = int(match[1], 16), int(match[2])
            if addr != SLOTS[board][slot - 1]:
                raise ValueError(f"App{slot} 槽位地址无效: 0x{addr:x}")
            if compare_package and (int(match[4]) != package_version or match[5].decode() != digest
                                    or (version and match[3] != version[1])):
                raise ValueError(f"运行镜像与所选包不匹配: {reply.decode('ascii', 'replace').strip()}")
            result = "BOOT_STATUS" if query_only and not compare_package else "BOOT_CONFIRMED"
            print(f"{result} running=0x{addr:x}, boot={slot}, version={match[3].decode('ascii')}, "
                  f"sha256={match[5].decode('ascii')}", flush=True)
            return
        except (OSError, ValueError) as exc:
            reason = str(exc) or type(exc).__name__
            now = time.monotonic()
            # During a TCP reboot the initial waiting message covers temporary link loss.
            reboot_link_down = (board == "hpm6e80" and not query_only and isinstance(exc, OSError)
                                and (isinstance(exc, (ConnectionError, TimeoutError))
                                     or exc.errno in (errno.EHOSTUNREACH, errno.ENETUNREACH, errno.ENETDOWN)))
            if not reboot_link_down and (reason != last or now >= next_report):
                print(f"{board} 尚未确认：{reason}", flush=True)
                next_report = now + 5
            last = reason
        time.sleep(max(0, min(0.4, deadline - time.monotonic())))
    raise BootUnconfirmed(f"启动未确认（{board}）：{last}。未重发升级包。")


def default_package(target: str) -> Path:
    folder = OTA_DIR / target
    number = r"(0|[1-9][0-9]*)"
    prefix = f"update_sign_{target}_"
    pattern = re.compile(prefix + "_".join([number] * 3) + r"(?:_(dev|rc)([1-9][0-9]*))?\.bin")
    candidates = []
    for path in folder.glob(f"{prefix}*.bin"):
        match = pattern.fullmatch(path.name)
        if match and path.is_file():
            major, minor, patch, stage, sequence = match.groups()
            key = (int(major), int(minor), int(patch), {None: 2, "rc": 1, "dev": 0}[stage],
                   int(sequence or 0))
            candidates.append((key, path))
    if not candidates:
        raise FileNotFoundError(f"{folder} 中没有匹配的 OTA 升级包（例如 {prefix}1_1_0_dev1.bin）")
    selected = max(candidates)[1]
    print(f"默认 OTA 包: {selected}", flush=True)
    return selected


def recv_line(sock: socket.socket) -> bytes:
    data = bytearray()
    while len(data) < 128:
        chunk = sock.recv(1)
        if not chunk:
            break
        data += chunk
        if chunk == b"\n":
            break
    return bytes(data)


def legacy_main(argv=None, *, image=None) -> int:
    parser = argparse.ArgumentParser(description="Send a full HPM OTA package")
    parser.add_argument("host", nargs="?", default=DEFAULT_HOST)
    parser.add_argument("package", nargs="?", type=Path)
    parser.add_argument("--port", type=int, default=5001)
    parser.add_argument("--chunk", type=int, default=4096)
    parser.add_argument("--timeout", type=float, default=60.0)
    parser.add_argument("--boot-timeout", type=float, default=30.0)
    parser.add_argument("--query", action="store_true", help="只读查询当前 App，可指定升级包核对")
    args = parser.parse_args(argv)

    if not math.isfinite(args.boot_timeout) or args.boot_timeout <= 0:
        parser.error("--boot-timeout 必须为有限正数")
    if args.chunk <= 0:
        parser.error("--chunk 必须大于 0")
    from hpm_serial_ota import validate_package
    if args.package is None and not args.query:
        args.package = default_package("hpm6e80")
    if image is None and args.package is not None:
        image = args.package.read_bytes()
    if image is not None:
        validate_package(image, 0x6750, 0x100000)

    def probe(deadline):
        return tcp_status(args.host, args.port, deadline)

    if args.query:
        confirm_boot("hpm6e80", image, None, args.boot_timeout, probe, query_only=True)
        return 0

    package_size = len(image)
    with socket.create_connection((args.host, args.port), timeout=args.timeout) as sock:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.settimeout(args.timeout)
        sock.sendall(MAGIC)
        print("已连接，等待 OTA_ENTERED...", flush=True)
        entered = recv_line(sock)
        if entered != b"OTA_ENTERED\n":
            raise RuntimeError(f"设备未进入 OTA: {entered!r}")
        print("OTA_ENTERED，等待 OTA_READY...", flush=True)
        ready = recv_line(sock)
        if ready != b"OTA_READY\n":
            raise RuntimeError(f"设备未准备 OTA: {ready!r}")
        print("OTA_READY", flush=True)

        sent = 0
        while sent < package_size:
            chunk = image[sent:sent + args.chunk]
            sock.sendall(chunk)
            sent += len(chunk)
            ratio = sent / package_size if package_size else 1
            filled = int(PROGRESS_WIDTH * ratio)
            bar = "=" * filled + "-" * (PROGRESS_WIDTH - filled)
            print(
                f"\r发送 [{bar}] {ratio:6.2%} {sent}/{package_size} bytes",
                end="",
                flush=True,
            )
        print()

        result = recv_line(sock)
        if result != b"OTA_OK\n":
            raise RuntimeError(f"设备返回失败: {result!r}")
        # New writers include the destination. Older writers reset after OTA_OK.
        print("IMAGE_VERIFIED hpm6e80", flush=True)
        written_slot = None
        try:
            sock.settimeout(min(0.35, args.boot_timeout))
            receipt = recv_line(sock)
        except (TimeoutError, ConnectionResetError):
            receipt = b""
        if receipt:
            written_slot = target_slot(receipt, "hpm6e80")
    confirm_boot("hpm6e80", image, written_slot, args.boot_timeout, probe)
    return 0


# ESP32-P4 application OTA (P4UP v1)
BOARD_ID = 0x50340001
CHIP_ID = 0x12
MAX_PAYLOAD = 1100
BEGIN_WAIT_SECONDS = 30
BUSY_WAIT_SECONDS = 65
HEADER = struct.Struct("<4sBBHIIHH")
HELLO, BEGIN, DATA, END, COMMIT, ABORT, QUERY = 1, 0x30, 0x31, 0x32, 0x33, 0x34, 0x35
ACK, NACK = 0x70, 0x71
ERRORS = ("OK", "BAD_FRAME", "SESSION", "STATE", "LENGTH", "OFFSET", "SEQUENCE",
          "HASH", "FLASH", "TARGET", "BUSY", "TIMEOUT", "OVERFLOW", "NOT_READY")

class DeviceError(RuntimeError):
    def __init__(self, status, detail):
        self.status = status
        name = ERRORS[status] if status < len(ERRORS) else str(status)
        super().__init__(f"P4 NACK: {name}, detail=0x{detail:08x}")

class CommitUncertain(RuntimeError):
    pass

def encode(kind, session, sequence, payload=b""):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("P4 payload too large")
    data = HEADER.pack(b"P4UP", 1, kind, 0, session, sequence, len(payload), 0) + payload
    return data + struct.pack("<I", zlib.crc32(data) & 0xffffffff)

def validate_p4_image(data):
    """Validate an unsigned native application, including checksum/appended SHA."""
    if not 288 <= len(data) <= 0xff0000 or data[0] != 0xe9 or not 1 <= data[1] <= 16:
        raise ValueError("需要当前 OTA 槽可容纳的原生 App .bin，不能发送出厂合并镜像")
    if struct.unpack_from("<H", data, 12)[0] != CHIP_ID:
        raise ValueError("镜像目标不是 ESP32-P4")
    if struct.unpack_from("<I", data, 32)[0] != 0xabcd5432:
        raise ValueError("缺少 App 描述信息：不能发送 bootloader.bin")
    offset, checksum = 24, 0xef
    for _ in range(data[1]):
        if offset + 8 > len(data):
            raise ValueError("镜像段头截断")
        size = struct.unpack_from("<I", data, offset + 4)[0]
        offset += 8
        if size > len(data) - offset:
            raise ValueError("镜像段越界")
        for byte in data[offset:offset + size]:
            checksum ^= byte
        offset += size
    checksum_pos = offset | 15
    if checksum_pos >= len(data) or data[checksum_pos] != checksum:
        raise ValueError("ESP 镜像 checksum 错误")
    end = checksum_pos + 1
    if data[23] not in (0, 1):
        raise ValueError("无效的镜像 hash 标志")
    if data[23]:
        if data[end:end + 32] != hashlib.sha256(data[:end]).digest():
            raise ValueError("ESP 镜像内置 SHA256 错误")
        end += 32
    if end != len(data):
        raise ValueError("镜像包含额外数据；首版仅支持未签名的原生应用")
    return dict(min_rev=struct.unpack_from("<H", data, 15)[0],
                max_rev=struct.unpack_from("<H", data, 17)[0] or 0xffff,
                version=data[48:80].split(b"\0", 1)[0].decode("utf-8", "replace"))

class Channel:
    def __init__(self, stream, network):
        self.stream, self.network, self.buffer = stream, network, bytearray()

    def write(self, data):
        if self.network:
            self.stream.sendall(data)
        else:
            view = memoryview(data)
            while view:
                n = self.stream.write(view)
                if not n:
                    raise TimeoutError("串口写入超时")
                view = view[n:]
            self.stream.flush()

    def read(self, count, timeout):
        if timeout <= 0:
            raise TimeoutError("等待 P4 响应超时")
        if self.network:
            self.stream.settimeout(timeout)
            data = self.stream.recv(count)
            if not data:
                raise ConnectionError("网关连接已关闭")
            return data
        self.stream.timeout = min(timeout, 0.05)
        return self.stream.read(count)

    def frame(self, deadline):
        while True:
            index = self.buffer.find(b"P4UP")
            if index < 0:
                del self.buffer[:-3]
            elif index:
                del self.buffer[:index]
            if self.buffer[:4] == b"P4UP" and len(self.buffer) >= HEADER.size:
                _, version, kind, flags, session, sequence, size, reserved = HEADER.unpack_from(self.buffer)
                if version != 1 or flags or reserved or size > MAX_PAYLOAD:
                    del self.buffer[0]
                    continue
                length = HEADER.size + size + 4
                if len(self.buffer) >= length:
                    raw = bytes(self.buffer[:length])
                    if zlib.crc32(raw[:-4]) & 0xffffffff != struct.unpack_from("<I", raw, length - 4)[0]:
                        del self.buffer[0]
                        continue
                    del self.buffer[:length]
                    return kind, session, sequence, raw[HEADER.size:-4]
            self.buffer.extend(self.read(1024, deadline - time.monotonic()))

@contextlib.contextmanager
def connect(args, *, deadline=None):
    if args.serial:
        print(f"连接 P4 串口 {args.serial}，波特率 {args.baud}...", flush=True)
        try:
            import serial
        except ImportError as exc:
            raise RuntimeError("串口模式需要 pyserial") from exc
        with serial.Serial(args.serial, args.baud, timeout=0.05, write_timeout=2,
                           exclusive=True, rtscts=False, dsrdtr=False) as stream:
            yield Channel(stream, False)
    else:
        print(f"连接 HPM 网关 {args.host}:{args.port}...", flush=True)
        timeout = 5 if deadline is None else min(5, max(0.001, deadline - time.monotonic()))
        with socket.create_connection((args.host, args.port), timeout=timeout) as stream:
            stream.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            channel = Channel(stream, True)
            channel.write(b"ESPOTA1\n")
            line = bytearray()
            handshake_end = time.monotonic() + 5
            if deadline is not None:
                handshake_end = min(handshake_end, deadline)
            while len(line) < 128 and not line.endswith(b"\n"):
                line.extend(channel.read(1, handshake_end - time.monotonic()))
            if line == b"ESP_ERR:BUSY\n":
                raise ConnectionError("HPM 网关忙")
            if line != b"ESP_READY\n":
                raise RuntimeError(f"网关未准备就绪: {bytes(line)!r}")
            print("HPM 网关握手成功 ESP_READY，串口链路待 P4 应答确认", flush=True)
            yield channel

def decode_status(payload):
    if len(payload) != 100:
        raise RuntimeError(f"无效 P4 状态长度: {len(payload)}")
    status, state, offset, detail = struct.unpack_from("<HHII", payload)
    board, chip, revision, slot, running, target, boot = struct.unpack_from("<IHHIIIB", payload, 12)
    return dict(status=status, state=state, offset=offset, detail=detail, board=board,
                chip=chip, revision=revision, slot=slot, running=running, target=target,
                boot=boot, version=payload[36:68].split(b"\0", 1)[0].decode("utf-8", "replace"),
                sha256=payload[68:100])

class Client:
    def __init__(self, channel, timeout=2, retries=3):
        self.channel, self.timeout, self.retries = channel, timeout, retries
        self.session, self.sequence = secrets.randbelow(0xfffffffe) + 1, 0

    def request(self, kind, payload=b"", timeout=None, retries=None, *, boot_wait=False,
                repeat=False):
        if not repeat:
            self.sequence += 1
        frame = encode(kind, self.session, self.sequence, payload)
        attempts = self.retries if retries is None else retries
        for attempt in range(attempts + 1):
            self.channel.write(frame)
            deadline = time.monotonic() + (self.timeout if timeout is None else timeout)
            try:
                while True:
                    response, session, sequence, body = self.channel.frame(deadline)
                    if session != self.session or sequence != self.sequence:
                        continue
                    if response not in (ACK, NACK):
                        raise RuntimeError(f"无效响应类型: {response}")
                    info = decode_status(body)
                    if response == NACK or info["status"]:
                        raise DeviceError(info["status"], info["detail"])
                    return info
            except TimeoutError as exc:
                if not boot_wait and kind != BEGIN:
                    print(f"P4 应答超时：命令=0x{kind:02x}，第 {attempt + 1}/{attempts + 1} 次", flush=True)
                if attempt == attempts:
                    message = ("暂未收到 P4 启动应答" if boot_wait else
                               "未收到匹配的 P4 应答；请检查两端串口配置、收发和接线")
                    raise TimeoutError(message) from exc
        raise AssertionError("unreachable")

@contextlib.contextmanager
def open_p4_session(args, opener, kind, payload=b"", timeout=None):
    """Reconnect a dropped gateway only during the initial HELLO or QUERY."""
    for attempt in range(args.retries + 1):
        with opener(args) as channel:
            client = Client(channel, args.timeout, args.retries)
            try:
                info = client.request(kind, payload, timeout=timeout)
            except ConnectionError as exc:
                if args.serial or attempt == args.retries:
                    raise
                print(f"P4 首次应答前连接断开（{exc}），"
                      f"准备第 {attempt + 1}/{args.retries} 次重连", flush=True)
            else:
                yield client, info
                return
        time.sleep(0.25)


def query_p4(args, image=None):
    size = len(image) if image is not None else 0
    timeout = max(30, args.timeout) if image is not None else args.timeout
    print(f"发送 P4 QUERY，每次等待 {timeout:g} 秒，每条连接最多 {args.retries + 1} 次...", flush=True)
    with open_p4_session(args, connect, QUERY, struct.pack("<I", size), timeout) as (_, info):
        print(f"QUERY board=0x{info['board']:x} revision={info['revision']} "
              f"version={info['version']} running=0x{info['running']:x} "
              f"boot={info['boot']} ota={info['state']} offset={info['offset']}")
        if image is not None:
            matches = info["sha256"] == hashlib.sha256(image).digest()
            print(f"QUERY_IMAGE_MATCH={matches} sha256={info['sha256'].hex()}")
            return 0 if matches else 1
        return 0

def wait_for_p4_release(args, opener, hello):
    """Probe briefly and release the gateway between polls so the owner can reconnect."""
    print("上次升级仍在等待数据，正在只读查询旧会话…", flush=True)
    deadline = time.monotonic() + BUSY_WAIT_SECONDS
    offset = hello["offset"] if hello["state"] == 2 else None
    while time.monotonic() < deadline:
        time.sleep(min(1, max(0, deadline - time.monotonic())))
        try:
            with opener(args) as channel:
                info = Client(channel, args.timeout, 0).request(QUERY, bytes(4))
        except OSError:
            continue
        if any(info[k] != hello[k] for k in ("board", "chip", "revision", "running", "slot")):
            raise RuntimeError("等待期间设备或运行分区改变，请重新查询")
        if info["state"] in (0, 6):  # IDLE / FAILED both accept a fresh BEGIN
            return
        if offset is not None and info["offset"] > offset:
            raise RuntimeError("已有发送端在工作，未接管其升级会话")
        offset = info["offset"]
    raise RuntimeError("旧升级会话未释放，请稍后查询；未强制中止")


@contextlib.contextmanager
def open_p4_upgrade(args, opener, image_size, metadata, digest):
    with contextlib.ExitStack() as links:
        client, hello = links.enter_context(open_p4_session(args, opener, HELLO))
        if hello["board"] != BOARD_ID or hello["chip"] != CHIP_ID:
            raise ValueError("P4 设备板型或芯片不匹配")
        if not metadata["min_rev"] <= hello["revision"] <= metadata["max_rev"]:
            raise ValueError(f"镜像不兼容芯片 revision={hello['revision']}")
        if image_size > hello["slot"]:
            raise ValueError("镜像超过设备备用槽容量")
        print(f"P4 version={hello['version']} revision={hello['revision']} size={image_size}")
        print("等待 P4 就绪并准备 OTA 分区（BEGIN）...", flush=True)
        begin = struct.pack("<IIII32sB3x", image_size, 0, BOARD_ID, 0, digest, 0)
        begin_sequence = client.sequence + 1
        deadline = time.monotonic() + BEGIN_WAIT_SECONDS
        failures = 0
        reconnect = warned = waited_busy = False
        last = "尚未收到 BEGIN 应答"
        while time.monotonic() < deadline and failures <= args.retries:
            try:
                if reconnect:
                    channel = links.enter_context(opener(args))
                    # A separate HELLO must not advance the OTA session's sequence.
                    wait = min(args.timeout, max(0.01, deadline - time.monotonic()))
                    current = Client(channel, wait, 0).request(HELLO)
                    if any(current[key] != hello[key] for key in ("board", "chip", "revision", "running", "slot")):
                        raise ValueError("重连后 P4 设备或运行分区发生变化")
                    client.channel = channel
                    reconnect = False
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                wait = min(5, remaining) if failures < args.retries else remaining
                # Firmware treats the same BEGIN session, sequence and payload as a retry.
                ready = client.request(BEGIN, begin, timeout=wait, retries=0,
                                       repeat=client.sequence == begin_sequence)
            except DeviceError as exc:
                if exc.status == 10 and not waited_busy:
                    links.close()
                    wait_for_p4_release(args, opener, hello)
                    waited_busy = reconnect = True
                    deadline = time.monotonic() + BEGIN_WAIT_SECONDS
                    continue
                if exc.status != 13 or reconnect:
                    raise
                last = str(exc)
            except OSError as exc:
                if args.serial and not isinstance(exc, TimeoutError):
                    raise
                last = str(exc)
                failures += 1
                if reconnect or not isinstance(exc, TimeoutError):
                    links.close()
                    reconnect = True
            else:
                yield client, ready, links
                return
            if not warned and failures <= args.retries and time.monotonic() < deadline:
                print("暂未收到 P4 BEGIN 确认，继续等待设备就绪或分区准备完成...", flush=True)
                warned = True
            time.sleep(min(0.25, max(0, deadline - time.monotonic())))
        raise RuntimeError(f"P4 BEGIN 未获确认，升级已停止：{last}")


def upgrade_p4(args, image, opener=connect):
    metadata = validate_p4_image(image)
    digest = hashlib.sha256(image).digest()
    committed = False
    with open_p4_upgrade(args, opener, len(image), metadata, digest) as (client, ready, links):
        started = True
        try:
            if ready["state"] != 2 or ready["offset"] != 0:
                raise RuntimeError("设备未进入空的接收会话")
            for offset in range(0, len(image), 1024):
                block = image[offset:offset + 1024]
                payload = struct.pack("<I", offset) + block
                for attempt in range(args.retries + 1):
                    try:
                        if attempt and not args.serial:
                            client.channel = links.enter_context(opener(args))
                        info = client.request(DATA, payload, retries=0, repeat=attempt > 0)
                        break
                    except OSError as exc:
                        if (args.serial and not isinstance(exc, TimeoutError)) or attempt == args.retries:
                            print(flush=True)
                            raise
                        if not args.serial:
                            links.close()
                        print(f"\nP4 DATA 通信中断，从已确认偏移 {offset} 重试 "
                              f"({attempt + 1}/{args.retries})：{exc}", flush=True)
                        time.sleep(0.25)
                if info["state"] != 2 or info["target"] != ready["target"] or info["offset"] != offset + len(block):
                    raise RuntimeError("P4 ACK 偏移不匹配")
                sent = info["offset"]
                ratio = sent / len(image)
                filled = int(PROGRESS_WIDTH * ratio)
                bar = "=" * filled + "-" * (PROGRESS_WIDTH - filled)
                print(f"\r发送 [{bar}] {ratio:6.2%} {sent}/{len(image)} bytes",
                      end="", flush=True)
            print()
            verified = client.request(END, timeout=30)
            if verified["state"] != 4 or verified["offset"] != len(image):
                raise RuntimeError("设备未确认完整镜像")
            print("IMAGE_VERIFIED")
            # COMMIT must never be automatically repeated after a lost response.
            try:
                info = client.request(COMMIT, retries=0)
                if info["state"] != 5:
                    raise RuntimeError("无效 COMMIT 状态")
                committed = True
            except (OSError, TimeoutError):
                print("COMMIT 响应丢失，查询实际启动结果")
            started = False
        finally:
            if started:
                try:
                    client.request(ABORT, retries=0)
                except (OSError, RuntimeError):
                    pass
    boot_wait_started = time.monotonic()
    deadline = boot_wait_started + args.boot_timeout
    notice_at = boot_wait_started + 10
    print(f"等待 P4 重启并读取当前版本，最多 {args.boot_timeout:g} 秒...", flush=True)
    last = "尚未收到启动响应"
    while time.monotonic() < deadline:
        try:
            link = connect(args, deadline=deadline) if opener is connect else opener(args)
            with link as channel:
                client = Client(channel, args.timeout, 0)
                info = client.request(QUERY, struct.pack("<I", len(image)),
                                      timeout=min(5, max(0, deadline - time.monotonic())),
                                      boot_wait=True)
            notice_at = None
            last = f"running=0x{info['running']:x}, boot={info['boot']}, version={info['version']}"
            if info["board"] != BOARD_ID or info["chip"] != CHIP_ID:
                raise RuntimeError("启动查询目标变化")
            # A reply from the OTA session that is still committing precedes the reboot.
            if (info["state"] == 0 and info["offset"] == 0 and info["boot"] == 2
                    and info["running"] == ready["target"] and info["sha256"] == digest):
                print(f"BOOT_CONFIRMED {last} sha256={digest.hex()}")
                return 0
        except (OSError, RuntimeError) as exc:
            last = str(exc)
            if notice_at is not None and notice_at <= time.monotonic() < deadline:
                print("暂未收到启动应答，继续等待 P4 重启和串口初始化...", flush=True)
                notice_at = None
        time.sleep(min(0.25, max(0, deadline - time.monotonic())))
    if committed:
        raise RuntimeError(f"P4 超时未确认目标分区和镜像 SHA-256：{last}")
    raise CommitUncertain(f"提交结果未确定，请查询设备后再决定重传：{last}")


def main() -> int:
    argv = sys.argv[1:]
    if not argv or argv[0] not in ("hpm6e80", "hpm5151", "esp32p4", "-h", "--help"):
        return legacy_main(argv)
    parser = argparse.ArgumentParser(description="HPM6E80 / HPM5151 / ESP32-P4 OTA")
    parser.add_argument("target", choices=("hpm6e80", "hpm5151", "esp32p4"))
    link = parser.add_mutually_exclusive_group()
    link.add_argument("--host")
    link.add_argument("--serial")
    parser.add_argument("--file", type=Path,
                        help="固件路径，默认选择 ota/<target>/ 下版本最高的 update_sign_<target>_*.bin")
    parser.add_argument("--port", type=int)
    parser.add_argument("--baud", type=int)
    parser.add_argument("--timeout", type=float)
    parser.add_argument("--retries", type=int)
    parser.add_argument("--boot-timeout", type=float, default=30)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("--query", action="store_true", help="只读查询运行镜像，可用 --file 指定比对包")
    args = parser.parse_args(argv)
    if args.timeout is None:
        args.timeout = {"hpm6e80": 60, "hpm5151": 5, "esp32p4": 2}[args.target]
    if args.retries is None:
        args.retries = 5 if args.target == "hpm5151" else 3
    if args.timeout <= 0 or not math.isfinite(args.boot_timeout) or args.boot_timeout <= 0 or args.retries < 0:
        parser.error("超时必须大于0，重试次数不可为负")
    if args.port is not None and not 1 <= args.port <= 65535:
        parser.error("端口范围为1..65535")
    if args.baud is not None and args.baud <= 0:
        parser.error("波特率必须大于0")
    if args.query and args.target == "hpm5151" and not args.serial:
        parser.error("HPM5151 查询需要 --serial")
    if args.file is None and not args.query:
        args.file = default_package(args.target)
    image = args.file.read_bytes() if args.file else None
    if args.target == "esp32p4":
        metadata = validate_p4_image(image) if image is not None else {}
        if args.dry_run:
            print(f"DRY_RUN ESP32-P4: {len(image) if image else 0} bytes query={args.query} {metadata}")
            return 0
        args.host = args.host or DEFAULT_HOST
        args.port = args.port or 5002
        args.baud = args.baud or 1000000
        if args.query:
            return query_p4(args, image)
        return upgrade_p4(args, image)
    from hpm_serial_ota import validate_package
    device, capacity = (0x6750, 0x100000) if args.target == "hpm6e80" else (0x5151, 0x40000)
    if image is not None:
        validate_package(image, device, capacity)
    if args.dry_run:
        if args.target == "hpm5151" and args.query:
            print(f"DRY_RUN hpm5151: query=True serial={args.serial} baud={args.baud or 921600} "
                  f"file={args.file or '无'}")
            return 0
        if args.query:
            print(f"DRY_RUN hpm6e80: query=True host={args.host or DEFAULT_HOST} port={args.port or 5001} "
                  f"file={args.file or '无'}")
            return 0
        print(f"DRY_RUN {args.target}: {len(image)} bytes, device=0x{device:x}")
        return 0
    if args.target == "hpm6e80":
        if args.serial:
            parser.error("HPM6E80 使用 --host TCP 升级")
        return legacy_main([args.host or DEFAULT_HOST] + ([str(args.file)] if args.file else []) + ["--port",
                            str(args.port or 5001), "--timeout", str(args.timeout),
                            "--boot-timeout", str(args.boot_timeout)] + (["--query"] if args.query else []),
                           image=image)
    if not args.serial:
        parser.error("HPM5151 需要 --serial")
    import hpm_serial_ota
    serial_args = [args.serial, "--baud", str(args.baud or 921600), "--timeout", str(args.timeout),
                   "--retries", str(args.retries), "--boot-timeout", str(args.boot_timeout)]
    if args.file:
        serial_args.insert(1, str(args.file))
    if args.query:
        serial_args.append("--query")
    return hpm_serial_ota.main(serial_args, image=image)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\n用户已中断发送器。", file=sys.stderr)
        raise SystemExit(130)
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"错误: {exc}")
        raise SystemExit(3 if type(exc).__name__ in ("CommitUncertain", "BootUnconfirmed") else 1)
