#!/usr/bin/env python3
"""Capture STOP QA diagnostics on the board and stream a second copy over SSH."""

import argparse
import datetime
import os
from pathlib import Path
import shlex
import subprocess
import sys
import time
import json
import select
import threading


KERNEL_MATCH = (
    r"rknpu|rknn|iommu.*(fault|error)|watchdog|panic|lockup|oops|"
    r"out of memory|oom.kill|voltage|brownout|thermal.*critical|"
    r"mmc.*error|ext4.*error|wlan0.*(fail|disconnect)|Linux version"
)
LOG_LIMIT = 2 * 1024 * 1024


def package_root():
    parent = Path(__file__).resolve().parent
    return parent if (parent / "start.sh").is_file() else parent.parent



def npu_core_reader():
    # Open one read-only debugfs file with sudo, then permanently drop privileges.
    launch = (
        'exec 3</sys/kernel/debug/rknpu/load\n'
        'exec /usr/bin/setpriv --reuid="$SUDO_UID" --regid="$SUDO_GID" '
        '--init-groups /usr/bin/python3 -u -c "$1"'
    )
    sample = (
        'import os,sys\n'
        'for _ in sys.stdin:\n'
        '    os.lseek(3,0,os.SEEK_SET)\n'
        '    print(" ".join(os.read(3,1024).decode().split()),flush=True)\n'
    )
    subprocess.run(["sudo", "-v"], check=True)
    return subprocess.Popen(
        ["sudo", "-n", "/bin/sh", "-c", launch, "npu-load", sample],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE,
    )


def node_usage(previous, seconds):
    current = {}
    nodes = []
    for path in Path("/proc").glob("[0-9]*/stat"):
        try:
            identity, _, tail = path.read_text().rpartition(")")
            name = identity.partition("(")[2]
            if name.startswith("python"):
                command = (path.parent / "cmdline").read_bytes()
                if b"stop_speed15_worker." not in command:
                    continue
                name = "stop_speed15_worker"
            elif name not in {"rl_controller", "hpm_system_node", "motion_runtime",
                              "topic_hardware_", "ros2"}:
                continue
            values = tail.split()
            key = (int(path.parent.name), int(values[19]))
            ticks = int(values[11]) + int(values[12])
            current[key] = ticks
            cpu = None if key not in previous else round(
                100 * (ticks - previous[key]) / (seconds * os.sysconf("SC_CLK_TCK")), 1)
            nodes.append({"pid": key[0], "name": name, "cpu_pct_one_core": cpu,
                          "rss_mib": round(int(values[21]) * os.sysconf("SC_PAGE_SIZE") / 1048576, 1)})
        except (OSError, ValueError, IndexError):
            continue
    return current, sorted(nodes, key=lambda node: node["pid"])


def resource_monitor(path, stop, npu):
    previous_cpu = None
    previous_nodes = {}
    previous_time = time.monotonic() - 2
    devices = sorted(Path("/sys/class/devfreq").glob("*npu*"))
    while not stop.is_set():
        now = time.monotonic()
        cpu = [int(x) for x in Path("/proc/stat").read_text().splitlines()[0].split()[1:9]]
        total, idle = sum(cpu), sum(cpu[3:5])
        cpu_pct = None
        if previous_cpu is not None and total > previous_cpu[0]:
            cpu_pct = round(100 * (1 - (idle - previous_cpu[1]) / (total - previous_cpu[0])), 1)
        previous_cpu = (total, idle)
        mem = {}
        for line in Path("/proc/meminfo").read_text().splitlines():
            name, _, value = line.partition(":")
            if name in {"MemTotal", "MemAvailable", "SwapTotal", "SwapFree", "CmaTotal", "CmaFree"}:
                mem[name] = int(value.split()[0])
        previous_nodes, nodes = node_usage(previous_nodes, max(now - previous_time, .001))
        previous_time = now
        sample = {
            "timestamp": datetime.datetime.now().astimezone().isoformat(timespec="milliseconds"),
            "cpu_pct_all_cores": cpu_pct, "mem_kib": mem, "nodes": nodes,
        }
        for device in devices:
            try:
                sample["npu_freq_hz"] = int((device / "cur_freq").read_text())
                sample["npu_devfreq_load_raw"] = (device / "load").read_text().strip()
                break
            except (OSError, ValueError):
                continue
        if npu is not None:
            try:
                npu.stdin.write(b"sample\n")
                npu.stdin.flush()
                if select.select([npu.stdout], [], [], .3)[0]:
                    load = npu.stdout.readline(1024).decode(errors="replace").strip()
                    if load:
                        sample["npu_core_load"] = load
            except OSError:
                pass
        if path.exists() and path.stat().st_size >= LOG_LIMIT:
            path.replace(path.with_suffix(".log.1"))
        with path.open("ab", buffering=0) as file:
            file.write((json.dumps(sample, separators=(",", ":")) + "\n").encode())
            os.fdatasync(file.fileno())
        stop.wait(2)



def record(command, path, *, env=None, interactive=False, metrics=False, npu=None, rotate=True):
    path.parent.mkdir(parents=True, exist_ok=True)
    with subprocess.Popen(
        command, stdin=None if interactive else subprocess.DEVNULL,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env,
    ) as process:
        stop = threading.Event()
        monitor = None
        if metrics:
            monitor = threading.Thread(target=resource_monitor,
                                       args=(path.parent / "metrics.log", stop, npu), daemon=True)
            monitor.start()
        stream = path.open("ab", buffering=0)
        last_sync = time.monotonic()
        echo = True
        read = process.stdout.read1 if interactive else process.stdout.readline
        try:
            for line in iter(lambda: read(8192), b""):
                if rotate and stream.tell() >= LOG_LIMIT:
                    os.fdatasync(stream.fileno())
                    stream.close()
                    path.replace(path.with_suffix(".log.1"))
                    stream = path.open("ab", buffering=0)
                stamp = datetime.datetime.now().astimezone().isoformat(timespec="milliseconds")
                stream.write(f"{stamp} ".encode() + line + (b"" if line.endswith(b"\n") else b"\n"))
                if echo:
                    try:
                        sys.stdout.buffer.write(line)
                        sys.stdout.buffer.flush()
                    except BrokenPipeError:
                        echo = False
                now = time.monotonic()
                if b"STOP_REPRO" in line or now - last_sync >= 1:
                    os.fdatasync(stream.fileno())
                    last_sync = now
        finally:
            stop.set()
            if monitor is not None:
                monitor.join(timeout=2)
            os.fdatasync(stream.fileno())
            stream.close()
    return process.returncode


def kernel_command(*args):
    return [
        "journalctl", "-k", "--no-pager", "-o", "short-iso-precise",
        "--case-sensitive=no", "--grep", KERNEL_MATCH, *args,
    ]


def stream_logs(log_dir):
    log_dir.mkdir(parents=True, exist_ok=True)
    paths = [log_dir / f"{name}.log" for name in ("controller", "console", "metrics")]
    for path in paths:
        path.touch(exist_ok=True)
    print(f"STOP_REPRO stream_ready boot_id={Path('/proc/sys/kernel/random/boot_id').read_text().strip()}",
          flush=True)
    with subprocess.Popen(kernel_command("-n", "15", "-f")) as kernel:
        try:
            return subprocess.call(["tail", "-v", "-n", "+1", "-s", "0.2", "-F", *paths])
        finally:
            if kernel.poll() is None:
                kernel.terminate()


def recover():
    subprocess.run(["journalctl", "--list-boots", "--no-pager", "-n", "3"], check=False)
    subprocess.run(["last", "-x", "-n", "5"], check=False)
    subprocess.run(kernel_command("-b", "-1", "-n", "150"), check=False)
    for root in (Path("/sys/fs/pstore"), Path("/var/lib/systemd/pstore")):
        for path in sorted(root.glob("*")):
            print(f"pstore {path} size={path.stat().st_size}", flush=True)
            if os.access(path, os.R_OK):
                with path.open("rb") as stream:
                    stream.seek(max(0, path.stat().st_size - 32 * 1024))
                    sys.stdout.buffer.write(stream.read())
                    sys.stdout.buffer.flush()
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="mode", required=True)
    for name in ("controller", "console"):
        capture = commands.add_parser(name)
        if name == "controller":
            capture.add_argument("--npu-per-core", action="store_true")
        capture.add_argument("args", nargs=argparse.REMAINDER)
    commands.add_parser("stream")
    commands.add_parser("recover")
    for name in ("observe", "fetch-reboot"):
        observer = commands.add_parser(name)
        observer.add_argument("host")
        observer.add_argument("remote_package", type=Path)
        observer.add_argument("local_dir", type=Path)
    args = parser.parse_args()
    root = package_root()
    log_dir = root / "runs/repro"
    if args.mode in ("controller", "console"):
        entry = "start.sh" if args.mode == "controller" else "console.sh"
        extra = args.args[1:] if args.args[:1] == ["--"] else args.args
        metrics = args.mode == "controller" and not set(extra) & {"--dry-run", "--help", "-h"}
        npu = npu_core_reader() if metrics and args.npu_per_core else None
        try:
            return record(
                ["bash", str(root / entry), *extra], log_dir / f"{args.mode}.log",
                env={**os.environ, "L0_STOP_REPRO_TRACE": "1", "PYTHONUNBUFFERED": "1"},
                interactive=True, metrics=metrics, npu=npu,
            )
        finally:
            if npu is not None:
                try:
                    npu.stdin.close()
                except BrokenPipeError:
                    pass
                try:
                    npu.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    npu.terminate()
                    npu.wait()
    if args.mode == "stream":
        return stream_logs(log_dir)
    if args.mode == "recover":
        return recover()
    operation = "stream" if args.mode == "observe" else "recover"
    remote = shlex.join(["python3", "-B", str(args.remote_package / "stop_repro.py"), operation])
    ssh = ["ssh", "-T", "-o", "StrictHostKeyChecking=yes",
           "-o", "PreferredAuthentications=password", "-o", "PubkeyAuthentication=no",
           "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=10",
           "-o", "ServerAliveCountMax=6", "--", args.host, remote]
    log = args.local_dir / f"{operation}.log"
    while True:
        result = record(ssh, log, env={**os.environ, "LC_ALL": "C"}, rotate=False)
        if args.mode != "observe" or result != 255:
            return result
        with log.open("rb") as stream:
            stream.seek(max(0, log.stat().st_size - 2048))
            lines = stream.read().lower().splitlines()
        network_errors = (b"not responding", b"timed out", b"connection reset",
                          b"connection closed", b"closed by remote host", b"broken pipe",
                          b"connection refused", b"no route to host", b"network is unreachable")
        if not lines or not any(message in lines[-1] for message in network_errors):
            return result
        stamp = datetime.datetime.now().astimezone().isoformat(timespec="seconds")
        message = f"{stamp} STOP_REPRO SSH disconnected, retrying in 3s (Ctrl-C to stop)"
        with log.open("ab", buffering=0) as stream:
            stream.write((message + "\n").encode())
            os.fdatasync(stream.fileno())
        print(message, flush=True)
        time.sleep(3)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
