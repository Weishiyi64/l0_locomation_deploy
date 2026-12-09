#!/usr/bin/env python3
"""Small local check for the two-stage OTA sender handshake."""

import queue
import hashlib
import struct
import socket
import sys
import tempfile
import threading
from pathlib import Path
from unittest.mock import patch

import ota_send


def check_sender(ready: bool) -> None:
    body = b"sample OTA package"
    header = bytearray(4096)
    struct.pack_into("<IIIII4BI", header, 0, 0xBEAF5AA5, 0xA5A55A5A,
                     0x6750, len(body), 1, 0, 1, 1, 4, 0)
    header[28:60] = hashlib.sha256(body).digest()
    package = bytes(header) + body
    with tempfile.TemporaryDirectory() as directory, socket.socket() as listener:
        path = Path(directory) / "update_sign.bin"
        path.write_bytes(package)
        listener.bind(("127.0.0.1", 0))
        listener.listen(1)
        outcome = queue.Queue()

        def serve() -> None:
            try:
                with listener.accept()[0] as peer:
                    peer.settimeout(2)
                    magic = bytearray()
                    while len(magic) < len(ota_send.MAGIC):
                        magic += peer.recv(len(ota_send.MAGIC) - len(magic))
                    assert magic == ota_send.MAGIC
                    peer.sendall(b"OTA_ENT")
                    peer.sendall(b"ERED\n")
                    peer.settimeout(0.1)
                    try:
                        assert peer.recv(1) == b"", "package sent before OTA_READY"
                    except socket.timeout:
                        pass
                    peer.settimeout(2)
                    if ready:
                        peer.sendall(b"OTA_RE")
                        peer.sendall(b"ADY\n")
                        received = bytearray()
                        while len(received) < len(package):
                            received += peer.recv(len(package) - len(received))
                        assert received == package
                        peer.sendall(b"OTA_OK\nOTA_SLOT:0x144000\n")
                    else:
                        peer.sendall(b"OTA_ERR:FLASH\n")
                        assert peer.recv(1) == b"", "package sent after OTA_ERR"
                if ready:
                    with listener.accept()[0] as peer:
                        peer.settimeout(2)
                        query = peer.makefile("rb").readline()
                        assert query == ota_send.BOOT_QUERY
                        digest = hashlib.sha256(package).hexdigest()
                        peer.sendall(f"HPM_BOOT1 running=0x44000 boot=1 version=1.1.0-dev.2 "
                                     f"package_version=1 sha256={digest}\n".encode())
                outcome.put(None)
            except Exception as exc:
                outcome.put(exc)

        thread = threading.Thread(target=serve)
        thread.start()
        original_argv = sys.argv
        sys.argv = ["ota_send.py", "127.0.0.1", str(path), "--port", str(listener.getsockname()[1])]
        try:
            if ready:
                assert ota_send.main() == 0
            else:
                try:
                    ota_send.main()
                except RuntimeError as exc:
                    assert "OTA_ERR:FLASH" in str(exc)
                else:
                    raise AssertionError("sender accepted OTA_ERR")
        finally:
            sys.argv = original_argv
            thread.join(timeout=3)
        assert not thread.is_alive()
        error = outcome.get_nowait()
        if error is not None:
            raise error
        if ready:
            # Recheck the installed image using only the read-only command.
            reply = (f"HPM_BOOT1 running=0x44000 boot=1 version=1.1.0-dev.2 "
                     f"package_version=1 sha256={hashlib.sha256(package).hexdigest()}\n").encode()
            with patch.object(ota_send.socket, "create_connection") as connect, \
                    patch.object(sys, "argv", ["ota_send.py", "hpm6e80", "--query", "--file", str(path)]):
                sock = connect.return_value.__enter__.return_value
                sock.recv.side_effect = [bytes([byte]) for byte in reply]
                assert ota_send.main() == 0
                sock.sendall.assert_called_once_with(ota_send.BOOT_QUERY)


def check_p4_file_selection() -> None:
    assert ota_send.OTA_DIR == Path(ota_send.__file__).resolve().parents[2] / "ota"
    with tempfile.TemporaryDirectory() as directory:
        folder = Path(directory) / "esp32p4"
        folder.mkdir()
        default = folder / "update_sign_esp32p4_1_1_0_dev1.bin"
        override = Path(directory) / "override.bin"
        default.write_bytes(b"default image")
        override.write_bytes(b"override image")
        with patch.object(ota_send, "OTA_DIR", Path(directory)), \
                patch.object(ota_send, "validate_p4_image", return_value={}) as validate, \
                patch.object(ota_send, "upgrade_p4", return_value=0) as upgrade, \
                patch.object(ota_send, "query_p4", return_value=0) as query:
            for options, expected in [([], b"default image"),
                                      (["--file", str(override)], b"override image")]:
                with patch.object(sys, "argv", ["ota_send.py", "esp32p4", *options]):
                    assert ota_send.main() == 0
                validate.assert_called_with(expected)
                assert upgrade.call_args.args[1] == expected
            assert upgrade.call_count == 2
            default.unlink()
            validate.reset_mock()
            with patch.object(sys, "argv", ["ota_send.py", "esp32p4", "--query"]):
                assert ota_send.main() == 0
            query.assert_called_once()
            assert query.call_args.args[1] is None
            validate.assert_not_called()
            with patch.object(sys, "argv", ["ota_send.py", "esp32p4"]):
                try:
                    ota_send.main()
                except FileNotFoundError:
                    pass
                else:
                    raise AssertionError("missing default image was accepted")
            assert upgrade.call_count == 2
    print("P4 default file, override, query and missing-file checks passed")


def check_versions():
    with tempfile.TemporaryDirectory() as directory, patch.object(ota_send, "OTA_DIR", Path(directory)):
        for target in ("hpm6e80", "hpm5151", "esp32p4"):
            folder = Path(directory) / target
            folder.mkdir()
            for ignored in (f"factory_bin_{target}_99_0_0.bin", "update_sign_other_99_0_0.bin",
                            f"update_sign_{target}_99_0_0.bin.sha256", "uart_dma_ota.bin"):
                (folder / ignored).touch()
            for token in ("1_9_9", "1_10_0_dev2", "1_10_0_dev10", "1_10_0_rc1", "1_10_0"):
                path = folder / f"update_sign_{target}_{token}.bin"
                path.touch()
                assert ota_send.default_package(target) == path


if __name__ == "__main__":
    check_versions()
    check_p4_file_selection()
    check_sender(True)
    check_sender(False)
