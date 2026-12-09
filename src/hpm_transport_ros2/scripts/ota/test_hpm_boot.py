#!/usr/bin/env python3
"""Offline boot confirmation checks, including the HPM5151 sender on a pseudo-terminal."""
import contextlib
import hashlib
import io
import os
import select
import struct
import subprocess
import sys
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import ota_send
import hpm_serial_ota


def package():
    body = b"[VERSION] hpm5151 version=1.1.0-dev.2\n" + bytes(100)
    header = bytearray(4096)
    struct.pack_into("<IIIII4BI", header, 0, 0xBEAF5AA5, 0xA5A55A5A, 0x5151,
                     len(body), 123, 0, 1, 1, 4, 0)
    header[28:60] = hashlib.sha256(body).digest()
    return bytes(header) + body


def status(image):
    return (b"HPM_BOOT1 running=0x84000 boot=2 version=1.1.0-dev.2 package_version=123 sha256="
            + hashlib.sha256(image).hexdigest().encode() + b"\n")


class ConfirmationTests(unittest.TestCase):
    def test_tcp_reboot_retries_only_show_errors_on_timeout(self):
        reply = status(package()).replace(b"0x84000", b"0x144000")
        probe = Mock(side_effect=[ConnectionResetError(104, "Connection reset by peer"),
                                  TimeoutError("timed out"), reply])
        output = io.StringIO()
        with contextlib.redirect_stdout(output), patch.object(ota_send.time, "sleep"):
            ota_send.confirm_boot("hpm6e80", None, None, 1, probe)
        self.assertIn("BOOT_CONFIRMED", output.getvalue())
        self.assertNotIn("Connection reset by peer", output.getvalue())
        self.assertNotIn("timed out", output.getvalue())
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaisesRegex(ota_send.BootUnconfirmed, "timed out"):
            ota_send.confirm_boot("hpm6e80", None, None, 0.01, Mock(side_effect=TimeoutError("timed out")))

    def test_serial_query_without_package(self):
        image = package()
        master, slave = os.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        cmd = [sys.executable, str(Path(__file__).with_name("ota_send.py")), "hpm5151",
               "--serial", os.ttyname(slave), "--query", "--boot-timeout", "2"]
        with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True) as sender:
            try:
                self.assertTrue(select.select([master], [], [], 2)[0])
                self.assertEqual(os.read(master, 1024), ota_send.BOOT_QUERY)
                os.write(master, b"\xff\x00" + status(image))
                output, _ = sender.communicate(timeout=3)
            finally:
                if sender.poll() is None:
                    sender.kill()
        self.assertEqual(sender.returncode, 0, output)
        self.assertIn("BOOT_STATUS running=0x84000, boot=2, version=1.1.0-dev.2, sha256="
                      + hashlib.sha256(image).hexdigest(), output)
        self.assertFalse(select.select([master], [], [], 0)[0])

    def test_mismatch_or_no_app(self):
        image = package()
        good = status(image)
        for wrong in (good.replace(b"boot=2", b"boot=1"), b"OTA_OK\n", b""):
            with self.subTest(wrong=wrong), self.assertRaises(ota_send.BootUnconfirmed):
                with contextlib.redirect_stdout(io.StringIO()):
                    ota_send.confirm_boot("hpm5151", image, 0x84000, 0.015, lambda _: wrong)
        with self.assertRaises(ota_send.BootUnconfirmed), contextlib.redirect_stdout(io.StringIO()):
            ota_send.confirm_boot("hpm5151", image, None, 0.015,
                                  lambda _: good.replace(b"dev.2", b"dev.1"), query_only=True)

    def test_serial_restart(self):
        image = package()
        master, slave = os.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        errors = []

        def read_exact(n):
            data = bytearray()
            while len(data) < n:
                if not select.select([master], [], [], 3)[0]:
                    raise TimeoutError("mock UART timed out")
                data.extend(os.read(master, n-len(data)))
            return bytes(data)

        def device():
            try:
                self.assertEqual(read_exact(8), hpm_serial_ota.MAGIC)
                os.write(master, b"OTA_READY\n")
                offset = 0
                sequence = 0
                while offset < len(image):
                    payload = image[offset:offset + 1024]
                    frame = hpm_serial_ota.make_frame(sequence, offset, payload)
                    self.assertEqual(read_exact(len(frame)), frame)
                    offset += len(payload)
                    sequence += 1
                    os.write(master, f"OTA_ACK:{offset}\n".encode())
                os.write(master, b"OTA_OK\nOTA_SLOT:0x84000\n")
                self.assertEqual(read_exact(8), ota_send.BOOT_QUERY)
                old = status(b"previous image").replace(b"0x84000 boot=2", b"0x44000 boot=1")
                os.write(master, b"\xff\x00\x01" + old.replace(b"dev.2", b"dev.1"))
            except BaseException as exc:
                errors.append(exc)

        with tempfile.TemporaryDirectory() as tmp:
            f = Path(tmp) / "firmware.bin"
            f.write_bytes(image)
            server = threading.Thread(target=device)
            server.start()
            run = subprocess.run([sys.executable, str(Path(__file__).with_name("ota_send.py")),
                                  "hpm5151", "--serial", os.ttyname(slave), "--file", str(f),
                                  "--boot-timeout", "2"], capture_output=True, text=True, timeout=12)
            server.join(4)
        self.assertFalse(server.is_alive())
        self.assertEqual(errors, [])
        self.assertEqual(run.returncode, 0, run.stderr + run.stdout)
        self.assertIn("IMAGE_VERIFIED", run.stdout)
        self.assertIn("BOOT_CONFIRMED running=0x44000, boot=1, version=1.1.0-dev.1", run.stdout)
        self.assertIn(hashlib.sha256(b"previous image").hexdigest(), run.stdout)


if __name__ == "__main__":
    unittest.main()
