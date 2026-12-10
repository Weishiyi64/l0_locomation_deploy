import socket
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import Bool

from udp_test_peer import UdpPeer


TOPIC = '/actuator/hpm_system/online_state'


def main():
    rclpy.init()
    node = rclpy.create_node('online_state_runtime_check')
    samples = []
    node.create_subscription(
        Bool, TOPIC, lambda msg: samples.append((time.monotonic(), msg.data)), 1)
    process = None

    def spin_until(predicate, timeout=8.0):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert predicate(), samples

    def expect_periodic(online):
        start = len(samples)
        spin_until(lambda: len(samples) >= start + 3, timeout=5.0)
        recent = samples[start:]
        assert all(state is online for _, state in recent), recent
        intervals = [later[0] - earlier[0] for earlier, later in zip(recent, recent[1:])]
        assert all(0.7 <= interval <= 1.3 for interval in intervals), intervals
        return recent[-1][0]

    def launch(enabled, port, log):
        return subprocess.Popen([
            sys.argv[1], '--ros-args', '-p', 'launch_imu:=false', '-p', 'launch_display:=false',
            '-p', f'enable_udp:={str(enabled).lower()}', '-p', 'board_ip:=127.0.0.1',
            '-p', f'port:={port}', '-p', 'reconnect_ms:=100',
        ], stdout=log, stderr=log)

    with tempfile.TemporaryFile(mode='w+') as log:
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as silent_peer:
                silent_peer.bind(('127.0.0.1', 0))
                port = silent_peer.getsockname()[1]
                process = launch(False, port, log)
                expect_periodic(False)
                publisher, = node.get_publishers_info_by_topic(TOPIC)
                assert publisher.topic_type == 'std_msgs/msg/Bool'
                assert publisher.qos_profile.reliability == ReliabilityPolicy.RELIABLE
                assert publisher.qos_profile.durability == DurabilityPolicy.VOLATILE
                process.terminate()
                assert process.wait(timeout=5) == 0

                samples.clear()
                process = launch(True, port, log)
                offline_tick = expect_periodic(False)

            with UdpPeer(port):
                spin_until(lambda: samples[-1][1], timeout=0.9)
                assert samples[-1][0] - offline_tick < 0.9, samples
                expect_periodic(True)

            spin_until(lambda: not samples[-1][1])
            expect_periodic(False)

            with UdpPeer(port):
                spin_until(lambda: samples[-1][1])
                expect_periodic(True)
                process.kill()
                process.wait(timeout=5)
                spin_until(lambda: time.monotonic() - samples[-1][0] >= 3.0, timeout=4.0)
                assert samples[-1][1] is True

            print('PASS: online state QoS, 1 Hz updates, connect, disconnect, reconnect and expiry')
        except Exception:
            log.seek(0)
            print(log.read(), file=sys.stderr)
            raise
        finally:
            if process is not None and process.poll() is None:
                process.kill()
                process.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
