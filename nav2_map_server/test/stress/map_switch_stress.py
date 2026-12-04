#!/usr/bin/env python3
# Copyright (c) 2026 Capella
# Licensed under the Apache License, Version 2.0.
"""Run an isolated map server and lifecycle manager against generated PNG maps."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from PIL import Image
import rclpy
from bond.msg import Status
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import LoadMap, ManageLifecycleNodes
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetMap
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def digest(message):
    return hashlib.sha256(memoryview(message.data)).hexdigest()


def generate_maps(directory, sizes):
    maps = []
    for variant, size in enumerate(sizes):
        width, height = (int(value) for value in size.lower().split('x'))
        if width <= 0 or height <= 0:
            raise ValueError('map dimensions must be positive')
        pixels = bytearray()
        for y in range(height):
            row = bytes((0, 205, 254)[(x // 32 + y // 32 + variant) % 3]
                        for x in range(96))
            pixels.extend((row * (width // 96 + 1))[:width])
        image = Image.frombytes('L', (width, height), bytes(pixels))
        stem = directory / f'map_{variant}_{width}x{height}'
        image.save(stem.with_suffix('.png'))
        stem.with_suffix('.yaml').write_text(
            f'image: {stem.name}.png\nresolution: 0.1\n'
            f'origin: [{variant + 1}.0, -2.0, 0.0]\nnegate: 0\n'
            'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
        lookup = [100 if (1 - value / 255) > 0.65 else
                  0 if (1 - value / 255) < 0.196 else 255 for value in range(256)]
        flipped = image.transpose(Image.FLIP_TOP_BOTTOM).point(lookup)
        maps.append({'path': str(stem.with_suffix('.yaml')), 'width': width,
                     'height': height, 'origin_x': float(variant + 1),
                     'sha256': hashlib.sha256(flipped.tobytes()).hexdigest()})
    return maps


class Probe:
    def __init__(self, namespace, identity_file, bond_topic):
        self.node = rclpy.create_node('map_switch_probe', namespace=namespace)
        self.namespace = namespace
        self.heartbeats = []
        self.identity_file = identity_file
        self.messages = []
        self.validation_errors = []
        self.expected = None
        self.map_sub = self.node.create_subscription(
            OccupancyGrid, 'map', self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self.bond_sub = self.node.create_subscription(Status, bond_topic, self.on_bond, 100)
        self.load = self.node.create_client(LoadMap, 'map_server/load_map')
        self.get_map = self.node.create_client(GetMap, 'map_server/map')
        self.state = self.node.create_client(GetState, 'map_server/get_state')
        self.manage = self.node.create_client(
            ManageLifecycleNodes, 'lifecycle_manager_localization/manage_nodes')

    def on_bond(self, message):
        if (message.id == 'map_server' and message.active and self.identity_file.exists() and
                message.instance_id == self.identity_file.read_text()):
            self.heartbeats.append(time.monotonic())

    def validate(self, message):
        expected = self.expected
        assert message.info.width == expected['width'], 'width mismatch'
        assert message.info.height == expected['height'], 'height mismatch'
        assert len(message.data) == expected['width'] * expected['height'], 'data length'
        assert abs(message.info.resolution - 0.1) < 1e-6, 'resolution mismatch'
        assert message.info.origin.position.x == expected['origin_x'], 'origin mismatch'
        assert message.info.origin.position.y == -2.0, 'origin y mismatch'
        assert message.header.frame_id == 'map', 'frame mismatch'
        assert digest(message) == expected['sha256'], 'map data SHA256 mismatch'

    def on_map(self, message):
        if self.expected is None:
            return
        try:
            self.validate(message)
            self.messages.append((message.header.stamp.sec, message.header.stamp.nanosec))
        except AssertionError as error:
            self.validation_errors.append(str(error))

    def spin_until(self, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return True
            rclpy.spin_once(self.node, timeout_sec=0.03)
        return predicate()

    def call(self, client, request, timeout):
        if not client.wait_for_service(timeout_sec=min(timeout, 10.0)):
            raise RuntimeError(f'service unavailable: {client.srv_name}')
        future = client.call_async(request)
        if not self.spin_until(future.done, timeout):
            client.remove_pending_request(future)
            raise TimeoutError(f'service timeout: {client.srv_name}')
        return future.result()


def run(args, report):
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    maps = generate_maps(output, args.sizes)
    report['maps'] = maps
    namespace = f'/map_switch_{os.getpid()}'
    identity_file = output / 'server_bond_id.txt'
    identity_file.unlink(missing_ok=True)
    report['namespace'] = namespace
    server = Path(args.server_executable).resolve()
    env = os.environ.copy()
    env['LD_LIBRARY_PATH'] = str(server.parent) + ':' + env.get('LD_LIBRARY_PATH', '')
    env['LD_PRELOAD'] = str(Path(args.delay_library).resolve())
    env.update(MAP_SWITCH_TEST_TOPIC=namespace + '/map',
               MAP_SWITCH_TEST_BOND_TOPIC=namespace + '/' + args.bond_topic,
               MAP_SWITCH_TEST_IDENTITY_FILE=str(identity_file),
               MAP_SWITCH_TEST_SERVICE=namespace + '/map_server/load_map',
               MAP_SWITCH_TEST_PUBLISH_DELAY=str(args.publish_delay),
               MAP_SWITCH_TEST_RESPONSE_DELAY=str(args.response_delay))
    common = ['--ros-args', '-r', '__ns:=' + namespace, '-r', 'bond:=' + args.bond_topic]
    processes = []
    logs = []
    probe = None
    try:
        for label, command, process_env in (
            ('server', [str(server)] + common + ['-p', 'yaml_filename:=""'], env),
            ('manager', [args.manager_executable] + common + [
                '-r', '__node:=lifecycle_manager_localization',
                '-p', 'autostart:=false', '-p', 'node_names:=[map_server]',
                '-p', 'bond_timeout:=' + str(args.bond_timeout),
                '-p', 'attempt_respawn_reconnection:=false'], os.environ.copy()),
        ):
            log = (output / f'{label}.log').open('w')
            logs.append(log)
            processes.append(subprocess.Popen(command, stdout=log, stderr=log,
                                              env=process_env, start_new_session=True))
        probe = Probe(namespace, identity_file, args.bond_topic)
        request = ManageLifecycleNodes.Request()
        request.command = ManageLifecycleNodes.Request.STARTUP
        assert probe.call(probe.manage, request, 30.0).success, 'manager startup failed'
        assert probe.spin_until(lambda: len(probe.heartbeats) >= 3, 10.0), 'no heartbeats'
        report['switches'] = []
        for index in range(args.iterations):
            expected = maps[index % len(maps)]
            probe.expected = expected
            probe.messages.clear()
            probe.validation_errors.clear()
            started = time.monotonic()
            request = LoadMap.Request()
            request.map_url = expected['path']
            response = probe.call(probe.load, request, args.request_timeout)
            response_seconds = time.monotonic() - started
            assert response.result == LoadMap.Response.RESULT_SUCCESS, 'load failed'
            probe.validate(response.map)
            stamp = (response.map.header.stamp.sec, response.map.header.stamp.nanosec)
            assert probe.spin_until(lambda: stamp in probe.messages, args.request_timeout), \
                'matching topic map missing'
            assert not probe.validation_errors, str(probe.validation_errors)
            # Allow manager's 200 ms bond poll to expose failures before GetState.
            probe.spin_until(lambda: False, 0.4)
            active = probe.call(probe.state, GetState.Request(), args.request_timeout)
            gaps = [b - a for a, b in zip(probe.heartbeats, probe.heartbeats[1:])]
            gap = max(gaps + [time.monotonic() - probe.heartbeats[-1]])
            row = {'index': index, 'map': expected['path'],
                   'response_seconds': response_seconds,
                   'max_heartbeat_gap_seconds': gap, 'state': active.current_state.label}
            report['switches'].append(row)
            print(json.dumps(row), flush=True)
            assert active.current_state.id == 3, 'map server no longer ACTIVE'
            assert gap < args.bond_timeout, f'heartbeat gap {gap:.3f}s exceeds timeout'
            assert all(process.poll() is None for process in processes), 'process exited'
        # Invalid map must fail without replacing the last successfully published map.
        request = LoadMap.Request()
        request.map_url = str(output / 'missing.yaml')
        assert probe.call(probe.load, request, args.request_timeout).result != 0
        probe.validate(probe.call(probe.get_map, GetMap.Request(), args.request_timeout).map)
        # Repeated deactivate/cleanup/configure/activate exercises bond thread lifetime.
        for _ in range(args.lifecycle_cycles):
            for command in (ManageLifecycleNodes.Request.RESET,
                            ManageLifecycleNodes.Request.STARTUP):
                request = ManageLifecycleNodes.Request()
                request.command = command
                assert probe.call(probe.manage, request, 30.0).success, 'lifecycle cycle failed'
                if command == ManageLifecycleNodes.Request.STARTUP:
                    before = len(probe.heartbeats)
                    assert probe.spin_until(lambda: len(probe.heartbeats) > before + 2, 5.0), \
                        'heartbeats did not resume after reactivation'
        assert probe.call(probe.state, GetState.Request(), 10.0).current_state.id == 3
        assert 'CRITICAL FAILURE' not in (output / 'manager.log').read_text()
        if args.verify_crash_detection:
            started = time.monotonic()
            os.killpg(processes[0].pid, signal.SIGKILL)
            processes[0].wait(timeout=5)
            assert probe.spin_until(
                lambda: 'CRITICAL FAILURE' in (output / 'manager.log').read_text(),
                args.bond_timeout + 3.0), 'manager failed to detect killed server'
            report['crash_detected_seconds'] = time.monotonic() - started
        report['passed'] = True
    finally:
        if probe:
            probe.node.destroy_node()
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
        for log in logs:
            log.close()
        report['critical_failure'] = 'CRITICAL FAILURE' in (
            output / 'manager.log').read_text() if (output / 'manager.log').exists() else False
        if report['critical_failure'] and 'crash_detected_seconds' not in report:
            report['passed'] = False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--server-executable', required=True)
    parser.add_argument('--manager-executable', default=(
        '/opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager'))
    parser.add_argument('--sizes', nargs='+', default=['4111x2815', '6000x4000'])
    parser.add_argument('--iterations', type=int, default=10)
    parser.add_argument('--lifecycle-cycles', type=int, default=2)
    parser.add_argument('--bond-timeout', type=float, default=4.0)
    parser.add_argument('--request-timeout', type=float, default=30.0)
    parser.add_argument('--publish-delay', type=float, default=0.0)
    parser.add_argument('--response-delay', type=float, default=0.0)
    parser.add_argument('--delay-library', required=True)
    parser.add_argument('--domain-id', type=int, default=173)
    parser.add_argument('--bond-topic', default='bond', help='relative bond topic name')
    parser.add_argument('--verify-crash-detection', action='store_true')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    if (args.iterations < 1 or args.lifecycle_cycles < 0 or args.bond_timeout <= 0 or
            args.request_timeout <= 0 or min(args.publish_delay, args.response_delay) < 0):
        parser.error('invalid iteration count or timeout/delay')
    if not args.bond_topic or '/' in args.bond_topic:
        parser.error('--bond-topic must be a single relative topic name')
    os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    rclpy.init()
    report = {'passed': False, 'arguments': vars(args)}
    try:
        run(args, report)
    except Exception as error:
        report['error'] = f'{type(error).__name__}: {error}'
        print(report['error'], file=sys.stderr)
    finally:
        Path(args.output).mkdir(parents=True, exist_ok=True)
        (Path(args.output) / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
        rclpy.shutdown()
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
