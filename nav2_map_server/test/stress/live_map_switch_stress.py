#!/usr/bin/env python3
# Copyright (c) 2026 Capella
# Licensed under the Apache License, Version 2.0.
"""Exercise an already running Nav2 stack and restore its original map."""

import argparse
from collections import defaultdict
import json
import math
from pathlib import Path
import sys
import time

from PIL import Image
import psutil
import rclpy
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import GetCostmap, LoadMap
from nav_msgs.srv import GetMap
from rcl_interfaces.msg import Log
from std_srvs.srv import Trigger

from map_switch_stress import Probe, digest, generate_maps


NODES = ['map_server', 'controller_server', 'planner_server', 'smoother_server',
         'bt_navigator', 'behavior_server', 'waypoint_follower', 'collision_monitor',
         'velocity_smoother']


class LiveProbe(Probe):
    def __init__(self, namespace, output):
        self.peers = defaultdict(list)
        self.events = []
        self.event_file = (output / 'rosout.jsonl').open('w')
        super().__init__(namespace, None, 'bond')
        self.log_sub = self.node.create_subscription(Log, '/rosout', self.on_log, 1000)
        self.states = {name: self.node.create_client(GetState, name + '/get_state')
                       for name in NODES}
        self.managers = {name: self.node.create_client(
            Trigger, f'lifecycle_manager_{name}/is_active')
            for name in ['localization', 'navigation']}
        self.global_costmap = self.node.create_client(GetCostmap, '/global_costmap/get_costmap')

    def on_bond(self, message):
        if message.active and message.id in NODES:
            self.peers[(message.id, message.instance_id)].append(time.monotonic())

    def on_log(self, message):
        if message.level >= 30 or any(word in message.msg for word in [
                'LoadMap', 'Resizing', 'Destroying', 'Cleaning up', 'Deactivating',
                'Shutting', 'shutdown', 'executor stopped', 'bond', 'Activating']):
            row = {'time': time.time(), 'name': message.name,
                   'level': message.level, 'message': message.msg}
            self.event_file.write(json.dumps(row) + '\n')
            self.event_file.flush()
            self.events.append(row)

    def validate(self, message):
        expected = self.expected
        assert (message.info.width, message.info.height) == (
            expected['width'], expected['height']), 'dimensions mismatch'
        assert abs(message.info.resolution - expected['resolution']) < 1e-6, 'resolution'
        assert abs(message.info.origin.position.x - expected['origin_x']) < 1e-6, 'origin x'
        assert abs(message.info.origin.position.y - expected['origin_y']) < 1e-6, 'origin y'
        assert message.header.frame_id == expected['frame'], 'frame'
        assert digest(message) == expected['sha256'], 'data SHA256 mismatch'

    def health(self):
        states = {name: self.call(client, GetState.Request(), 15).current_state.id
                  for name, client in self.states.items()}
        managers = {name: self.call(client, Trigger.Request(), 15).success
                    for name, client in self.managers.items()}
        assert all(value == 3 for value in states.values()), str(states)
        assert all(managers.values()), str(managers)
        assert not any('CRITICAL FAILURE' in event['message'] for event in self.events), \
            'lifecycle manager reported CRITICAL FAILURE'
        return states

    def peer_gaps(self):
        now = time.monotonic()
        return {name + ':' + instance: max(
            [b - a for a, b in zip(stamps, stamps[1:])] + [now - stamps[-1]])
            for (name, instance), stamps in self.peers.items() if len(stamps) > 2}


def backup(probe, output):
    message = probe.call(probe.get_map, GetMap.Request(), 30).map
    info = message.info
    expected = {'width': info.width, 'height': info.height,
                'resolution': info.resolution, 'origin_x': info.origin.position.x,
                'origin_y': info.origin.position.y, 'frame': message.header.frame_id,
                'sha256': digest(message)}
    image = Image.frombytes('L', (info.width, info.height), memoryview(message.data).tobytes())
    image.transpose(Image.FLIP_TOP_BOTTOM).save(output / 'original.png')
    yaw = 2 * math.atan2(info.origin.orientation.z, info.origin.orientation.w)
    path = output / 'original.yaml'
    path.write_text(f'image: original.png\nmode: raw\nresolution: {info.resolution}\n'
                    f'origin: [{info.origin.position.x}, {info.origin.position.y}, {yaw}]\n'
                    'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    expected['path'] = str(path)
    return expected


def switch(probe, expected, timeout):
    probe.expected = expected
    probe.messages.clear()
    probe.validation_errors.clear()
    request = LoadMap.Request()
    request.map_url = expected['path']
    started = time.monotonic()
    response = probe.call(probe.load, request, timeout)
    duration = time.monotonic() - started
    assert response.result == 0, f'LoadMap result={response.result}'
    probe.validate(response.map)
    stamp = (response.map.header.stamp.sec, response.map.header.stamp.nanosec)
    assert probe.spin_until(lambda: stamp in probe.messages, timeout), 'new map topic missing'
    assert not probe.validation_errors, str(probe.validation_errors)
    return duration


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True)
    parser.add_argument('--namespace', default='/')
    parser.add_argument('--sizes', nargs='+', default=['4111x2815', '6000x4000'])
    parser.add_argument('--iterations', type=int, default=20)
    parser.add_argument('--interval', type=float, default=0.1)
    parser.add_argument('--request-timeout', type=float, default=60)
    parser.add_argument('--container-pid', type=int)
    parser.add_argument('--keep-test-map', action='store_true')
    parser.add_argument('--check-costmap', action='store_true')
    parser.add_argument('--min-available-memory-mb', type=float, default=1024)
    args = parser.parse_args()
    if args.iterations < 1 or args.interval < 0 or args.request_timeout <= 0:
        parser.error('invalid count, interval or timeout')
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    report = {'passed': False, 'arguments': vars(args), 'switches': []}
    rclpy.init()
    probe = LiveProbe(args.namespace, output)
    original = None
    try:
        probe.health()
        original = backup(probe, output)
        report['original_map'] = original
        maps = generate_maps(output, args.sizes)
        for item in maps:
            path = Path(item['path'])
            path.write_text(path.read_text().replace(
                f"origin: [{item['origin_x']}, -2.0, 0.0]",
                'origin: [-116.91, -151.45, 0.0]'))
            # The generator formats the x coordinate with one decimal place.
            item.update(origin_x=-116.91, origin_y=-151.45, resolution=0.1, frame='map')
        report['maps'] = maps
        probe.spin_until(lambda: len(probe.peers) >= 2 * len(NODES), 5)
        for index in range(args.iterations):
            available = psutil.virtual_memory().available / 1024**2
            assert available >= args.min_available_memory_mb, \
                f'available memory {available:.1f} MB is below test floor; stopping load'
            expected = maps[index % len(maps)]
            duration = switch(probe, expected, args.request_timeout)
            probe.spin_until(lambda: False, args.interval)
            states = probe.health()
            costmap = None
            if args.check_costmap:
                deadline = time.monotonic() + 15
                while time.monotonic() < deadline:
                    grid = probe.call(probe.global_costmap, GetCostmap.Request(), 15).map
                    costmap = {'width': grid.metadata.size_x, 'height': grid.metadata.size_y,
                               'resolution': grid.metadata.resolution,
                               'origin_x': grid.metadata.origin.position.x,
                               'origin_y': grid.metadata.origin.position.y}
                    if (costmap['width'], costmap['height']) == (
                            expected['width'], expected['height']):
                        break
                    probe.spin_until(lambda: False, 0.2)
                assert (costmap['width'], costmap['height']) == (
                    expected['width'], expected['height']), 'global costmap size did not update'
                assert abs(costmap['origin_x'] - expected['origin_x']) < 1e-6, 'costmap origin x'
                assert abs(costmap['origin_y'] - expected['origin_y']) < 1e-6, 'costmap origin y'
                assert abs(costmap['resolution'] - 0.1) < 1e-6, 'costmap resolution'
            gaps = probe.peer_gaps()
            row = {'index': index, 'map': expected['path'], 'response_seconds': duration,
                   'states': states, 'heartbeat_gaps': gaps,
                   'available_memory_mb': psutil.virtual_memory().available / 1024**2}
            if costmap:
                row['global_costmap'] = costmap
            if args.container_pid:
                process = psutil.Process(args.container_pid)
                row.update(container_rss_mb=process.memory_info().rss / 1024**2,
                           container_threads=process.num_threads())
            row['largest_processes'] = sorted(
                ({'pid': process.info['pid'], 'name': process.info['name'],
                  'rss_mb': process.info['memory_info'].rss / 1024**2}
                 for process in psutil.process_iter(['pid', 'name', 'memory_info'])
                 if process.info['memory_info']),
                key=lambda item: item['rss_mb'], reverse=True)[:5]
            report['switches'].append(row)
            print(json.dumps(row), flush=True)
            (output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
            assert len(gaps) >= 2 * len(NODES), 'not all bond peers observed'
            assert max(gaps.values()) < 4.0, 'heartbeat gap reached 4 seconds'
        report['passed'] = True
    except Exception as error:
        report['error'] = f'{type(error).__name__}: {error}'
        print(report['error'], file=sys.stderr, flush=True)
    finally:
        if original and not args.keep_test_map:
            try:
                report['restore_seconds'] = switch(probe, original, args.request_timeout)
                probe.health()
                report['original_map_restored'] = True
            except Exception as error:
                report['restore_error'] = f'{type(error).__name__}: {error}'
                report['passed'] = False
        report['peer_counts'] = {name + ':' + instance: len(stamps)
                                 for (name, instance), stamps in probe.peers.items()}
        (output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
        probe.event_file.close()
        probe.node.destroy_node()
        rclpy.shutdown()
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
