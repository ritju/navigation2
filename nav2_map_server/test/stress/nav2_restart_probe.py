#!/usr/bin/env python3
# Copyright (c) 2026 Capella
# Licensed under the Apache License, Version 2.0.
"""Stop a selected Nav2 launch, inspect teardown, and restart its exact command."""

import argparse
import json
import os
import re
from pathlib import Path
import signal
import subprocess
import sys
import time

from composition_interfaces.srv import ListNodes, UnloadNode
from nav2_msgs.srv import LoadMap, ManageLifecycleNodes
import psutil
import rclpy

from live_map_switch_stress import LiveProbe


def alive(process):
    try:
        return process.is_running() and process.status() != psutil.STATUS_ZOMBIE
    except psutil.NoSuchProcess:
        return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--launch-pid', type=int, required=True)
    parser.add_argument('--mode', choices=['managed-unload', 'signal'], required=True)
    parser.add_argument('--interrupt-map')
    parser.add_argument('--output', required=True)
    parser.add_argument('--require-component-destructors', action='store_true')
    args = parser.parse_args()
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    parent = psutil.Process(args.launch_pid)
    command, cwd, environment = parent.cmdline(), parent.cwd(), parent.environ()
    stdout_target = Path(os.readlink(f'/proc/{parent.pid}/fd/1'))
    if 'launch' not in command or 'nav2_only.launch.py' not in command:
        parser.error('selected PID is not the expected nav2_only launch')
    children = parent.children(recursive=True)
    containers = [child for child in children
                  if 'component_container' in ' '.join(child.cmdline())]
    report = {'passed': False, 'arguments': vars(args), 'command': command,
              'original_launch_pid': parent.pid, 'original_children': [p.pid for p in children]}
    rclpy.init()
    probe = LiveProbe('/', output)
    try:
        probe.health()
        if args.mode == 'managed-unload':
            report['lifecycle_shutdown'] = {}
            for manager in ['navigation', 'localization']:
                client = probe.node.create_client(
                    ManageLifecycleNodes, f'/lifecycle_manager_{manager}/manage_nodes')
                request = ManageLifecycleNodes.Request()
                request.command = ManageLifecycleNodes.Request.SHUTDOWN
                started = time.monotonic()
                result = probe.call(client, request, 45)
                report['lifecycle_shutdown'][manager] = {
                    'success': result.success, 'seconds': time.monotonic() - started}
                assert result.success, f'{manager} SHUTDOWN failed'
            listing = probe.node.create_client(ListNodes, '/nav2_container/_container/list_nodes')
            nodes = probe.call(listing, ListNodes.Request(), 10)
            request = UnloadNode.Request()
            request.unique_id = nodes.unique_ids[nodes.full_node_names.index('/map_server')]
            unloading = probe.node.create_client(
                UnloadNode, '/nav2_container/_container/unload_node')
            started = time.monotonic()
            result = probe.call(unloading, request, 15)
            report['unload'] = {'success': result.success, 'error': result.error_message,
                                'seconds': time.monotonic() - started}
            assert result.success, result.error_message
            assert probe.spin_until(lambda: ('map_server_bond', '/') not in
                                    probe.node.get_node_names_and_namespaces(), 5), \
                'map_server_bond survived component unload'
            report['map_server_destructor_observed'] = probe.spin_until(
                lambda: any(event['name'] == 'map_server' and event['message'] == 'Destroying'
                            for event in probe.events), 3)
            assert report['map_server_destructor_observed'], 'no destructor log'
        elif args.interrupt_map:
            request = LoadMap.Request()
            request.map_url = str(Path(args.interrupt_map).resolve())
            previous = len(probe.events)
            probe.load.call_async(request)
            assert probe.spin_until(lambda: any('Handling LoadMap' in event['message']
                                                for event in probe.events[previous:]), 5), \
                'LoadMap did not start before signal'
            report['load_in_progress_at_signal'] = True
        started = time.monotonic()
        # ros2 launch expects Ctrl-C to reach its process group, including children.
        assert os.getpgid(parent.pid) == parent.pid, 'launch must own its process group'
        os.killpg(parent.pid, signal.SIGINT)
        report['signal_delivery'] = 'launch process group'
        deadline = started + 115
        diagnosed = False
        while time.monotonic() < deadline and (alive(parent) or any(alive(p) for p in children)):
            probe.spin_until(lambda: False, 0.1)
            if time.monotonic() - started > 15 and not diagnosed:
                for container in containers:
                    if alive(container):
                        with (output / f'hung_{container.pid}.gdb.txt').open('w') as log:
                            try:
                                subprocess.run(['gdb', '-q', '-batch', '-p', str(container.pid),
                                                '-ex', 'set pagination off',
                                                '-ex', 'thread apply all bt 12'],
                                               stdout=log, stderr=log, timeout=8)
                            except subprocess.TimeoutExpired:
                                pass
                diagnosed = True
        report['stop_seconds'] = time.monotonic() - started
        report['survivors'] = [p.pid for p in [parent] + children if alive(p)]
        logs = list(Path('/home/ros/.ros/log').glob(f'*-{parent.pid}/launch.log'))
        text = logs[-1].read_text() if logs else ''
        (output / 'original_launch.log').write_text(text)
        report['exit_errors'] = [line for line in text.splitlines() if any(
            word in line for word in ['process has died', 'SIGKILL', 'SIGTERM',
                                      'Failed', 'Traceback', 'SIGSEGV'])]
        report['stop_clean'] = not report['survivors'] and not report['exit_errors']
        if stdout_target.is_file():
            captured = stdout_target.read_text(errors='replace')
            report['component_teardown_complete'] = (
                'All components destroyed with context still valid' in captured)
            report['destructed_nodes'] = re.findall(
                r'\[([^\]]+)\]: Destroying\s*$', captured, re.MULTILINE)
            (output / 'component_teardown.log').write_text('\n'.join(
                line for line in captured.splitlines() if any(word in line for word in [
                    'shutdown complete', 'Destroying', 'components destroyed', 'Stop requested',
                    'Failed to change state', 'terminate called'])) + '\n')
        if args.require_component_destructors:
            assert report.get('component_teardown_complete'), 'component teardown incomplete'
    except Exception as error:
        report['error'] = f'{type(error).__name__}: {error}'
    finally:
        # Restore availability even after a teardown failure; record every forced kill.
        report['forced_cleanup'] = []
        for process in reversed(children + [parent]):
            if alive(process):
                report['forced_cleanup'].append(process.pid)
                process.kill()
        probe.events.clear()
        with (output / 'restarted.log').open('w') as log:
            restarted = subprocess.Popen(command, cwd=cwd, env=environment, stdout=log,
                                         stderr=log, stdin=subprocess.DEVNULL,
                                         start_new_session=True)
        report['restarted_launch_pid'] = restarted.pid
        (output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
        started = time.monotonic()
        ready = False
        while time.monotonic() - started < 90 and restarted.poll() is None:
            try:
                probe.health()
                ready = True
                break
            except (AssertionError, RuntimeError, TimeoutError):
                probe.spin_until(lambda: False, 0.5)
        report['restart_ready'] = ready
        report['restart_seconds'] = time.monotonic() - started
        report['passed'] = (report.get('stop_clean', False) and ready and
                            not report['forced_cleanup'] and 'error' not in report)
        (output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(report), flush=True)
        probe.event_file.close()
        probe.node.destroy_node()
        rclpy.shutdown()
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
