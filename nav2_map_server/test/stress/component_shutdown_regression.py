#!/usr/bin/env python3
# Copyright (c) 2026 Capella
# Licensed under the Apache License, Version 2.0.
"""Signal a composed map server while DDS publication is deliberately blocked."""

import argparse
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
from composition_interfaces.srv import LoadNode
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import LoadMap
import rclpy
from rclpy.parameter import Parameter

from map_switch_stress import generate_maps


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--container-executable', default=str(
        Path(get_package_prefix('nav2_util')) / 'lib/nav2_util/component_container_isolated'))
    parser.add_argument('--delay-library', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--domain-id', type=int, default=185)
    args = parser.parse_args()
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=True)
    maps = generate_maps(output, ['96x64'])
    namespace = '/shutdown_test_' + str(os.getpid())
    os.environ['ROS_DOMAIN_ID'] = str(args.domain_id)
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    environment = os.environ.copy()
    environment.update(LD_PRELOAD=str(Path(args.delay_library).resolve()),
                       MAP_SWITCH_TEST_TOPIC=namespace + '/map',
                       MAP_SWITCH_TEST_PUBLISH_DELAY='4.5')
    report = {'passed': False, 'arguments': vars(args)}
    log = (output / 'container.log').open('w')
    process = subprocess.Popen(
        [args.container_executable, '--ros-args', '-r', '__ns:=' + namespace,
         '-r', '__node:=test_container'], env=environment, stdout=log, stderr=log,
        start_new_session=True)
    rclpy.init()
    node = rclpy.create_node('shutdown_test_client', namespace=namespace)

    def spin_until(predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return True
            rclpy.spin_once(node, timeout_sec=0.03)
        return predicate()

    def call(client, request, timeout=15):
        assert client.wait_for_service(timeout_sec=timeout), client.srv_name
        future = client.call_async(request)
        assert spin_until(future.done, timeout), 'service timeout: ' + client.srv_name
        return future.result()

    try:
        loading = node.create_client(LoadNode, 'test_container/_container/load_node')
        for package, plugin, name, parameters in [
                ('nav2_map_server', 'nav2_map_server::MapServer', 'map_server',
                 [Parameter('yaml_filename', value='')]),
                ('nav2_lifecycle_manager', 'nav2_lifecycle_manager::LifecycleManager',
                 'lifecycle_manager_localization',
                 [Parameter('autostart', value=True),
                  Parameter('node_names', value=['map_server'])])]:
            request = LoadNode.Request()
            request.package_name = package
            request.plugin_name = plugin
            request.node_name = name
            request.node_namespace = namespace
            request.parameters = [parameter.to_parameter_msg() for parameter in parameters]
            response = call(loading, request)
            assert response.success, response.error_message
        state = node.create_client(GetState, 'map_server/get_state')
        deadline = time.monotonic() + 15
        while call(state, GetState.Request()).current_state.id != 3:
            assert time.monotonic() < deadline, 'activation timeout'
            spin_until(lambda: False, 0.1)
        spin_until(lambda: False, 0.5)
        client = node.create_client(LoadMap, 'map_server/load_map')
        assert client.wait_for_service(timeout_sec=5)
        request = LoadMap.Request()
        request.map_url = maps[0]['path']
        future = client.call_async(request)
        assert spin_until(lambda: '[map_switch_fault]' in
                          (output / 'container.log').read_text(), 10), 'publish did not block'
        started = time.monotonic()
        os.killpg(process.pid, signal.SIGINT)
        assert spin_until(lambda: process.poll() is not None, 25), 'container did not exit'
        report['stop_seconds'] = time.monotonic() - started
        report['exit_code'] = process.returncode
        text = (output / 'container.log').read_text()
        assert process.returncode == 0, f'exit code {process.returncode}'
        assert re.search(r'\[[^\]]+\.map_server\]: Destroying\s*$', text, re.MULTILINE), \
            'map server destructor missing'
        assert 'All components destroyed with context still valid' in text
        assert 'terminate called' not in text
        assert 'CRITICAL FAILURE' not in text
        assert 'Failed to change state' not in text
        assert future.done() and future.result().result == 0, 'in-flight load did not finish'
        report['passed'] = True
    except Exception as error:
        report['error'] = f'{type(error).__name__}: {error}'
    finally:
        if process.poll() is None:
            process.kill()
            process.wait(timeout=5)
            report['forced_kill'] = True
        log.close()
        (output / 'report.json').write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(report), flush=True)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
