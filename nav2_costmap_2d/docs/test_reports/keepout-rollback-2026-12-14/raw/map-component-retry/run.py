import json
from pathlib import Path
import shlex
import subprocess
import sys

build_dir, evidence = map(Path, sys.argv[1:])
package_inventory = json.loads(subprocess.check_output(
    ["ctest", "--test-dir", str(build_dir), "--show-only=json-v1"], text=True))
component_tests = {"test_map_server_node", "test_map_saver_node"}
exit_code = 0
for test in package_inventory["tests"]:
    name = test["name"]
    if name not in component_tests:
        continue
    properties = {item["name"]: item["value"] for item in test["properties"]}
    command = test["command"].copy()
    if command[-2] != "--command" or not command[-1].endswith("_launch.py"):
        raise ValueError(f"Unexpected CTest invocation for {name}")
    command[3] = str(evidence / f"{name}.xml")
    command.insert(-1, "/usr/bin/python3")
    command = ["timeout", f'{properties["TIMEOUT"]:g}s', *command]
    cwd = properties["WORKING_DIRECTORY"]
    with (evidence / f"{name}.log").open("w") as output:
        print(f"Working directory: {cwd}\nCommand: {shlex.join(command)}", file=output, flush=True)
        result = subprocess.run(command, cwd=cwd, stdout=output, stderr=subprocess.STDOUT)
        print(f"Exit code: {result.returncode}", file=output)
    print(f"{name}: {result.returncode}")
    if result.returncode:
        exit_code = result.returncode
    component_tests.remove(name)
if component_tests:
    raise ValueError(f"Missing component registrations: {component_tests}")
sys.exit(exit_code)
