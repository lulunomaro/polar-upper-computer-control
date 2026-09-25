"""Build and run fire_control_center_hold.cpp inside aa_cam.

Copy both files into aa_cam:/tmp, source /opt/ros/jazzy/setup.bash, then run
python3 /tmp/run_fire_control_center_hold.py. Requires a built workspace at /ws.
"""

import json
import os
import shlex
import subprocess
from pathlib import Path


build = Path("/ws/build/rmcs_auto_aim_v2/compile_commands.json")
commands = json.loads(build.read_text())
source = next(item for item in commands if item["file"].endswith("/src/kernel/fire_control.cpp"))
original = shlex.split(source["command"])
includes = []
for index, token in enumerate(original):
    if token.startswith("-I"):
        includes.append(token)
    elif token == "-isystem":
        includes.extend((token, original[index + 1]))

output = Path("/tmp/fire_control_center_hold_test")
subprocess.run(
    [
        "/usr/bin/g++-14", "-std=c++23", "-O2", "-I/usr/include/eigen3",
        *includes, "/tmp/fire_control_center_hold_test.cpp",
        "-L/ws/install/lib", "-lrmcs_auto_aim_v2_kernel",
        "-lrmcs_auto_aim_v2_module", "-lrmcs_auto_aim_v2_utility", "-lyaml-cpp",
        "-Wl,-rpath,/ws/install/lib", "-o", str(output),
    ],
    check=True,
)
environment = os.environ.copy()
environment["LD_LIBRARY_PATH"] = "/ws/install/lib:" + environment.get("LD_LIBRARY_PATH", "")
subprocess.run([str(output)], check=True, env=environment)
