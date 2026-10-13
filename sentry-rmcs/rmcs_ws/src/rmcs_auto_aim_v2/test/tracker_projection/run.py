#!/usr/bin/env python3
"""Build/run a self-contained Jacobian regression with already installed dependencies.

Standard install: python run.py --include-prefix /usr --library-dir /usr/lib/x86_64-linux-gnu
Portable bundle: pass its deps/usr prefix and the directory containing libopencv_*.so*.
This entry point does not download, mutate Git, or invoke external services.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess

p = argparse.ArgumentParser()
p.add_argument('--include-prefix', type=Path, default=Path('/usr'))
p.add_argument('--library-dir', type=Path, default=Path('/usr/lib/x86_64-linux-gnu'))
p.add_argument('--build-dir', type=Path, default=Path('build-tracker-projection'))
p.add_argument('--sanitizers', action='store_true')
p.add_argument('--model', action='store_true', help='Also compile the production RobotModel geometry regression')
a = p.parse_args()
root = Path(__file__).resolve().parents[2]
out = a.build_dir.resolve()
out.mkdir(parents=True, exist_ok=True)
cxx = shutil.which(os.environ.get('CXX', 'c++'))
if not cxx:
    p.error('A C++23 compiler is required')
flags = ['-std=c++23', '-O1', '-g0', '-Wall', '-Wextra', '-Wpedantic', '-Werror', '-I' + str(root / 'src')]
for include in ['include', 'include/eigen3', 'include/opencv4']:
    flags += ['-isystem', str(a.include_prefix.resolve() / include)]
if a.sanitizers:
    flags += ['-fsanitize=address,undefined', '-fno-omit-frame-pointer']
source = root / 'test/tracker_projection_jacobian_test.cpp'
consistency = root / 'test/tracker_observation_consistency_test.cpp'
libs = []
for name in ['calib3d', 'core']:
    matches = sorted(a.library_dir.resolve().glob('libopencv_' + name + '.so*'))
    if not matches:
        p.error('Missing OpenCV runtime library: ' + name)
    libs.append(str(matches[0]))
commands = []
def run(label, command):
    commands.append({"stage": label, "arguments": command})
    with (out / (label + '.log')).open('w') as f:
        subprocess.run(command, stdout=f, stderr=f, check=True)
run('consistency_syntax', [cxx, *flags, '-fsyntax-only', str(consistency)])
run('consistency_build', [cxx, *flags, str(consistency), '-o', str(out / 'tracker_observation_consistency_test')])
with (out / 'consistency_result.log').open('w') as f:
    subprocess.run([str(out / 'tracker_observation_consistency_test')], stdout=f, stderr=f, check=True,
        env=dict(os.environ, ASAN_OPTIONS='detect_leaks=0'))
run('syntax', [cxx, *flags, '-fsyntax-only', str(source)])
run('build', [cxx, *flags, str(source), *libs, '-o', str(out / 'tracker_projection_jacobian_test')])
env = dict(os.environ, ASAN_OPTIONS='detect_leaks=0')
result = subprocess.run([str(out / 'tracker_projection_jacobian_test')], text=True, capture_output=True, env=env)
(out / 'result.log').write_text(result.stdout + result.stderr)
print(result.stdout + result.stderr, end='')
if result.returncode:
    raise SystemExit(result.returncode)
if a.model:
    model_flags = ['-I' + str(root / 'test/tracker_projection/shims'), *flags]
    sources = [root / 'test/tracker_model_rotation_test.cpp',
        *[root / 'src' / name for name in ['module/tracker/model/robot.cpp',
            'utility/math/robot.cpp', 'utility/math/camera.cpp',
            'utility/math/reprojection.cpp', 'utility/math/solve_pnp/pnp_solution.cpp']]]
    objects = []
    for index, item in enumerate(sources):
        obj = out / ('model_' + str(index) + '.o')
        run('model_' + str(index) + '_syntax', [cxx, *model_flags, '-fsyntax-only', str(item)])
        run('model_' + str(index) + '_build', [cxx, *model_flags, '-c', str(item), '-o', str(obj)])
        objects.append(str(obj))
    run('model_link', [cxx, *model_flags, *objects, *libs, '-o', str(out / 'tracker_model_rotation_test')])
    result = subprocess.run([str(out / 'tracker_model_rotation_test')], text=True, capture_output=True, env=env)
    (out / 'model_result.log').write_text(result.stdout + result.stderr)
    print(result.stdout + result.stderr, end='')
    if result.returncode:
        raise SystemExit(result.returncode)
    readiness = root / 'test/tracker_posterior_readiness_test.cpp'
    ready_obj = out / 'readiness.o'
    run('readiness_syntax', [cxx, *model_flags, '-fsyntax-only', str(readiness)])
    run('readiness_build', [cxx, *model_flags, '-c', str(readiness), '-o', str(ready_obj)])
    yaml = sorted(a.library_dir.resolve().glob('libyaml-cpp.so*'))
    if not yaml:
        p.error('Missing yaml-cpp runtime library')
    run('readiness_link', [cxx, *model_flags, str(ready_obj), *objects[1:], *libs, str(yaml[0]),
        '-o', str(out / 'tracker_posterior_readiness_test')])
    fixture = root / 'test/tracker_projection/fixtures/initial_association.json'
    result = subprocess.run([str(out / 'tracker_posterior_readiness_test'), str(fixture)],
        text=True, capture_output=True, env=env)
    (out / 'readiness_result.log').write_text(result.stdout + result.stderr)
    print(result.stdout + result.stderr, end='')
manifest = {'commands': commands, 'file_sha256': {str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest()
    for path in sorted(root.rglob('*')) if path.is_file() and path.suffix in ['.cpp', '.hpp', '.json', '.py']},
    'sanitizers': a.sanitizers, 'model_suite': a.model, 'exit_code': result.returncode}
(out / 'test_manifest.json').write_text(json.dumps(manifest, indent=2))
raise SystemExit(result.returncode)
