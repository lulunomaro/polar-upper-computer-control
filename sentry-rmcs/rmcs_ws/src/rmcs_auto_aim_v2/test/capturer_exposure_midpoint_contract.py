#!/usr/bin/env python3
"""Compile the actual capturer initializer with the real BoardClock definition.

This deliberately does not mock ROS, MVS or a running camera. It verifies the
exposure duration arithmetic plus the source callback/consumer contract only.
Use --package-root to run the same assertions on a before/after source tree.
"""
import argparse
import json
from pathlib import Path
import shutil
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--package-root', type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument('--board-clock-header', type=Path)
    args = parser.parse_args()
    root = args.package_root.resolve()
    header = (args.board_clock_header or root.parent / 'rmcs_msgs/include/rmcs_msgs/board_clock.hpp').resolve()
    if not header.is_file():
        parser.error('A real rmcs_msgs/board_clock.hpp is required; pass --board-clock-header')
    capturer = (root / 'src/io/capturer/capturer.cpp').read_text()
    camera = (root / 'src/io/capturer/hikcamera.hpp').read_text()
    buffer = (root / 'src/io/capturer/imu_snapshot_buffer.hpp').read_text()
    start = capturer.index('half_exposure_time_(') + len('half_exposure_time_(')
    depth, end = 1, start
    while depth:
        depth += (capturer[end] == '(') - (capturer[end] == ')')
        end += 1
    initializer = capturer[start:end-1]
    # Check the production consumers, not just a helper with no call-site coverage.
    required = [
        'unmatched_signal_buffer_.emplace_back(timestamp, now)',
        'signal_input_',
        'exposure_midpoint                = signal.board_timestamp + half_exposure_time_',
        'imu_buffer_->pop(exposure_midpoint)',
        'const auto compensated_timestamp = output_frame->image_reception_timestamp - imu_delay_',
        'imu_buffer_->pop_host(compensated_timestamp)',
        'if (use_hardware_sync_)',
    ]
    for text in required:
        assert text in capturer, 'Production call-chain changed: ' + text
    assert '"ExposureTime", config.exposure_us' in camera
    assert '"LineSource", "ExposureStartActive"' in camera
    assert 'left->orientation.slerp(ratio, right->orientation)' in buffer
    cxx = shutil.which('g++')
    assert cxx, 'g++ is required'
    test = '''#include <chrono>
#include <cstdint>
#include <iostream>
#include "HEADER"
int main() {
    using Clock = rmcs_msgs::BoardClock;
    static_assert(Clock::period::num == 1 && Clock::period::den == 4000000);
    struct Config { float exposure_us; } camera_config_{};
    // Independent literal oracle: half exposure at four board ticks per us.
    // Fractional-tick results truncate toward zero (floor for nonnegative input).
    struct Case { float exposure_us; std::int64_t midpoint_ticks; };
    const Case cases[] = {
        {0.0f, 0}, {0.25f, 0}, {0.5f, 1}, {0.75f, 1}, {1.0f, 2},
        {1.25f, 2}, {2.5f, 5}, {100.0f, 200}, {2000.0f, 4000},
        {2001.0f, 4002}, {8000.0f, 16000},
    };
    bool passed = true;
    for (const auto& [exposure_us, expected] : cases) {
        camera_config_.exposure_us = exposure_us;
        const auto actual = INITIALIZER;
        // 4 ticks/us, then divide duration by two; no epoch-origin dependence.
        const auto trigger = Clock::time_point{Clock::duration{1234567890123LL}};
        const auto midpoint = trigger + actual;
        std::cout << exposure_us << " us: " << actual.count() << " ticks, expected " << expected << '\\n';
        if (actual.count() != expected || (midpoint-trigger).count() != expected) passed = false;
    }
    return passed ? 0 : 1;
}
'''.replace('HEADER', str(header)).replace('INITIALIZER', initializer)
    with tempfile.TemporaryDirectory(prefix='capturer-midpoint-') as directory:
        source = Path(directory) / 'contract.cpp'
        binary = Path(directory) / 'contract'
        source.write_text(test)
        flags = ['-std=c++20', '-Wall', '-Wextra', '-Wpedantic', '-Werror']
        subprocess.run([cxx, *flags, '-fsyntax-only', str(source)], check=True)
        subprocess.run([cxx, *flags, '-fsanitize=undefined', '-fno-sanitize-recover=all', str(source), '-o', str(binary)], check=True)
        result = subprocess.run([str(binary)], text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        print(result.stdout, end='')
        print(json.dumps({'kind':'source-expression-and-call-chain-contract', 'package_root':str(root),
            'board_clock_header':str(header), 'passed':result.returncode==0,
            'full_ros_or_hardware_test':False, 'initializer':initializer.strip()}))
        return result.returncode


if __name__ == '__main__':
    raise SystemExit(main())
