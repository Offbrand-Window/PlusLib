#!/usr/bin/env python3
"""Stress the production scheduler with actual host mutexes and concurrent callers."""
from pathlib import Path
import os
import subprocess
import tempfile

here = Path(__file__).resolve().parent
root = here.parents[1]
mock = root / "tests/host"
with tempfile.TemporaryDirectory(prefix="pluslib-scheduler-") as directory:
    d = Path(directory)
    for name in ("pros/rtos.hpp", "pros/rtos.h", "pros/misc.hpp", "pros/misc.h", "pros/imu.hpp",
                 "pros/motors.h", "pros/motors.hpp", "pros/motor_group.hpp", "pros/adi.hpp",
                 "pros/rotation.hpp", "lemlib/logger/logger.hpp"):
        f = d / name
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_text('#pragma once\n#include "pros_mock.hpp"\n')
    fmt = d / "fmt/core.h"
    fmt.parent.mkdir()
    fmt.write_text('#pragma once\n#include <string>\nnamespace fmt {template<class...T> std::string format(T&&...){return {};}}\n')
    src = root / "src/lemlib"
    units = [src / f for f in ("pose.cpp", "util.cpp", "pid.cpp", "timer.cpp", "exitcondition.cpp",
                               "chassis/chassis.cpp", "chassis/motions/dispatch.cpp","chassis/motions/telemetry.cpp")]
    exe = d / "stress"
    cmd = [os.environ.get("CXX","c++"), "-std=c++23", "-O1", "-g", "-pthread", "-DPLUSLIB_THREADED_SCHEDULER",
           "-I"+str(d), "-I"+str(mock), "-Iinclude", "-Iinclude/lemlib", "-include", str(mock/"pros_mock.hpp")]
    if os.environ.get("SANITIZE"):
        cmd += ["-fno-omit-frame-pointer", "-fsanitize=address,undefined"]
    if os.environ.get("TSAN"):
        cmd += ["-fsanitize=thread"]
    subprocess.run([*cmd, *units, here/"stress.cpp", "-o", exe], cwd=root, check=True)
    subprocess.run([exe], cwd=root, check=True,timeout=60)
