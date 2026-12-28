#!/usr/bin/env python3
"""Build the real motion translation units with local-only deterministic V5 I/O substitutes."""
import os
from pathlib import Path
import subprocess
import tempfile

here = Path(__file__).resolve().parent
root = here.parents[1]
with tempfile.TemporaryDirectory(prefix="pluslib-motion-test-") as d:
    build = Path(d)
    for name in ("pros/rtos.hpp", "pros/rtos.h", "pros/misc.hpp", "pros/misc.h", "pros/imu.hpp", "pros/motors.h",
                 "pros/motors.hpp", "pros/motor_group.hpp", "pros/adi.hpp", "pros/rotation.hpp",
                 "lemlib/logger/logger.hpp"):
        stub = build / name
        stub.parent.mkdir(parents=True, exist_ok=True)
        stub.write_text('#pragma once\n#include "pros_mock.hpp"\n')
    fmt = build / "fmt/core.h"
    fmt.parent.mkdir()
    fmt.write_text('#pragma once\n#include <string>\nnamespace fmt {template<class...T> std::string format(T&&...){return {};}}\n')
    src = root / "src/lemlib"
    motion = src / "chassis/motions"
    units = [src/n for n in ("pose.cpp","pid.cpp","util.cpp","timer.cpp","exitcondition.cpp","chassis/chassis.cpp")]
    motion_units = sorted(motion.glob("*.cpp"))
    exe = build / "motion_tests"
    cmd = [os.environ.get("CXX","c++"), "-std=c++23","-pthread", "-O1", "-g", "-I"+str(build), "-I"+str(here),
           "-Iinclude", "-Iinclude/lemlib", "-include", str(here/"pros_mock.hpp")]
    if os.environ.get("PLUSLIB_BASELINE_ONLY"): cmd += ["-DPLUSLIB_BASELINE_ONLY"]
    if os.environ.get("SANITIZE"):
        cmd += ["-fsanitize=address,undefined", "-fno-omit-frame-pointer"]
    if not os.environ.get("PLUSLIB_BASELINE_ONLY"):
        odom = build / "distance_checks"
        subprocess.run([*cmd, *units, src/"chassis/odom.cpp", here/"distance_checks.cpp", "-o", odom],
                       cwd=root, check=True)
        subprocess.run([str(odom)], cwd=root, check=True, timeout=30)
    subprocess.run([*cmd,*units,*motion_units,str(here/"motion_checks.cpp"),"-o",str(exe)],cwd=root,check=True)
    subprocess.run([str(exe)],cwd=root,check=True,timeout=30)
    if not os.environ.get("PLUSLIB_BASELINE_ONLY"):
        # Separate process so the allocation counter cannot affect worker threads.
        stress = build / "pid_schedule_stress"
        subprocess.run([*cmd,str(src/"pid.cpp"),str(here/"pid_schedule_stress.cpp"),"-o",str(stress)],cwd=root,check=True)
        subprocess.run([str(stress)],cwd=root,check=True,timeout=30)
