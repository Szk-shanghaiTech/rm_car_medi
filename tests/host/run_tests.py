#!/usr/bin/env python3
"""Build real production sources with host stubs; binaries never enter the tree."""
import argparse
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

HOST = Path(__file__).resolve().parent
ROOT = HOST.parent.parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--header-only", action="store_true", help="run header tests before chassis.c lands")
    args = parser.parse_args()
    cc = shlex.split(os.environ.get("CC", "clang"))
    common = ["-std=c11", "-Wall", "-Wextra", "-Werror", "-Wpedantic", "-Wshadow",
              "-Wconversion", "-Wstrict-prototypes", "-g", "-O1", "-fno-omit-frame-pointer",
              "-fsanitize=address,undefined", "-I" + str(HOST / "stubs"),
              "-I" + str(ROOT / "Application/Inc"), "-I" + str(ROOT / "Framework/Inc")]
    suites = [("motion", [HOST / "test_motion.c"])]
    if not args.header_only:
        suites.append(("chassis", [HOST / "test_chassis.c", ROOT / "Application/Src/chassis.c",
                                   ROOT / "Framework/Src/algorithm/pid.c"]))
    env = os.environ.copy()
    # Apple clang ASan supports address checks but not LeakSanitizer.
    env.setdefault("ASAN_OPTIONS", "detect_leaks=" + ("0" if sys.platform == "darwin" else "1") + ":halt_on_error=1")
    env.setdefault("UBSAN_OPTIONS", "halt_on_error=1:print_stacktrace=1")
    with tempfile.TemporaryDirectory(prefix="rm-chassis-host-") as temporary:
        for name, sources in suites:
            output = Path(temporary) / name
            command = cc + common + [str(s) for s in sources] + ["-lm", "-o", str(output)]
            print("+ " + shlex.join(command), flush=True)
            subprocess.run(command, check=True)
            subprocess.run([str(output)], env=env, check=True)
    print("All requested host suites passed (ASan + UBSan).", flush=True)


if __name__ == "__main__":
    main()
