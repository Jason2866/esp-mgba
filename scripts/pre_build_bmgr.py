"""
PlatformIO pre-build script: generate components/gen_bmgr_codes/ via idf.py bmgr.

This script runs before every PlatformIO build. It checks whether
components/gen_bmgr_codes/ exists and contains files. If not, it invokes:

    idf.py bmgr -b esp32_s31_korvo1

which reads YAML board definitions from components/esp32_s31_korvo1/ and
generates C source code into components/gen_bmgr_codes/.

Requirements:
- IDF_PATH must be set in the environment and point to the ESP-IDF root.
- ESP-IDF >= 6.1.0 is required (ESP32-S31 support).
"""

import os
import subprocess
import sys

Import("env")  # noqa: F821  — PlatformIO injects this builtin


def _gen_bmgr_codes_is_populated(project_dir):
    """Return True if components/gen_bmgr_codes/ exists and has at least one file."""
    gen_dir = os.path.join(project_dir, "components", "gen_bmgr_codes")
    if not os.path.isdir(gen_dir):
        return False
    for entry in os.scandir(gen_dir):
        if entry.is_file():
            return True
    return False


def run_bmgr(source, target, env):  # noqa: ARG001
    project_dir = env.subst("$PROJECT_DIR")

    if _gen_bmgr_codes_is_populated(project_dir):
        print("[pre_build_bmgr] components/gen_bmgr_codes/ already populated — skipping bmgr.")
        return

    idf_path = os.environ.get("IDF_PATH")
    if not idf_path:
        print(
            "\n[pre_build_bmgr] ERROR: IDF_PATH is not set in the environment.\n"
            "  The board manager code generator (idf.py bmgr) requires ESP-IDF.\n"
            "  Set IDF_PATH to your ESP-IDF root directory, e.g.:\n"
            "    export IDF_PATH=~/esp/esp-idf\n"
            "  Then source the IDF environment script:\n"
            "    . $IDF_PATH/export.sh\n",
            file=sys.stderr,
        )
        env.Exit(1)

    idf_py = os.path.join(idf_path, "tools", "idf.py")
    if not os.path.isfile(idf_py):
        print(
            f"\n[pre_build_bmgr] ERROR: idf.py not found at {idf_py}\n"
            f"  IDF_PATH is set to: {idf_path}\n"
            "  Verify that IDF_PATH points to a valid ESP-IDF installation.\n",
            file=sys.stderr,
        )
        env.Exit(1)

    print("[pre_build_bmgr] Generating components/gen_bmgr_codes/ via idf.py bmgr ...")
    result = subprocess.run(
        [sys.executable, idf_py, "bmgr", "-b", "esp32_s31_korvo1"],
        cwd=project_dir,
        env=os.environ,
    )
    if result.returncode != 0:
        print(
            f"\n[pre_build_bmgr] ERROR: idf.py bmgr exited with code {result.returncode}.\n"
            "  Check the output above for details.\n",
            file=sys.stderr,
        )
        env.Exit(result.returncode)

    print("[pre_build_bmgr] bmgr generation complete.")


env.AddPreAction("$BUILD_DIR/${PROGNAME}.elf", run_bmgr)  # noqa: F821
