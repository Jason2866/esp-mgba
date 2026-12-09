"""
PlatformIO pre-build script: generate components/gen_bmgr_codes/ via
the board manager's own Python generator script.

PlatformIO drives the ESP-IDF build directly via CMake + Ninja and never
calls idf.py. The board manager code generator is a plain Python script
(managed_components/espressif__esp_board_manager/gen_bmgr_config_codes.py)
that can be called directly without any IDF toolchain dependency.

This script runs before every PlatformIO build. It is a no-op when
components/gen_bmgr_codes/ is already populated.
"""

import subprocess
import sys
from pathlib import Path

Import("env")  # noqa: F821 — PlatformIO SCons builtin


def _gen_bmgr_codes_is_populated(project_dir):
    gen_dir = Path(project_dir) / "components" / "gen_bmgr_codes"
    if not gen_dir.is_dir():
        return False
    return any(entry.is_file() for entry in gen_dir.iterdir())


def run_bmgr(source, target, env):  # noqa: ARG001
    project_dir = Path(env.subst("$PROJECT_DIR"))

    if _gen_bmgr_codes_is_populated(project_dir):
        print("[pre_build_bmgr] components/gen_bmgr_codes/ already populated — skipping.")
        return

    generator = project_dir / "managed_components" / "espressif__esp_board_manager" / "gen_bmgr_config_codes.py"
    if not generator.is_file():
        sys.stderr.write(
            "\n[pre_build_bmgr] ERROR: generator script not found at {}\n"
            "  Run 'pio run' once so PlatformIO fetches managed components first,\n"
            "  or run 'idf.py reconfigure' to populate managed_components/.\n".format(generator)
        )
        env.Exit(1)

    board_dir = project_dir / "components" / "esp32_s31_korvo1"

    print("[pre_build_bmgr] Generating components/gen_bmgr_codes/ ...")
    result = subprocess.run(
        [
            sys.executable,
            str(generator),
            "-b", "esp32_s31_korvo1",
            "-c", str(board_dir),
            "--project-dir", str(project_dir),
        ],
        cwd=str(project_dir),
    )

    if result.returncode != 0:
        sys.stderr.write(
            "\n[pre_build_bmgr] ERROR: gen_bmgr_config_codes.py failed (exit code {}).\n"
            "  Check the output above for details.\n".format(result.returncode)
        )
        env.Exit(result.returncode)

    print("[pre_build_bmgr] Board manager code generation complete.")


env.AddPreAction("$BUILD_DIR/${PROGNAME}.elf", run_bmgr)  # noqa: F821
