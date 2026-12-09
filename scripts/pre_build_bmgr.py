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

import os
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

    # Provide IDF_PATH so the generator can detect the IDF version and emit
    # the correct API (in_color_format/out_color_format for IDF >= 6, 
    # bits_per_pixel for older). Without it get_idf_version() returns (0,0,0)
    # and the generator falls back to the old bits_per_pixel field which no
    # longer exists in esp_lcd_rgb_panel_config_t on IDF 6.x.
    platform = env.PioPlatform()
    framework_dir = platform.get_package_dir("framework-espidf")
    if not framework_dir:
        sys.stderr.write("\n[pre_build_bmgr] ERROR: Could not locate framework-espidf package.\n")
        env.Exit(1)

    run_env = dict(os.environ)
    run_env["IDF_PATH"] = framework_dir

    print("[pre_build_bmgr] Generating components/gen_bmgr_codes/ ...")
    print("[pre_build_bmgr] IDF_PATH={}".format(framework_dir))
    result = subprocess.run(
        [
            sys.executable,
            str(generator),
            "-b", "esp32_s31_korvo1",
            "-c", str(board_dir),
            "--project-dir", str(project_dir),
        ],
        cwd=str(project_dir),
        env=run_env,
    )

    if result.returncode != 0:
        sys.stderr.write(
            "\n[pre_build_bmgr] ERROR: gen_bmgr_config_codes.py failed (exit code {}).\n"
            "  Check the output above for details.\n".format(result.returncode)
        )
        env.Exit(result.returncode)

    print("[pre_build_bmgr] Board manager code generation complete.")

    # The CMake configure step ran before this script generated the components.
    # Delete CMakeCache.txt so PlatformIO re-runs CMake on the next build and
    # picks up the newly created gen_bmgr_codes and esp32_s31_korvo1 components.
    cmake_cache = Path(env.subst("$BUILD_DIR")) / "CMakeCache.txt"
    if cmake_cache.is_file():
        cmake_cache.unlink()
        print("[pre_build_bmgr] Deleted CMakeCache.txt — CMake will reconfigure on next build.")
        print("[pre_build_bmgr] Please run 'pio run' once more to complete the build.")
        env.Exit(0)  # Exit cleanly; the next run will succeed.


env.AddPreAction("$BUILD_DIR/${PROGNAME}.elf", run_bmgr)  # noqa: F821
