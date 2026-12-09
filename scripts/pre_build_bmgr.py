"""
PlatformIO pre-build script: generate components/gen_bmgr_codes/ from the board
YAML definitions BEFORE CMake configures the ESP-IDF project.

PlatformIO drives ESP-IDF via CMake + Ninja and does not invoke idf.py, so
esp_board_manager's idf_ext.py hook never runs. Calling gen_bmgr_config_codes.py
here in a `pre:` script ensures components/gen_bmgr_codes/ exists and is
up-to-date before espidf.py runs CMake.
"""

import os
import subprocess
import sys
from pathlib import Path

Import("env")  # noqa: F821 — PlatformIO SCons builtin

_BOARD_NAME = "esp32_s31_korvo1"
_OLD_PATCH_SENTINEL = "esp_board_subdevice_pull"


def _needs_generation(project_dir: Path, board_dir: Path, gen_dir: Path) -> bool:
    cmake_file = gen_dir / "CMakeLists.txt"
    metadata_file = gen_dir / "gen_board_metadata.yaml"
    if not cmake_file.is_file() or not metadata_file.is_file():
        return True

    # Regenerate if the old workaround patched CMakeLists.txt.
    if _OLD_PATCH_SENTINEL in cmake_file.read_text(encoding="utf-8", errors="ignore"):
        return True

    gen_mtime = metadata_file.stat().st_mtime
    for src in board_dir.rglob("*"):
        if src.is_file() and src.stat().st_mtime > gen_mtime:
            return True

    return False


def _generate_bmgr_codes() -> None:
    project_dir = Path(env.subst("$PROJECT_DIR"))
    board_dir = project_dir / "components" / _BOARD_NAME
    gen_dir = project_dir / "components" / "gen_bmgr_codes"

    # Remove leftover workaround file if present.
    old_pull = gen_dir / "esp_board_subdevice_pull.c"
    if old_pull.is_file():
        old_pull.unlink()
        print("[pre_build_bmgr] Removed obsolete esp_board_subdevice_pull.c.")

    if not _needs_generation(project_dir, board_dir, gen_dir):
        return

    generator = (
        project_dir
        / "managed_components"
        / "espressif__esp_board_manager"
        / "gen_bmgr_config_codes.py"
    )
    if not generator.is_file():
        print(
            "[pre_build_bmgr] managed_components not fetched yet; "
            "skipping pre-CMake generation."
        )
        return

    platform = env.PioPlatform()
    framework_dir = platform.get_package_dir("framework-espidf")
    if not framework_dir:
        sys.stderr.write(
            "\n[pre_build_bmgr] ERROR: Could not locate framework-espidf package.\n"
        )
        env.Exit(1)

    run_env = dict(os.environ)
    run_env["IDF_PATH"] = framework_dir
    existing_pp = run_env.get("PYTHONPATH", "")
    run_env["PYTHONPATH"] = (
        f"{generator.parent}{os.pathsep}{existing_pp}"
        if existing_pp
        else str(generator.parent)
    )

    print(f"[pre_build_bmgr] Generating components/gen_bmgr_codes/ for {_BOARD_NAME}...")
    result = subprocess.run(
        [
            sys.executable,
            str(generator),
            "-b",
            _BOARD_NAME,
            "-c",
            str(board_dir),
            "--project-dir",
            str(project_dir),
        ],
        cwd=str(project_dir),
        env=run_env,
    )
    if result.returncode != 0:
        sys.stderr.write(
            f"\n[pre_build_bmgr] ERROR: gen_bmgr_config_codes.py failed (exit {result.returncode}).\n"
        )
        env.Exit(result.returncode)

    # Invalidate CMake cache so espidf.py picks up any added/removed generated files.
    cmake_cache = Path(env.subst("$BUILD_DIR")) / "CMakeCache.txt"
    if cmake_cache.is_file():
        cmake_cache.unlink()

    print("[pre_build_bmgr] Board manager code generation complete.")


_generate_bmgr_codes()
