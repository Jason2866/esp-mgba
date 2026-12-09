"""
PlatformIO post-framework script: preserve --whole-archive around ESP-IDF
components that set WHOLE_ARCHIVE TRUE in CMakeLists.txt.

pioarduino's espidf.py extracts `-Wl,--whole-archive` / `-Wl,--no-whole-archive`
from CMake's link command fragments into LINKFLAGS as an empty pair while moving
all `.a` archives into LIBS. As a result, static-const linker-section entries
(such as esp_board_manager's `.esp_board_entries_desc` and
`.esp_board_extra_func` descriptors, and gen_bmgr_codes's `setup_device.c`)
are dropped by the linker.

This script inspects CMake's generated build.ninja for libraries bracketed by
`-Wl,--whole-archive` ... `-Wl,--no-whole-archive` and re-applies those brackets
in LINKFLAGS.
"""

import re
from pathlib import Path

Import("env")  # noqa: F821 — PlatformIO SCons builtin

_WHOLE_ARCHIVE_RE = re.compile(
    r"-Wl,--whole-archive\s+(.*?)\s+-Wl,--no-whole-archive",
    re.DOTALL,
)


def _find_whole_archive_libs(build_dir: Path) -> list[Path]:
    build_ninja = build_dir / "build.ninja"
    if not build_ninja.is_file():
        return []

    text = build_ninja.read_text(encoding="utf-8", errors="ignore")
    libs: list[Path] = []
    seen: set[Path] = set()
    for match in _WHOLE_ARCHIVE_RE.finditer(text):
        for token in match.group(1).split():
            if not token.endswith(".a"):
                continue
            lib_path = Path(token)
            if not lib_path.is_absolute():
                lib_path = build_dir / lib_path
            if lib_path not in seen:
                seen.add(lib_path)
                libs.append(lib_path)
    return libs


def _apply_whole_archive() -> None:
    build_dir = Path(env.subst("$BUILD_DIR"))
    whole_archive_libs = _find_whole_archive_libs(build_dir)
    if not whole_archive_libs:
        return

    # Remove the unpaired/empty -Wl,--whole-archive / -Wl,--no-whole-archive
    # flags that espidf.py placed into LINKFLAGS.
    linkflags = [
        f
        for f in env.get("LINKFLAGS", [])
        if f not in ("-Wl,--whole-archive", "-Wl,--no-whole-archive")
    ]
    for lib_path in whole_archive_libs:
        linkflags.extend(
            ["-Wl,--whole-archive", str(lib_path), "-Wl,--no-whole-archive"]
        )
    env.Replace(LINKFLAGS=linkflags)

    print(
        "[post_build_bmgr] Applied --whole-archive to: "
        + ", ".join(p.name for p in whole_archive_libs)
    )


_apply_whole_archive()
