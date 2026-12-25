#!/usr/bin/env python3
"""Checks the GBA core's JIT and native mixer against its interpreter, on this
computer. See README.md."""

import argparse
import glob
import hashlib
import json
import os
import shlex
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "../.."))
MAIN = os.path.join(ROOT, "main")
CORE = os.path.join(MAIN, "thirdparty/mgba")
COMMANDS = os.path.join(ROOT, ".pio/build/esp32s31korvo1/compile_commands.json")
BUILD = os.path.join(HERE, "build")
GCC = os.path.expanduser("~/.platformio/packages/toolchain-riscv32-esp/bin/riscv32-esp-elf-gcc")
ARCH = ["-march=rv32imac_zicsr_zifencei", "-mabi=ilp32"]
JOBS = max(1, (os.cpu_count() or 2) - 1)

# The second one has little internal RAM for hot code and empties it all the time
VARIANTS = {"normal": [], "stress": ["-DMGBA_JIT_FAST_BYTES=24576", "-DBC_WINDOW=500", "-DROM_CACHE_BYTES=0x180000"]}


# What they have to match: without native mixer and without block cache
REFERENCE = {"interpreter": ["-DMGBA_DISABLE_BLOCKCACHE", "-DMGBA_NO_NATIVE_MIXER"]}


def newest(paths):
    return max(os.path.getmtime(p) for p in paths)


def run(cmd, **kw):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, errors="replace", timeout=600, **kw)
    except subprocess.TimeoutExpired as e:
        # What it printed until then, as bytes in spite of text=True
        out, err = (s.decode(errors="replace") if isinstance(s, bytes) else s or "" for s in (e.stdout, e.stderr))
        return subprocess.CompletedProcess(cmd, 1, out, err + "no end after ten minutes: " + " ".join(cmd))


def check(result, what):
    if result.returncode:
        sys.exit(f"{what} failed:\n{result.stderr[-4000:]}")


def firmware():
    """The core's sources and defines, as the firmware was last built."""
    with open(COMMANDS) as f:
        commands = json.load(f)
    paths = {c["file"] for c in commands if c["file"].startswith(CORE + "/")}
    sources = {os.path.realpath(p) for p in paths} | {MAIN + "/rom_cache.c"}
    memory = next(c for c in commands if c["file"].endswith("/src/gba/memory.c"))
    words = shlex.split(memory["command"]) if "command" in memory else memory["arguments"]
    skip = ("-DESP", "-DIDF", "-DMBEDTLS", "-DSOC", "-DUNITY")
    return sorted(sources), [w for w in words if w.startswith("-D") and not w.startswith(skip)]


def build(gcc, variant, main, pool):
    """The core with one of the test programs. Returns the ELF's path."""
    out = os.path.join(BUILD, variant)
    os.makedirs(out, exist_ok=True)
    flags = ARCH + ["-O2", "-g1", "-w", "-fno-strict-aliasing", "-ffunction-sections", "-fdata-sections"]
    sources, defines = firmware()
    flags += ["-Wno-implicit-function-declaration", "-DMGBA_JIT_SIM", *defines]
    for path in (HERE + "/include", CORE + "/include", CORE + "/src", MAIN):
        flags += ["-I", path]
    flags += {**VARIANTS, **REFERENCE}[variant]
    sources += [f"{HERE}/{main}.c", HERE + "/sys.c"]
    headers = newest(
        glob.glob(CORE + "/**/*.h", recursive=True) + glob.glob(MAIN + "/*.h") + glob.glob(HERE + "/include/**/*.h", recursive=True) + [__file__]
    )

    def compile_one(source):
        obj = os.path.join(out, os.path.relpath(source, ROOT).replace("/", "_") + ".o")
        if not os.path.exists(obj) or os.path.getmtime(obj) < max(os.path.getmtime(source), headers):
            check(run([gcc, *flags, "-c", source, "-o", obj]), source)
        return obj

    objects = list(pool.map(compile_one, sources))
    elf = os.path.join(out, main + ".elf")
    if not os.path.exists(elf) or os.path.getmtime(elf) < newest(objects):
        link = ["-nostartfiles", "-Wl,--gc-sections", "-Wl,-Ttext=0x10000000", "-Wl,-e,_start"]
        check(run([gcc, *ARCH, *link, *objects, "-lm", "-o", elf]), "link")
    return elf


def interpret(sim, elf, rom, seed, args):
    """The reference. It takes longest, so it is kept as long as nothing in it changes."""
    key = hashlib.sha256(repr((args.frames, seed, args.every)).encode())
    for path in (sim, elf, rom):
        with open(path, "rb") as f:
            key.update(f.read())
    kept = os.path.join(BUILD, "interpreter", key.hexdigest() + ".txt")
    if os.path.exists(kept):
        with open(kept) as f:
            return subprocess.CompletedProcess([], 0, f.read(), "")
    result = run([sim, elf, rom, "0", str(args.frames), str(seed), str(args.every)])
    if not result.returncode:
        with open(kept, "w") as f:
            f.write(result.stdout)
    return result


def find_roms(paths):
    roms = []
    for path in paths:
        if os.path.isdir(path):
            roms += sorted(glob.glob(os.path.join(glob.escape(path), "*.gba")))
        elif os.path.isfile(path):
            roms.append(path)
        else:
            sys.exit(f"{path}: not found")
    if paths and not roms:
        sys.exit("no .gba files there")
    return [os.path.abspath(r) for r in roms]


def differing_words(sim, reference, translated, rom, args, seed, frame):
    """Where in the save state the two runs differ after this frame."""
    states = []
    for elf, translate in ((reference, "0"), (translated, "1")):
        path = os.path.join(BUILD, f"state{translate}-{os.getpid()}-{seed}")
        r = run([sim, elf, rom, translate, str(frame + 1), str(seed), str(args.every), str(frame), path])
        if not r.returncode:
            with open(path, "rb") as f:
                states.append(f.read())
        if os.path.exists(path):
            os.remove(path)
        if r.returncode:
            return [f"    no state to compare, exit code {r.returncode}: " + (r.stderr.strip() or r.stdout.strip()[-500:])]
    a, b = states
    at = [i for i in range(0, len(a), 4) if a[i : i + 4] != b[i : i + 4]]
    lines = [f"    state + {i:#x}: {a[i:i+4][::-1].hex()} {b[i:i+4][::-1].hex()}" for i in at[:12]]
    return [f"    {len(at)} words of the state differ (interpreter, translated):", *lines]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("rom", nargs="*", help="GBA games or folders with them; not needed for the random tests")
    p.add_argument("--programs", type=int, default=500, help="random programs (default: %(default)s)")
    p.add_argument("--mixer", type=int, default=600, help="random mixer cases (default: %(default)s)")
    p.add_argument("--gpio", type=int, default=70, help="cases of code in the GPIO port (default: %(default)s)")
    p.add_argument("--first", type=int, default=0, help="number of the first random one, for others or to repeat one")
    p.add_argument("--frames", type=int, default=300, help="frames of each game (default: %(default)s)")
    p.add_argument("--every", type=int, default=10, help="compare every so many frames (default: %(default)s)")
    p.add_argument("--seed", type=int, default=1, help="for the buttons pressed in the games (default: %(default)s)")
    p.add_argument("--gcc", default=GCC, help="riscv32-esp-elf-gcc (default: PlatformIO's)")
    args = p.parse_args()
    if args.every < 1 or args.frames < args.every:
        p.error("--frames has to be at least --every, and that at least 1")
    if not os.path.exists(args.gcc):
        sys.exit(f"{args.gcc} not found. Build the firmware once with PlatformIO, or use --gcc.")
    if not os.path.exists(COMMANDS):
        sys.exit(f"{COMMANDS} not found. Build the firmware once with PlatformIO.")
    roms = find_roms(args.rom)

    os.makedirs(BUILD, exist_ok=True)
    sim = os.path.join(BUILD, "rvsim")
    source = HERE + "/rvsim.c"
    if not os.path.exists(sim) or os.path.getmtime(sim) < os.path.getmtime(source):
        check(run([os.environ.get("CC", "cc"), "-O3", "-o", sim, source]), "rvsim.c")

    failed = 0
    with ThreadPoolExecutor(JOBS) as pool:
        random_elf = build(args.gcc, "normal", "random", pool)
        elf = {v: build(args.gcc, v, "game", pool) for v in [*REFERENCE, *VARIANTS]} if roms else {}
        print("built", flush=True)

        jobs = []
        for kind, count in (("cpu", args.programs), ("jumps", args.programs), ("mixer", args.mixer), ("gpio", args.gpio)):
            step = max(1, -(-count // JOBS))
            for first in range(args.first, args.first + count, step):
                n = min(step, args.first + count - first)
                jobs.append(pool.submit(run, [sim, random_elf, kind, str(first), str(n)]))
        games = []
        for i, rom in enumerate(roms):
            seed = 2 * (args.seed * 1000 + i) + 1

            def start(program, translate):
                return pool.submit(
                    run, [sim, program, rom, translate, str(args.frames), str(seed), str(args.every)]
                )

            reference = pool.submit(interpret, sim, elf["interpreter"], rom, seed, args)
            games.append((rom, seed, reference, {v: start(elf[v], "1") for v in VARIANTS}))

        for job in jobs:
            r = job.result()
            lines = [l for l in r.stdout.splitlines() if not l.startswith("gba: ")]
            print("\n".join(lines + ([r.stderr.strip()] if r.returncode and r.stderr else [])), flush=True)
            failed += r.returncode != 0
        for rom, seed, reference, translated in games:
            print(os.path.basename(rom), flush=True)
            want = [l for l in reference.result().stdout.splitlines() if l.startswith("frame ")]
            for variant, job in translated.items():
                r = job.result()
                lines = r.stdout.splitlines()
                got = [l for l in lines if l.startswith("frame ")]
                bad = next((i for i, (a, b) in enumerate(zip(want, got)) if a != b), None)
                complete = len(want) == len(got) == args.frames // args.every
                if bad is None and complete and not r.returncode and not reference.result().returncode:
                    jit = next((l[5:] for l in lines if l.startswith("jit: ")), "")
                    print(f"  {variant}: same in {len(got)} checks ({jit})", flush=True)
                    continue
                failed += 1
                print(f"  {variant}: DIFFERENT")
                if bad is None:
                    for result in (reference.result(), r):
                        if result.returncode:
                            print("    " + (result.stderr.strip() or result.stdout.strip()[-500:]))
                else:
                    print(f"    interpreter: {want[bad]}\n    translated:  {got[bad]}")
                    frame = int(want[bad].split()[1])
                    print("\n".join(differing_words(sim, elf["interpreter"], elf[variant], rom, args, seed, frame)))
    print("FAILED" if failed else "all the same")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
