# GBA JIT against interpreter, on the computer

Checks that the GBA core's translator (`arm_jit.c`) and its native sound mixer
(`arm_mixer*.S`) do exactly what the interpreter does. No board needed. The
firmware's own core is compiled for RISC-V and runs in a small simulator,
`rvsim.c`, so the generated code really runs.

## Run it

    python3 SelfTest/gba_jit_sim/run.py                 # random tests
    python3 SelfTest/gba_jit_sim/run.py ~/roms/gba      # and games: files or folders

Build the firmware once before (`pio run`): sources and defines are taken from its
`compile_commands.json`. The interpreter's results are kept in `build/interpreter`
until something in it changes, so later runs are faster. The last line is
`all the same` or `FAILED`, and the exit code is 0 or 1. Run it after every
change to the CPU, the block cache, the JIT or the mixer.

It needs Python 3, a C compiler (`cc`, or set `CC`) and the RISC-V compiler that
PlatformIO installs for the firmware (or `--gcc`). Games are not in the
repository. `--help` lists the options. For other random tests use `--first`,
for other buttons in the games `--seed`.

## What it checks

| test | compared |
| --- | --- |
| `cpu`: random ARM and Thumb programs in ROM, IWRAM and EWRAM, with random wait states | registers, flags and time at every event; IWRAM and the used part of EWRAM at the end |
| `jumps`: pieces of code in ROM pages, the ROM's mirrors, the BIOS, IWRAM and EWRAM that branch to each other, ARM and Thumb mixed, while the RAM code counts as rewritten at every fifth event; then again with other code in some of the RAM, as after loading a state | the same as `cpu` |
| `mixer`: the three mixer loops with random pitch, volume, addresses and event times, alone and called from translated code | registers, flags, time and RAM, native against interpreted |
| `gpio`: a loop through the instructions that the GPIO port's registers happen to be, which it changes each time | registers, flags and time at every event, against single steps of the interpreter |
| games with random buttons, no BIOS file; states are loaded four times and the game is reset once | save state, picture and all sound, every 10 frames |

Games on the board always run translated; the interpreter is only built here, as the
reference. For each game `stepped` is the share of the time that passed outside of
translated code: mostly the last few instructions before an event.

Each game runs three times: in the pure interpreter without block cache and native
mixer, translated (`normal`), and translated with little internal RAM and a small ROM
cache (`stress`), so that hot blocks and ROM pages are thrown out often.

If a random test fails, `--first <its number> --programs 1` repeats it. For a
game the first frames that differ and the words of the save state are printed.
If a program never ends, `RVLIMIT=<n> SelfTest/gba_jit_sim/build/rvsim ...` stops it after n
instructions and shows where it was.

## What it does not check

- **Speed.** Use the console's `bench` command on the board.
- **Caches.** The simulator has none. If the JIT forgot to publish code, it would
  only show on the board.
- **The second core.** The picture is drawn by the same one here.
- **The original BIOS** and its native division (`arm_bios.c`).
- Self-modifying code in the random programs. Games do that, though.

## Files

| file | |
| --- | --- |
| `run.py` | builds everything to `build/`, runs it and compares |
| `rvsim.c` | the simulator: RV32IMAC and a few system calls |
| `random.c`, `game.c` | the test programs, run in it |
| `sys.c`, `include/` | in place of ESP-IDF |
