# dronesim: context for Claude Code

A virtual assembly bench for FPV quads. The electronics are calculated with formulas along the whole chain: battery -> leads/XT60 -> LC bus with a capacitor -> ESC -> BLDC motor -> prop -> 6DOF frame, plus a Betaflight-style flight controller, DShot, CRSF and BECs. The goal: assemble a quad from components, see what is loaded, overloaded or will burn, and check the numbers against real flights. It is an engineering tool, not a game.

The owner is an FPV pilot, 5" 6S quad (klaudewerk: SpeedyBee F405 V5 + 55 A 4-in-1), writing their own flight controller on an ESP32-C3, Arch Linux + Hyprland.

## Rules
- Everything is written in English. User-facing text (program output, GUI, README) also gets a Ukrainian translation: `TR("en", "uk")` in the code, `README.uk.md`. No Russian.
- Everything builds and runs on Linux (Arch). Dependencies come from the Arch repos/AUR or are vendored in `third_party/`.
- Don't use Russian sources or services.
- Honest physics: a number that is neither from a datasheet nor measured is marked `estimate`. Don't bend tests to fit bugs; fix the model.
- Done means built, run and checked (tests, screenshots), not "the code is written".
- The repo is public: no raw flight logs.

## Build
```
cmake -B build && cmake --build build -j
./build/dronesim klaudewerk.ini                    # flight + load report
./build/dronesim klaudewerk.ini --bench            # thrust bench
./build/dronesim klaudewerk.ini --replay log.csv   # model against a blackbox_decode CSV
python3 plot.py flight.csv                         # plots from the log
web/build.sh                                       # rebuild dronesim.html (clang + lld)
ctest --test-dir build                             # failure model checks and the what-if scenarios
tests/scenarios.sh build/dronesim                  # the 20 scenarios, printed as a list
```
Plain `make` works too.

## Layout
- `src/sim.h`: **the core API contract**. If you change it, update everyone who uses it.
- `src/sim.c`: physics, electrics, flight controller, report, bench. `src/cfg.c`: ini and field table. `src/replay.c`: comparison with real logs. `src/cli.c`: command line.
- `web/`: the live browser page. `page.html` (UI, English + Ukrainian), `web.c` (interface to the core), `shim.h` (libc pieces), `build.sh`. The result is `dronesim.html`: rebuild and commit it after changing the core, `klaudewerk.ini` or `web/`.
- `third_party/`: Dear ImGui, ImPlot, stb_image_write, fonts.
- `docs/research/`: research behind the TODO.
- `tests/failures.sh`: builds that must break, or must not, and why. `tests/scenarios.sh`: 20 what-if scenarios, expected against simulated.
- `presets/builds/`: complete builds from 65 mm to 7 inch (the 5 inch one is `klaudewerk.ini`).
- Planned, not started: `gui/`, `presets/{motors,batteries,props,esc,frames}/`, `src/bfcli.*`, `src/bf_sitl.*`.

Physics conventions: body x forward, y left, z up; world z up. Betaflight Quad X motors, props in: M1 rear right CW, M2 front right CCW, M3 rear left CCW, M4 front left CW. Physics step 5 µs; gyro 8 kHz; PID 4 kHz.

## Agents
Definitions are in `.claude/agents/`. Run them only when the owner asks. File ownership:

| agent | files |
|---|---|
| core-engineer | `src/sim.*`, `src/cfg.c`, `src/replay.c`, `src/cli.c`, `CMakeLists.txt`, `Makefile` |
| gui-builder | `web/`, `dronesim.html`, `gui/`, `third_party/` |
| betaflight-integrator | `src/bfcli.*`, `src/bf_sitl.*`, `tools/`, `docs/BETAFLIGHT.md` |
| test-swarm | `tests/` |
| component-librarian | `presets/`, `docs/COMPONENTS.md` |
| research-scout | `docs/research/`, `TODO.md` (only adds tasks) |

An agent that needs a change in someone else's file asks for it in its report instead of editing it.
