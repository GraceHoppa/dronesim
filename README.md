# dronesim

[Українською](README.uk.md)

A virtual assembly bench for FPV quads. Describe a build, and dronesim calculates the whole power chain with formulas, from the battery cells to prop thrust. It reports currents, voltages, losses and temperatures, shows what is overloaded, and compares its numbers with a real blackbox log.

It is an engineering tool, not a flying game.

**See it live:** download [dronesim.html](dronesim.html) and open it in a browser. Pick a build, push the throttle, and see which part goes over its limit first. It is one file with the C core inside, no server needed. `web/build.sh` rebuilds it (needs clang and lld).

```
cmake -B build && cmake --build build -j      # or just: make
./dronesim klaudewerk.ini --bench             # throttle -> rpm, thrust, currents, g/W, losses
./dronesim klaudewerk.ini                     # scripted flight + load report
./dronesim klaudewerk.ini --replay log.csv    # model against a real flight
python3 plot.py flight.csv                    # flight.png (needs python-matplotlib)
```

`make` puts the program in the repo root, CMake in `build/`. Add `--lang uk` for Ukrainian output.

Example: [report](docs/report.txt) and plots of the default scenario:

![plots](docs/flight.png)

## Builds

| Build | File | Hover throttle, model | Against real |
|---|---|---|---|
| 65 mm 1S whoop (BETAFPV Air65) | `presets/builds/65mm-1s-air65.ini` | 34% | a review says 35% |
| 75 mm 1S whoop (BETAFPV Meteor75 Pro) | `presets/builds/75mm-1s-meteor75pro.ini` | 39% | no figure found |
| 3" 3S (T-Motor F1404 4600KV) | `presets/builds/3in-3s-f1404.ini` | 39% | no such build to compare with |
| 3.5" 3S (T-Motor F1404 3800KV) | `presets/builds/3.5in-3s-f1404.ini` | 35% | no such build to compare with |
| 5" 6S freestyle | `klaudewerk.ini` | 22% | see below |
| 7" 6S long range (iFlight XING2 2809) | `presets/builds/7in-6s-xing2-2809.ini` | 34% | a similar 7.5" quad: about 26% |

Every number in the new files has its source or says `estimate`, and the top of each says where the model is off. Flight times of the whoops come out about twice what pilots get.

`tests/scenarios.sh build/dronesim` runs 20 "what if" scenarios (6S on a 1S whoop, no capacitor, a 450 mAh pack on a 5"...) and prints what should happen against what the model says. 13 agree; the other 7 are listed with the likely reason.

## Checking it against your own quad

`--replay` feeds the motor commands and voltage from your log into the model and compares motor speed, thrust and battery sag. It needs bidirectional DShot.

```
blackbox_decode LOG00001.BBL                  # from betaflight/blackbox-tools
./dronesim klaudewerk.ini --replay LOG00001.01.csv
```

What it shows for klaudewerk, over its 18 longest logs from November 2026:

- **Motor speed:** the typical error is about 11% per log. The model is within a few percent at 30-50% duty, but reads 15% low at 10-20% and 28% low below 10%. The assumed 300 ns dead time explains about half of the typical error.
- **Thrust:** the logs give Ct divided by mass. At the assumed 680 g, Ct would have to be 0.19 instead of 0.13. The quad has to be weighed to tell which is wrong.
- **Battery:** the pack resistance estimate varies widely between logs. Don't rely on it.

The preset has not been tuned to hide any of this.

## What is calculated

| Part | Model |
|---|---|
| Battery | voltage from charge (LiPo curve), R0 + polarisation R1‖C1, heating, mAh used |
| Leads + XT60 | R and L, I²R loss |
| ESC bus | LC circuit of leads and capacitor with ESR: ringing and spikes on throttle cuts |
| Capacitor | RMS ripple current against its limit |
| ESC | Rds(on)(T); conduction, switching, dead-time and gate losses; heating with prop wash; Vds spike = Vbus + L_loop·I/t_fall; duty slew limit |
| Motor | copper R(T), L, back-EMF, iron losses, PWM ripple, heating with self-cooling |
| Prop | Ct/Cp corrected for inflow, ground, ceiling and wall effects, vortex ring state |
| Frame | 6 degrees of freedom, gyroscopic torque, motor reaction, imbalance vibration |
| Flight controller | 8 kHz gyro, RPM filter, low-pass, Betaflight-style PID, Actual and Betaflight rates, airmode |
| Link and buses | CRSF and DShot frame times, 11-bit sticks, gyro SPI and UART load |
| BEC | 5 V and 9 V load, efficiency, battery current |

Energy taken from the bus is accounted for to within 0.01% on three test scenarios.

## What is NOT calculated

- **PWM inside a period:** motor current is averaged; ripple and switching losses come from formulas. The fast spikes a bus capacitor absorbs are missing, so a build without one looks safer than it is.
- **Three-phase commutation:** the BLDC is reduced to an equivalent DC motor.
- **Air near walls and ceilings:** empirical formulas, not CFD. The vortex ring model is simplified.
- **Frame resonance:** the frame is perfectly rigid.
- **Some failures:** MOSFETs (avalanche or overheating, then a short across the bus), the bus capacitor (vents and goes open) motors (weakened magnets, shorted turns), the battery (drained too far, swollen, on fire), its leads and XT60 (cooked, then open) and the BEC with the flight controller (burnt or starved) break. The frame, props and radio link never do, and all battery cells are identical.
- **Your exact parts:** many values in `klaudewerk.ini` are estimates. Replace them with your own.

## Scenario

Events in the ini: `event = time goto x y z` (the autopilot flies to a point) and `event = time stick duration roll pitch yaw throttle`.

## More

- [TODO.md](TODO.md): the plan by priority.
- [docs/research/REPORT.md](docs/research/REPORT.md): the research behind it.
- [CLAUDE.md](CLAUDE.md) and [.claude/agents/](.claude/agents/): context and agents for Claude Code.
