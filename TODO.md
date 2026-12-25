# dronesim TODO, by priority

Each task says what to do and how to check it is done. Background: `docs/research/`.
Status: `[ ]` not started · `[~]` in progress · `[x]` done

## P0: the main thing

- [x] **P0-1. Core as a step-by-step library** (`core-engineer`)
  Checked: flight logs byte-identical to the old program on three scenarios; all report and bench numbers equal.

- [~] **P0-2. Failure model: what burns, shorts or catches fire** (`core-engineer`)
  Done: health of every part with cause and time (`fault()` in `src/sim.c`), the timeline in the report and the page, and MOSFETs: avalanche and overheating heat the junction, 380 °C shorts the bridge across the bus. `tests/failures.sh` (`ctest`): 6S shorts a 1S quad with 20 V FETs (rating assumed) in about 7 ms, once its 10 V capacitor has vented.
  Capacitor: above 1.35 x rated its oxide conducts and it cooks itself, ripple through the ESR heats it too; it vents and only the board ceramics stay. Motor: magnets over Tmax lose flux for good (Kv up), enamel above its cut-through temperature (`motor_wire_t`, 230-350 °C by wire class; 150 °C only ages it) shorts turns.
  BEC (`bec_vmax`): burns above 1.3 x its absolute maximum, and takes the flight controller, receiver and VTX with it; no motor commands after that. A bus below 2.5 V resets the flight controller too. "6S on a 1S quad" with 30 V FETs is settled: the 7 V regulator is dead at power-up, the quad never takes off.
  Leads and XT60: heat by I²R against ampacity data. Wire over 200 °C: damaged insulation; 217 °C: the solder joints let go, open circuit. Silicone doesn't melt, so the insulation itself never opens the circuit.
  Battery: 0 V at 10% below empty; drained below 2.5 V is lasting damage; over 80 °C it swells; at 150 °C it burns and the power is gone.
  Left:
  - Battery: all cells are one cell, so no weak cell reverses first; sag alone below 2.5 V isn't counted as damage; damage doesn't raise the resistance; the fire itself doesn't heat anything around it; resistance doesn't depend on temperature or charge.
  - BEC: the 36 V of klaudewerk is an estimate, the board's regulator isn't named; VTX and receiver don't fail on their own; the ESC's own gate driver and MCU supply aren't modelled.
  - Leads: no heat flows into the pads or between wire and connector; hot wire only gains resistance in its own heating, not in the circuit; insulation that burns through and shorts the pair.
  - "40 V FETs on 8S" only degrades: spikes reach 52-54 V, but 5 nH of loop inductance holds too little energy to burn a FET. The 35 V capacitor doesn't decide it either: its bus peaks at 38 V, under the 40 V surge rating, and Chemi-Con ran a 35 V part at 1.14 x rated and 105 °C for 5000 h. Left to look at: the fast spikes hidden by averaged PWM (P1-4).
  - MOSFET: solder melting at about 217 °C, a short that burns open, wear from repeated avalanche.
  - Capacitor: a tiny one, or none from the start, has no PWM spikes in the model; they are only estimated after a failure. How soft the oxide is just above 1.35 x rated isn't known (a 25 V capacitor on 8S sits right on that edge).
  - Motor: hot spots in the winding, desync of a motor with shorted turns (the model keeps it turning at about half the thrust), a winding that burns open, a magnet temperature that is measured instead of estimated.

  Components should really break, and that should affect the flight:
  - [x] Battery: cell below 2.5 V under load -> damage; above 80 °C -> swelling/fire.
  - [x] BEC/flight controller/VTX/receiver: input above the allowed voltage -> burnt (a 1S AIO on 6S dies instantly).
  - [x] Leads/XT60: current above what the wire gauge allows -> insulation heating.
  Every component gets `health` (ok / degraded / failed) + cause + time. The report gets a failure timeline.
  Check: "6S on a 1S quad" and "40 V FETs on 8S" fail with a clear cause.

- [~] **P0-3. GUI: assembly bench with a live 3D model** (`gui-builder`)
  Done: `dronesim.html`, a browser page running the C core: builds, part sliders, 3D quad coloured by load, limits explained, plots, bench and free hover.
  Left: component catalogue, failures (needs P0-2), scenario editor, thrust bench table, blackbox overlay, USB radio. Decide whether the desktop version below is still needed.
  - Builder: pick components from the catalogue or enter your own; clickable power circuit; compatibility check before power-up ("6S battery, but the ESC is rated to 4S").
  - Components on the 3D model coloured by heat/load, green -> yellow -> red; on failure, smoke or sparks on that component with a label saying what happened.
  - Wires: battery -> XT60 -> capacitor -> ESC -> motor phases, BEC -> flight controller/VTX/receiver, thickness and colour by current.
  - 3D: spinning props, thrust vectors, trail, walls/ceiling/ground, orbit and follow camera.
  - Plots, coloured report, scenario editor, thrust bench, keyboard and USB radio (EdgeTX as a joystick).
  Stack: Dear ImGui + ImPlot (in `third_party/`) + GLFW + OpenGL 3.3 from the Arch repos.
  Check: `--screenshot` output has no broken characters or overlaps.

- [~] **P0-4. Catalogue of 1S / 3S / 6S builds and 20 compatibility scenarios** (`component-librarian` + `test-swarm`)
  Done: six builds (`klaudewerk.ini` and `presets/builds/`) and the 20 scenarios as a table in `tests/scenarios.sh` (`ctest`). 13 agree, 7 differ and are listed with the reason on every run.
  Left:
  - One file per component (`presets/{motors,batteries,...}`): needs an include key in `src/cfg.c`. Today each build is one complete file.
  - 3": the model gives half the thrust of T-Motor's table at 50% throttle (it matches at 100%). Whoop motor resistance is an estimate. Whoop flight times come out about twice the real ones.
  - Scenario 2, 1S on 6S: about 12 A at full throttle without lifting; the script's limit was 5 A.
  - Scenario 3, 30 V FETs: degraded, not broken down (loop inductance holds too little energy).
  - Scenario 4: the expectation looks wrong, a 1950Kv 5" hovers at about 35% on 4S.
  - Scenario 8: PWM spikes aren't modelled (P1-4).
  - Scenario 10: battery resistance doesn't depend on temperature.
  - Scenario 11, a bug: the report's "raw gyro noise" subtracts the true rate, which already holds the shake, so imbalance never shows in it.
  - Scenario 14: the report's stick-to-motor delay leaves out waiting for the next CRSF packet.
  - 2 real builds per class: 1S (65 and 75 mm whoop), 3S (3" and 3.5"), 6S (5" = klaudewerk, 7" long range). Each component is its own preset with a source and a note on what is estimated.
  - 20 "what if" scenarios with the expected outcome written down first:
    1. 6S battery on a 1S whoop -> AIO/ESC burns within milliseconds.
    2. 1S battery on a 6S quad -> doesn't take off, tiny current.
    3. 6S on a 4S ESC with 30 V FETs -> breakdown on the first throttle cut.
    4. 2207 1950Kv on 4S -> sluggish, hover above 50% throttle.
    5. 2207 2750Kv on 6S -> ESC overload on a punch-out.
    6. 7" props on 5" motors -> motors overheat.
    7. 6S 450 mAh battery on a 5" -> sag below 3.0 V/cell, C overload.
    8. ESC without a capacitor on 6S -> bus spikes above 40 V. (Fails today: PWM is averaged, so removing the capacitor changes almost nothing.)
    9. Long thin battery leads (AWG18, 30 cm) -> losses and spikes.
    10. −10 °C cold -> battery R up, sag.
    11-20: prop imbalance, RPM filter off, DShot300 with an 8 kHz PID (doesn't fit), CRSF at 150 Hz, vortex ring at 8 m/s descent, hover 10 cm from a wall, near a ceiling, flip at low throttle, battery at 3.5 V/cell, doubled I-term.
  Check: `ctest` passes all 20. If not, fix the model, not the test (except documented limitations).

- [ ] **P0-5. Invariant tests (laws of physics in "wild" conditions)** (`test-swarm`)
  Energy, charge (∫I = mAh), hover (Σthrust ≈ mg), monotonic bench, similarity laws (Kv, Ct·n²), roll symmetry, free fall, heat never below ambient, fuzzing with random configs (no NaN/Inf, quaternion normalised), determinism, config round trip, crash detection, overloads in the report, ground effect, stick-to-motor delay.
  Check: `ctest --output-on-failure` green, < 2 min.

- [~] **P0-6. Expected against real: Blackbox import** (`core-engineer` + `gui-builder`)
  Done: `--replay` compares rpm, thrust and battery sag with a Betaflight log and marks anything more than 10% off. Typical error on a synthetic log from the simulator itself: 0.1%.
  Left: overlay plots "model vs flight" in the GUI.

- [ ] **P0-8. Fixes found by maxing out the sliders in `dronesim.html`** (do these first)
  Test build: 8S, 3000 mAh, 20 mΩ/cell, 3500 Kv, 7" props, 1.5 kg, 0.5 m leads, 40 °C.
  1. Thrust to weight assumes a fixed 10% voltage drop (`sim_bench` in `src/sim.c`). It shows 31.1:1 for the test build and 10.8:1 for klaudewerk, where the bench table gives about 9.5:1. Use the real sag.
  2. `settle()` in `src/sim.c` doesn't converge with a high-resistance pack: the bench prints 0 rpm from 50% throttle up. Solve for the bus voltage by bisection; hover throttle uses it too.
  3. Warn when props hit each other: 7" is 178 mm, but the motors are 160 mm apart (largest that clears: about 6.3"). Say that the 7" button uses longer arms.
  4. Scale battery mass with cells and capacity in the page and add the difference to the total mass. It stays at 185 g, so an 8S 3000 heats about 3 times too fast.
  5. Done: an empty battery is empty, `cell_ocv` falls to 0 V within 10% below 0% charge.
  6. Done: at 150 °C the pack burns, power goes, motors stop. The test build burns after about 5 s of full throttle (partly item 4: its pack is too light).
  7. Brownout: the flight controller keeps flying at 0.78 V per cell. Below its minimum input it should reset and the motors stop. Started: it resets below 2.5 V on the bus, whatever the board; left: the real minimum input of each BEC.
  Check: klaudewerk's thrust to weight matches its bench table; the test build gives a monotonic bench; full throttle on it ends in a dead battery, not 413 °C.

- [ ] **P0-7. Low-throttle rpm error found by the replay** (`core-engineer`)
  On klaudewerk the model reads rpm 15% low at 10-20% duty and 28% low below 10%. Dead time 300 -> 0 ns removes about half of the typical error. To check: real dead time, soft switching when the ripple current reverses, Kv and i0 on the bench, windmilling in forward flight. Needs the quad's weight and a thrust stand (P1-7).
  Check: median error below 5% in every duty bin on logs not used for the fit.

## P1: adds a lot of realism

- [ ] **P1-1. Betaflight CLI import/export (`diff all`)** (`betaflight-integrator`). PID, rates, filters, idle, DShot, bidir, RPM filter, poles. Export: ready `set` commands.
- [ ] **P1-2. Bridge to Betaflight SITL** (`betaflight-integrator`). UDP 9002/9003/9004. Not lockstep -> pace by the wall clock; then our own lockstep patch + vbat/current/eRPM fields in `fdm_packet` (upstream it).
- [ ] **P1-3. AM32 SITL / ESCSim: real ESC firmware** (`betaflight-integrator`). `make AM32_SITL_CAN`, DShot over UDP 57733, eRPM back. Four instances; compare with our averaged model.
- [ ] **P1-4. MOSFET loss tables from ngspice** (`core-engineer`). Offline half-bridge with a vendor model and loop parasitics -> tables E_on/E_off(I, V, Tj) and peak Vds. Cauer chain + shared thermal node of the 4-in-1 board.
- [ ] **P1-5. Aerodynamics from published formulas** (`core-engineer`). Ground: Yang 2025 F=g₂/(h²+g₁) + levelling moment; ceiling: Hsiao & Chirarattananon 2019; wall: Wall Inspector 2025; VRS: Johnson κ=1.15, range −2v_h<v_z<0 (Veismann 2021). Sources: `docs/research/notes/physics_aero.md`.
- [ ] **P1-6. 2RC battery + HPPC fit; procedure for measuring IR with DC** (`core-engineer` + `component-librarian`).
- [ ] **P1-7. Home-made thrust stand: method and CSV import** (`component-librarian`). Load cell + shunt + optical tachometer -> Kv, R, i0, Ct, Cp, thermal constants.
- [ ] **P1-8. ArduPilot JSON lockstep** (`betaflight-integrator`). `battery{voltage,current}` from our model.
- [ ] **P1-9. One labelled picture of "what broke where"** (`gui-builder`).
- [ ] **P1-10. Fit parameters from logs** (Eschmann 2024, least squares) (`core-engineer`).

## P2: cool, but not now

- [ ] **P2-1. KiCad**: ESC half-bridge -> SPICE netlist -> libngspice; board parasitics via KiCad-Parasitics / FastHenry2 / openEMS (gerber2ems).
- [ ] **P2-2. FMI/FMU**: export dronesim as an FMU (fmu4cpp), import motors from OpenModelica (fmi4c), PMSM with 7 thermal ports from the MSL.
- [ ] **P2-3. Own ESP32-C3 flight controller in an emulator**: Wokwi (IMU as a custom SPI chip), Velxio or Espressif QEMU.
- [ ] **P2-4. Betaflight in Renode on an STM32F405** (following ArduPilot `Tools/renode`): gyro over SPI, DShot by timers.
- [ ] **P2-5. Gazebo / MuJoCo as the "world"**: geometry, contacts, sensors, rendering; our C code does motors and electrics.
- [ ] **P2-6. PyBaMM** as a reference battery model (offline, compare with 2RC).
- [ ] **P2-7. NeuroBEM-like aerodynamic correction from data.**
- [ ] **P2-8. Gerber/3D model of your own frame and boards in the 3D view.**
- [ ] **P2-9. Presets from test stand databases (Tyto/RCbenchmark, miniquadtestbench).**
