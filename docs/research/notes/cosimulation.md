# Co-simulation: coupling drone electronics/power-train models with flight physics and firmware

Context: the user has a monolithic C simulator (battery, wires, LC bus, ESC MOSFET losses/heating, BLDC, 6DOF, Betaflight-like FC) at a 5 µs step on Arch Linux. He wants to connect richer electronics tools (SPICE/Modelica), physics engines (Gazebo), and real firmware.

## 1. FMI standard (2.0 / 3.0), tools, and wrapping a C simulator as an FMU

### Takeaway
FMI is the standard way to package the user's C simulator (or parts of it) as a black box that other tools can step. FMI 3.0 adds early return, intermediate update, event mode in co-simulation, clocks and Scheduled Execution. Several of these target exactly the problems of coupling a fast plant with a discrete controller: input extrapolation error, discontinuities at communication points, and controllers sampled at different rates. A permissive open-source toolchain on Linux exists: fmu4cpp (export), fmi4c/FMPy (import), and fmi_adapter (ROS 2). gazebo-fmi is old and Classic-only.

### Cited Findings
**FMI 3.0 features**
- New in FMI 3.0: clocks "for synchronization of variable changes across FMUs"; "Co-Simulation with events" with early return and event mode; intermediate variable access; a new "Scheduled Execution" FMU kind that "allows coupling several FMUs with one, external scheduler"; array variables; a binary data type (e.g. for complex sensor data); terminals/icons for buses and physical connectors — [FMI FAQ](https://fmi-standard.org/faq/); spec: [FMI 3.0 docs](https://fmi-standard.org/docs/3.0)
- **Early return:** the FMU can return from fmi3DoStep before t+h to announce an internal event and request Event Mode. The importer can also request an early return during Intermediate Update Mode, e.g. for an event triggered by another FMU. It is enabled by the `earlyReturnAllowed` argument of fmi3InstantiateCoSimulation — [Junghanns et al., "FMI 3.0 – New Features Enabling New Applications", Modelica Conf. 2021](https://2021.international.conference.modelica.org/proceedings/papers/Modelica2021session1A_paper1.pdf)
- **Intermediate Update Mode:** the FMU calls back into the importer, which can set continuous inputs and read outputs *between* communication points while the FMU keeps its solver state. It replaces fmi2SetRealInputDerivatives and is declared by `providesIntermediateUpdate` plus the `intermediateUpdate` callback. It can also signal pending events or request early return — [same paper](https://2021.international.conference.modelica.org/proceedings/papers/Modelica2021session1A_paper1.pdf)
- **Event Mode in CS:** the importer can solve algebraic loops across FMUs and step through super-dense time instants (`hasEventMode`, `eventModeUsed`) — [same](https://2021.international.conference.modelica.org/proceedings/papers/Modelica2021session1A_paper1.pdf)
- **Clocks:**
  - Time-based clocks: the FMU may define a period, but "the importer has the final say" on when to activate them, which matters for fixed-step solvers.
  - Triggered clocks: raised by unexpected things such as state events.
  - Synchronized clocks remove epsilon comparisons for global events and allow solving algebraic loops at those events.
  — [same](https://2021.international.conference.modelica.org/proceedings/papers/Modelica2021session1A_paper1.pdf)
- **Scheduled Execution:** RTOS-like; the importer is the scheduler and activates model partitions. It supports preemptive multitasking with multiple rates on one core, and activation computes results at the current tick t_i, not t_i+h — [same](https://2021.international.conference.modelica.org/proceedings/papers/Modelica2021session1A_paper1.pdf)
- **Problems FMI 3.0 addresses:**
  - Co-simulation error order is dominated by input approximation (extrapolation) error.
  - Abrupt input changes at communication points force tiny solver steps.
  - Intermediate updates decouple controller/supervisor sampling rates from the co-sim step and enable energy-preserving coupling (NEPCE) and TLM connections. The paper's example uses controller + supervisor + two plant FMUs.
  — [same](https://2021.international.conference.modelica.org/proceedings/papers/Modelica2021session1A_paper1.pdf)

**Import / orchestration tools**
- **FMPy:** free Python library that simulates FMI 1.0/2.0/3.0, both Co-Simulation and Model Exchange, on Linux/Win/macOS. It has a CLI, GUI and web app, and can compile C-code FMUs and generate CMake projects for debugging — [FMPy README](https://github.com/CATIA-Systems/FMPy)
- **fmi4c:** lightweight C library for importing FMI 1.0/2.0/3.0 FMUs, including FMI 3.0 Scheduled Execution. Its dependencies are ezxml plus optional zlib/minizip — [fmi4c README](https://github.com/Ecos-platform/fmi4c)
- **OMSimulator (OpenModelica):** integrated FMI- and TLM-based co-simulation with SSP support — [OMSimulator paper (typeset mirror)](https://typeset.io/pdf/omsimulator-integrated-fmi-and-tlm-based-co-simulation-with-8w9nshbw5y.pdf)
- Curated list of FMI tools (importers, exporters, masters such as DACCOSIM, Maestro and libcosim) — [awesome-fmi](https://github.com/traversaro/awesome-fmi); also [fmi-tools/awesome-fmi](https://github.com/fmi-tools/awesome-fmi)

**Export tools (wrapping C/C++ code as an FMU)**
- **fmu4cpp:** a GitHub template / CMake FetchContent dependency. You inherit `fmu4cpp::fmu_base` and call the `generate_fmu` CMake function; it generates `modelDescription.xml` and packages FMI 2.0 and FMI 3.0 co-simulation FMUs. CI cross-compiles and validates against `fmusim` from the Reference-FMUs — [fmu4cpp README](https://github.com/fmi-tools/fmu4cpp)
- **PythonFMU:** packages Python 3 code or CSV as **FMI 2.0** co-simulation FMUs (`pip install pythonfmu`, subclass `Fmi2Slave`, `pythonfmu build`). There is a separate FMI 3 fork — [PythonFMU](https://github.com/NTNU-IHB/PythonFMU); [PythonFMU3](https://github.com/StephenSmith25/PythonFMU3)
- **Other exporters:** projectchrono/fmu_tools (C++ FMU export used with Project Chrono), cpp-fmus (OSP), FMI++, and MATLAB's FMU export of C/C++ code — [fmu_tools](https://www.github.com/projectchrono/fmu_tools); [cpp-fmus](https://github.com/open-simulation-platform/cpp-fmus); [FMI++](https://fmipp.readthedocs.io/); [MathWorks standalone FMU](https://de.mathworks.com/help/fmuexport/create-standalone-fmu-code.html)

**Gazebo / ROS 2 integration**
- **gazebo-fmi (robotology):** FMU import plugins for Gazebo; at the time of the README only an actuator-dynamics plugin. It depends on "Gazebo version >= 7", i.e. Classic, and FMILibrary ≥2.0.3. The README says it is "undergoing heavy development" and "some functionalities may be broken". Docs also describe a Modelica actuator and a single-body fluid-dynamics plugin — [gazebo-fmi](https://github.com/fmi-tools/gazebo-fmi); [modelica-actuator doc](https://github.com/robotology/gazebo-fmi/blob/master/plugins/actuator/doc/modelica-actuator.md)
- **fmi_adapter (Bosch Research):** wraps co-simulation FMUs as ROS 2 nodes. Build-farm badges show Humble, Jazzy and Rolling — [fmi_adapter README](https://github.com/boschresearch/fmi_adapter/blob/rolling/fmi_adapter/README.md); [ROS index](https://index.ros.org/p/fmi_adapter)
- **Modelica UAV + FMI:** RPI's Modelica drone model was built so that leaving inputs unconnected lets it compile into an FMU for export. Code: ALSETLab/Modelica-Drone-3D-FMI — [Podlaski, Vanfretti et al., VFS Forum 76, 2020](https://sites.ecse.rpi.edu/~vanfrl/documents/publications/conference/2020/CP174_Drone_Modelica_and_FMI.pdf); [GitHub](https://github.com/ALSETLab/Modelica-Drone-3D-FMI)

**SPICE as a co-simulation unit (ngspice shared library)**
- ngspice builds as `.so`. The caller can load netlists, run transient analysis in a background thread, read data at each time point, alter device parameters and resume. Bindings exist for C++ (KiCad), Python (PySpice), Rust and others — [ngspice shared library page](https://ngspice.sourceforge.io/shared.html)
- `sharedspice.h` exposes `ngSpice_Init_Sync(GetVSRCData*, GetISRCData*, GetSyncData*, ...)`:
  - `GetVSRCData`/`GetISRCData` let the caller supply values for **EXTERNAL** voltage/current sources at "actual time".
  - `GetSyncData(actual time, *delta, olddelta, redostep, ...)` lets the caller **set ngspice's next time step**, so a master can force SPICE to land on its communication points.
  — [sharedspice.h (GitHub mirror)](https://raw.githubusercontent.com/imr/ngspice/master/src/include/ngspice/sharedspice.h)
- Recent research wraps other simulators (SystemC) as FMUs for cross-tool virtual prototyping — [FMI Meets SystemC, arXiv 2507.18339](https://arxiv.org/pdf/2507.18339)

### Inferences
- The cleanest path for the user: wrap his C sim (or each subsystem — power train, 6DOF, FC) with **fmu4cpp** as FMI 3.0 co-simulation FMUs, then orchestrate with **fmi4c** in his own C master, or with FMPy/OMSimulator for experiments. Validate the FMUs with `fmusim`.
- For the ESC↔FC boundary, FMI 3.0 **clocks / Scheduled Execution** map naturally onto "FC task runs every 125/250 µs, plant runs continuously". **Intermediate update** lets the plant FMU see a new motor command mid-step without rollback.
- ngspice's GetSyncData + EXTERNAL sources is the hook for coupling a SPICE ESC/bus netlist with his C motor/battery model at a shared time grid. One example: SPICE solves the MOSFET bridge plus LC bus while the C model supplies back-EMF as external voltage sources.
- gazebo-fmi should not be counted on for modern Gazebo (Harmonic/Ionic/Jetty). A custom gz-sim system plugin calling fmi4c is more realistic. This is not verified as an existing project.

### Gaps
- Could not query GitHub API for exact latest releases/stars (session blocked). Latest versions of FMPy, OMSimulator, Maestro, DACCOSIM, FMI 3.0.x patch level and SSP 2.0 status as of Dec 2026 are not verified.
- No verified modern (gz-sim Harmonic+) FMU import plugin found.
- No verified ready-made "ngspice-as-FMU" wrapper found.

## 2. Multi-rate co-simulation and stiffness (µs electrical vs ms mechanical vs firmware loop)

### Takeaway
Theory and practice converge on the same design. Keep tightly coupled stiff physics inside one solver or one FMU: here the electrical bus, ESC and motor windings, ideally with the rotor speed too. Couple slow or discrete parts (rigid body, FC) at a coarser communication step with explicit extrapolation and fixed ordering. Use averaged ESC models for long missions and switched models only for transient or thermal studies. Determinism requires lockstep (no wall-clock), fixed step and a fixed orchestration order.

### Cited Findings
- Survey basics: Jacobi orchestration exchanges at t and advances in parallel. Gauss-Seidel forces an order, so some units get inputs already at t+H, which is more accurate but less parallel. Inputs between communication points come from extrapolation (constant → polynomial). Algebraic loops involving state need fixed-point iteration with rollback, so FMUs must support state save/restore. Stability is analyzed via the spectral radius of the error dynamics vs communication step H — [Gomes et al., "Co-simulation: State of the art", arXiv 1702.00686](https://arxiv.org/abs/1702.00686)
- FMI 3.0 paper: co-simulation error order is dominated by input extrapolation error, and higher-order extrapolation can destabilize. Intermediate updates mitigate both — [Junghanns et al. 2021](https://2021.international.conference.modelica.org/proceedings/papers/Modelica2021session1A_paper1.pdf)
- Recent work on error estimation and step-size control with minimal subsystem interfaces, and on matrix-pencil analysis of multirate schemes (stability of multirate coupling) — [arXiv 2406.17353](https://arxiv.org/html/2406.17353v2); [arXiv 2503.18605](https://arxiv.org/html/2503.18605v2)
- Electric-aircraft co-simulation (UKY SPARK) explicitly uses **two fidelity levels** for inverter + motor:
  - an *average* model for mission-length studies;
  - a *detailed switching* model for transients (speed transitions).
  It notes power electronics time constants in the sub-ms range vs mission dynamics over minutes. Motor shaft speed/load torque couple to the propeller (CT, CQ), and thrust feeds 2-DOF equations of motion.
  — [Lawhorn, Rallabandi, Ionel, IEEE ITEC 2019](https://sparklab.engr.uky.edu/sites/spark/files/ITEC%202019%20UK%20SPARK%20Aircraft%20Modeling%20Lawhorn%20CP_0-compressed.pdf)
- RPI's Modelica UAV used the Modelica **Synchronous** library for discrete PID controllers sampled at different rates. They chose it for faster compilation and integration with multi-rate discrete controllers — [Podlaski et al. 2020](https://sites.ecse.rpi.edu/~vanfrl/documents/publications/conference/2020/CP174_Drone_Modelica_and_FMI.pdf)
- Renode/ArduPilot physics sidecar exchanges actuator and sensor state over a **localhost lockstep protocol** — [ArduPilot Renode docs](https://ardupilot.org/dev/docs/renode-emulation.html)

### Inferences
- With his 5 µs monolithic step, the user already avoids most co-simulation coupling error. Splitting at the wrong boundary will add error. A good split:
  - Inside one unit: battery + bus LC + ESC + motor electrical + rotor inertia (all stiff, µs constants).
  - 6DOF: may share the same fast step, or be subcycled at e.g. 50–100 µs.
  - FC: a discrete clocked unit at 125/250 µs (8k/4k PID loop) with zero-order-hold outputs. That matches real hardware, which holds DShot commands until the next frame.
- Switched PWM ESC models need a step ≪ PWM period (24–96 kHz → 10–40 µs periods), so 5 µs is marginal for switch-level ripple. For thermal/efficiency, an averaged ESC with loss formulas (conduction + switching) is standard and allows much larger steps. A per-PWM-cycle switched model via SPICE would need sub-µs steps.
- Determinism checklist:
  - simulated time only (never `clock_gettime`);
  - fixed step and fixed Gauss-Seidel order;
  - seeded RNG for noise;
  - no threads racing on UDP;
  - recorded inputs (RC) replayed by timestamp.

### Gaps
- No quantitative published comparison found of averaged vs switched ESC models for *small FPV* multirotor flight simulation (error vs speed).
- No found paper specifically quantifying co-simulation communication-step error for multirotor ESC/motor ↔ rigid-body coupling.

## 3. Lockstep SITL protocols (ArduPilot JSON, PX4, Betaflight SITL, MAVLink HIL, ROS 2/gz)

### Takeaway
ArduPilot's JSON backend and PX4's simulator MAVLink API are true lockstep interfaces that any custom physics engine can implement. **Betaflight SITL is not lockstep**: it scales the wall clock by an estimated sim-rate factor, so it is not deterministic. For "real firmware" with an MCU emulated, ArduPilot + Renode now has an STM32 emulation path with a lockstep physics sidecar.

### Cited Findings
**ArduPilot JSON**
- Transport: UDP. The physics backend listens on **port 9002** and replies to the sender's address.
- SITL output (binary): `uint16 magic=18458, uint16 frame_rate, uint32 frame_count, uint16 pwm[16]`. With `SERVO_32_ENABLE=1`: magic 29569 and pwm[32].
- `frame_rate` = the time step the physics should take, set by `SIM_RATE_HZ`. Keep it above the loop rate (default 400 Hz copter).
- `frame_count` detects lost or duplicate frames and resets on restart.
- Input: newline-terminated JSON with mandatory fields `timestamp` (absolute physics time, s), `imu{gyro, accel_body}` (body frame), `position` NED, `velocity` NED, and either `attitude` (Euler) or `quaternion`.
- Optional input fields: `rng_1..6`, `windvane`, `velocity_wind`, `airspeed`, `rc{rc_1..}`, and **`battery{voltage,current}`**.
— [ArduPilot JSON readme](https://raw.githubusercontent.com/ArduPilot/ardupilot/master/libraries/SITL/examples/JSON/readme.md); [ArduPilot dev docs](https://ardupilot.org/dev/docs/sitl-with-JSON.html)
- `no_lockstep:true` exists for real-time backends: SITL waits up to 100 ms per packet, otherwise advances one SIM_RATE_HZ period. Gotcha: no space after the colon in `"no_lockstep":true` — [ArduPilot dev docs](https://ardupilot.org/dev/docs/sitl-with-JSON.html)
- Example backends (Python, MATLAB/Simulink, C++) are in `libraries/SITL/examples/JSON` — [docs](https://ardupilot.org/dev/docs/sitl-with-JSON.html)
- **ardupilot_gazebo:** supports Gazebo Garden, Harmonic (LTS, recommended), Ionic and Jetty (LTS). It uses JSON and claims "true simulation lockstepping" (GDB can pause Gazebo time). The example world uses a 0.001 s max step and real-time factor −1 (as fast as possible) — [ardupilot_gazebo](https://github.com/ArduPilot/ardupilot_gazebo)

**PX4**
- PX4 SITL and the simulator run in **lockstep**; `PX4_SIM_SPEED_FACTOR` changes speed.
- The Simulator MAVLink API (all simulators except Gazebo) uses:
  - **HIL_SENSOR** (IMU in SI units, NED body);
  - **HIL_GPS**;
  - **HIL_ACTUATOR_CONTROLS** (PX4 → sim);
  - plus HIL_OPTICAL_FLOW, HIL_STATE_QUATERNION (ground truth) and HIL_RC_INPUTS_RAW.
- The simulator listens on **TCP 4560** and PX4 connects.
- New Gazebo (gz) uses the Gazebo API directly, not MAVLink, and supersedes Gazebo Classic.
— [PX4 simulation docs](https://docs.px4.io/main/en/simulation/)
- PX4 also has SIH (simulation-in-hardware) running physics on the FC itself — [PX4 SIH docs](https://docs.px4.io/v1.17/uk/sim_sih/)

**Betaflight SITL** (from source, master branch)
- UDP ports:
  - 9001: PWM raw out;
  - **9002: PWM out** (`servo_packet{float motor_speed[4]}`, 0..1 normal / −1..1 3D);
  - **9003: state in** (`fdm_packet`);
  - **9004: RC in** (`rc_packet{double timestamp; uint16 channels[16]}`).
  `--instance n` offsets ports by 10·n. MSP is on TCP 5761.
  — [target.h](https://github.com/betaflight/betaflight/blob/master/src/platform/SIMULATOR/target/SITL/target.h); [sitl.c](https://github.com/betaflight/betaflight/blob/master/src/platform/SIMULATOR/sitl.c); [sitl_harness.py](https://github.com/betaflight/betaflight/blob/master/src/test/sitl/sitl_harness.py)
- `fdm_packet` = `double timestamp; imu_angular_velocity_rpy[3]; imu_linear_acceleration_xyz[3]; imu_orientation_quat[4] (w,x,y,z); velocity_xyz[3]; position_xyz[3]; pressure`. There are **no battery/current/RPM fields**. A virtual-GPS mode puts lon/lat/alt in position — [target.h](https://github.com/betaflight/betaflight/blob/master/src/platform/SIMULATOR/target/SITL/target.h)
- Timing: `micros64()` accumulates `(real_now − last) * simRate`. `simRate` is estimated by `sitlRateEstimatorUpdate(deltaSim, deltaReal)` with filter weight 0.01, and resets to 1.0 after a 500 ms gap. `delayMicroseconds` sleeps `us/simRate`. So firmware time follows **wall clock scaled by an estimated ratio, not the packet timestamps**, which means no strict lockstep. Optional `ENABLE_SIMULATOR_IMU_SYNC/GYRO_SYNC/GYROPID_SYNC` defines are commented out — [sitl.c](https://github.com/betaflight/betaflight/blob/master/src/platform/SIMULATOR/sitl.c); [sitl_rate.h](https://github.com/betaflight/betaflight/blob/master/src/platform/SIMULATOR/sitl_rate.h); [target.h](https://github.com/betaflight/betaflight/blob/master/src/platform/SIMULATOR/target/SITL/target.h)
- Betaflight master now includes an end-to-end SITL harness (`src/test/sitl/sitl_harness.py`) that drives RC and FDM over UDP and reads state over MSP. Its scenarios cover flight plan/AUTOPILOT, rx-loss and geofence — [sitl_harness.py](https://github.com/betaflight/betaflight/blob/master/src/test/sitl/sitl_harness.py)

**Real firmware on an emulated MCU**
- **ArduPilot Renode:**
  - Emulates STM32 F1/F3/F4/F7/G4/H7/L4 with board descriptions generated from `hwdef.dat`; examples include KakuteF4, CubeOrange and Pixhawk6X.
  - Includes IMU, baro, compass, GPS, battery and IOMCU peripheral models.
  - Physics runs in a sidecar reusing `libraries/SITL` over a localhost **lockstep** protocol.
  - Limitations: peripheral models are "functional, not high-fidelity electrical"; paced to wall clock by default, with `--unthrottled` for batch runs; no explicit determinism claim.
  — [ArduPilot Renode docs](https://ardupilot.org/dev/docs/renode-emulation.html)
- Antmicro describes fully deterministic Linux + Zephyr/micro-ROS testing in Renode — [Antmicro blog](https://antmicro.com/blog/2022/07/fully-deterministic-linux-zephyr-micro-ros-testing-in-renode)
- aerial-autonomy-stack (2026): "faster-than-real-time, autopilot-agnostic" stack — [arXiv 2602.07264](https://arxiv.org/html/2602.07264v2)

### Inferences
- For his C sim, the cheapest real-firmware hookup is **ArduPilot JSON**: proper lockstep, plus battery voltage/current fields so his electrical model feeds ArduPilot's battery monitor. The 400 Hz default loop is far slower than Betaflight's 8 kHz, though.
- For **Betaflight**, the user would need to patch SITL into true lockstep, for example:
  - drive `micros64()` from `fdm_packet.timestamp` instead of scaled wall clock;
  - block the scheduler until the next packet;
  - extend `fdm_packet` with vbat/current/eRPM so his ESC/battery model feeds Betaflight's voltage sag compensation, RPM filter and current meter.
  This is an inference from the source, not an existing feature.
- Betaflight SITL outputs normalized `motor_speed[0..1]`, not DShot frames. To exercise the DShot/bidirectional-telemetry path, the user would need either the real FC (HIL) or an MCU emulator. Renode support exists for ArduPilot; nothing verified for Betaflight.

### Gaps
- No verified Renode (or QEMU) setup for **Betaflight** firmware found.
- ROS 2 + gz bridge details (ros_gz_bridge, PX4 uXRCE-DDS) were not researched in depth beyond PX4's statement that gz uses the Gazebo API directly. ardupilot_gazebo README does not document ROS 2.

## 4. Prior work: multirotor/electric-aircraft power-train + flight co-simulation

### Takeaway
Plenty of work models powertrain efficiency or motor dynamics, and some couples them to flight. Validated, open, full electro-thermal (battery + ESC switching + BLDC + thermal) co-simulation with 6DOF *and real firmware* for small FPV quads was not found. The user's integrated sim is more complete than most published open work. The closest pieces:
- RPI's Modelica DroneLibrary/FMI (electrical + multibody + multi-rate control);
- Texas A&M's flight-validated SUAS powertrain efficiency models;
- UKY's averaged/switched electric-aircraft co-sim;
- NASA's VMS eVTOL degraded-powertrain piloted sims.

### Cited Findings
- **RPI Modelica UAV + FMI (2020)** — [Podlaski, Vanfretti, Nademi, Chang, VFS Forum 76](https://sites.ecse.rpi.edu/~vanfrl/documents/publications/conference/2020/CP174_Drone_Modelica_and_FMI.pdf); code [ALSETLab/Modelica-Drone-3D-FMI](https://github.com/ALSETLab/Modelica-Drone-3D-FMI)
  - Battery: 3S 18650 Li-ion with extended Shepherd equations, R_int 0.1 Ω (Modelon).
  - Motor: ideal motor and MSL PM DC machine; thermal available but unused.
  - No ESC: a speed controller scales voltage, plus a buck 12→5 V for electronics.
  - Propeller: thrust/torque ∝ ω².
  - Body: multibody chassis.
  - Controller: discrete PIDs via the Synchronous library.
  - Tooling: Dymola, a 13-min battery discharge test, DLR visualization.
- **DroneLibrary (2023):** multi-domain (electrical, mechanical, control) Modelica library for UAV/eVTOL, with battery-power analysis and VR examples — [Podlaski, Vanfretti, Winkler, Modelica Conf. 2023, DOI 10.3384/ecp204551](https://ecp.ep.liu.se/index.php/modelica/article/view/965); [PDF](https://sites.ecse.rpi.edu/~vanfrl/documents/publications/conference/2023/CP238_Drone_Library_IMC_2023.pdf)
- **Flight-Validated Electric Powertrain Efficiency Models for Small UASs** — [Saemi & Benedict, Aerospace 11(1):16, Dec 2023](https://mdpi.com/2226-4310/11/1/16)
  - Models: BLDC resistive/iron/harmonic losses; ESC resistive/switching/harmonic/standby losses; battery series-R. Datasheet-parameterized, open (no Simulink).
  - Validation: wind-tunnel stand (torque sensor, laser tach, 3-element power analyzer) plus a 3.7 kg quad flown with in-flight torque/speed measurement.
  - Accuracy: motor efficiency within ~10% (worst −7 pp); controller worst −10 pp (85% vs 95%); battery voltage within 5%, including over a ~6-minute flight.
- **Electric Aircraft System Co-simulation (UKY SPARK, ITEC 2019):** X-57-like fixed wing (not a multirotor); averaged and switched SiC inverter + dq-controlled PMSM, propeller CT/CQ, 2-DOF flight, energy-accounting battery; no experimental validation — [Lawhorn, Rallabandi, Ionel](https://sparklab.engr.uky.edu/sites/spark/files/ITEC%202019%20UK%20SPARK%20Aircraft%20Modeling%20Lawhorn%20CP_0-compressed.pdf)
- **Digital Twin of a BLDC Motor–Propeller System:** model with back-EMF, winding L/R response time and propeller drag, validated on bench (KDE2315XF-885 + 9.5", AIR 2216/880 Kv + 10"). Reports steady-state and transient behavior "differ substantially" from linearized literature models. No battery/ESC/flight dynamics — [Gauthier et al., arXiv 2312.09981](https://arxiv.org/abs/2312.09981)
- **NASA VMS (2025):** piloted handling-qualities testing of eVTOL with degraded powertrain (low battery charge, high motor temperature), 4 test pilots — [Barnes, Suh, Hanson, VFS Forum 81](https://ntrs.nasa.gov/citations/20250003119). Related: "Real-Time eVTOL Powertrain Modeling for the NASA Vertical Flight Simulator" (SAE) — [SAE Mobilus](https://saemobilus.sae.org/papers/real-time-evtol-powertrain-modeling-nasa-vertical-flight-simulator-f-0081-2025-0169)
- **Variable-pitch propeller Wiener model (2026):** first-order linear motor/pitch dynamics plus a static nonlinear thrust map, identified from experiments, aimed at real-time digital twins — [Grasev & Mendez, arXiv 2604.02503](https://arxiv.org/abs/2604.02503)
- **Other pointers found, details not verified:**
  - Wolfram System Modeler Aircraft library has MultiRotor/Quadrotor models — [Wolfram](https://reference.wolfram.com/system-modeler/libraries/Aircraft/Aircraft.Physical.RotaryWing.MultiRotor.Quadrotor.html)
  - Technia UAV Dynamics Library — [blog](https://blog.technia.com/en/mbse/uav-dynamics-library/)
  - HorizonUAM multirotor air-taxi battery-electric powertrain design — [arXiv 2309.10631](https://arxiv.org/pdf/2309.10631)
  - Garcia-Sandoval 2026 "Progress Towards Digital [twin]" (USC) — [PDF](https://cse.sc.edu/~adowney2/publications/peer_reviewed_conference/GarciaSandoval2026ProgressTowardsDigital.pdf)

### Inferences
- The Saemi & Benedict loss formulas (ESC switching/standby, motor harmonic/iron) are a ready-made, flight-validated reference to cross-check his MOSFET-loss model. Their accuracy numbers (≈5–10%) are a realistic target.
- Gauthier et al. suggest a first-order "motor time constant" model (common in sims) is too crude for transients. His explicit L/R + back-EMF model is justified.

### Gaps
- Did not find open, validated small-FPV (5", 6S, 8 kHz loop) electro-thermal powertrain + 6DOF + firmware-in-the-loop co-simulation.
- NASA real-time eVTOL powertrain modeling details (fidelity, time step) were not read; only titles/abstracts were accessed.
- Modelica DroneLibrary code repository link not confirmed from the abstract page.

## 5. Validation against real data (blackbox, ESC telemetry, thrust stands, system ID)

### Takeaway
Validate in layers:
1. **Bench (thrust stand):** motor + ESC + prop efficiency maps and step responses, measuring electrical power, RPM, thrust and torque.
2. **Battery:** discharge tests (voltage vs current/SoC).
3. **Flight logs:** compare simulated vs logged voltage sag, current, motor RPM and gyro response under identical motor commands, replaying logged commands open-loop through the plant.
Gray-box system ID from IMU + motor commands can recover thrust/torque coefficients, inertia and the motor time constant without a stand.

### Cited Findings
- Saemi & Benedict's validation layering — [Aerospace 2024](https://mdpi.com/2226-4310/11/1/16):
  - motor and ESC efficiency measured separately on a stand with a torque sensor, laser tachometer and three-element power analyzer;
  - battery discharge at 2–4× rated current;
  - integrated model vs a ~6-minute outdoor flight with in-flight torque/speed.
- **Gray-box quadrotor ID without a thrust stand** — [Eschmann, Albani, Loianno, arXiv 2404.07837](https://arxiv.org/html/2404.07837v2)
  - Inputs: proprioceptive data only (accel, gyro, motor commands) plus mass and rotor positions, about one minute of flight from three maneuvers.
  - Identifies: thrust polynomial coefficients, torque coefficients, inertia J and a latent first-order motor time constant T_m. The method is closed-form linear least squares/MLE, with MAP for T_m.
  - Used on a Crazyflie and a large quad; RL policy trained on params from 73 s of data deployed outdoors.
  - The page mentions PX4 ULog/Crazyflie logs, not Betaflight blackbox.
- Nano-drone nonlinear system ID benchmark dataset (2025) — [arXiv 2512.14450](https://arxiv.org/html/2512.14450v1)
- ArduPilot has an official multicopter system-ID workflow (SystemID mode → model development) — [ArduPilot docs](https://ardupilot.org/copter/docs/systemid-model-development.html)
- Bidirectional DShot (ESC returns eRPM to the FC) explained for Rotorflight (Betaflight-derived) — [Rotorflight wiki](https://github.com/rotorflight/rotorflight/wiki/Bidirectional-DSHOT)
- Thrust stands: Tyto Robotics Flight Stand 50/150/500 datasheets and RCbenchmark/Flight Stand software — [FS50](https://cdn.tytorobotics.com/Documents/Datasheets/Flight-Stand-50-Datasheet.pdf); [FS150](https://cdn.tytorobotics.com/Documents/Datasheets/Flight-Stand-150-Datasheet.pdf); [software](https://tytorobotics.com/pages/rcbenchmark-software). A low-cost characterization stand thesis/paper from ÉTS — [ÉTS PDF](https://espace2.etsmtl.ca/32363/1/433%20-%20Development%20of%20a%20low%20cost%20characte.pdf)
- Motor-prop bench digital-twin validation with step transients — [Gauthier et al., arXiv 2312.09981](https://arxiv.org/abs/2312.09981)

### Inferences
- Practical loop for the user:
  1. Fly with bidirectional DShot plus ESC telemetry/current sensor, logging blackbox at high rate (eRPM per motor, vbat, amperage, gyro, motor commands).
  2. Feed the logged motor commands open-loop into his plant model; compare RPM, vbat sag, current and gyro.
  3. Fit unknowns (R_int, motor R/L/Kv, prop CT/CQ, inertia) by least squares, then validate on a different flight.
- A cheap thrust stand (load cell + current shunt + optical RPM) covers static maps. Step-throttle tests give the motor+prop time constant, which is needed for 8 kHz PID realism.
- Do not trust datasheet ESC efficiency: Saemi & Benedict saw up to 10 pp ESC error even with a careful model.

### Gaps
- Not verified: exact Betaflight blackbox field names and rates for eRPM/ESC telemetry (`debug_mode` options, `motor[]`/`eRPM` fields), and specific Tyto stand accuracy specs (datasheets found, not read).
- No paper found that validates a full power-train + flight sim specifically against Betaflight blackbox logs.
