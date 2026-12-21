# KiCad + SPICE-family simulators for realistic FPV-drone power electronics (6S, 5", 4-in-1 ESC)

Scope: KiCad simulation and PCB-parasitic tooling, ngspice (incl. libngspice embedding), LTspice, QSPICE, Xyce, Qucs-S, MOSFET thermal models, BLDC/inverter examples. Researched 2026-12-21. No Russian sources used. (Some pages were stored copies retrieved Oct-Dec 2026.)

## 1. KiCad (current 10.x): simulator, model attachment, APIs, parasitics

### Takeaway
KiCad 10 (released 2026-03-20, at 10.0.6 by Aug 2026) has ngspice built into the schematic editor with OP/DC/AC/TRAN/PZ/NOISE/SP/FFT. Vendor SPICE models attach per-symbol via the "Simulation Model" dialog, but only if they are unencrypted standard SPICE. KiCad itself does **not** extract board parasitics or thermal behaviour. That needs third-party plugins and tools (KiCad-Parasitics for DC R plus loop L, openEMS via gerber2ems/kicad2ems, FastHenry). The IPC API (protobuf/NNG) covers the PCB editor only in v9/v10 and has no simulator API.

### Cited Findings
- KiCad 10.0.0 was released on 2026-03-20. The announcement mentions only "improvements to the simulator plotting tools" for the simulator. — [KiCad blog](https://www.kicad.org/blog/2026/03/Version-10.0.0-Released/)
- Point releases followed: 10.0.1 (Apr 2026), 10.0.3 (May), 10.0.4 (Jun), 10.0.5 (Jul), 10.0.6 (Aug 2026). — [KiCad 10.0.6](https://www.kicad.org/blog/2026/08/KiCad-10.0.6-Release/), [10.0.5](https://kicad.org/blog/2026/07/KiCad-10.0.5-Release/)
- KiCad uses ngspice, run from the Schematic Editor, with a probe tool for net voltages and pin currents. It claims compatibility with models meant for SPICE, LTspice, PSpice and HSpice. It "does not currently bundle any third party SPICE libraries", so vendor models must be downloaded from manufacturers. — [kicad.org/discover/spice](https://kicad.org/discover/spice)
- Analyses (v9 manual): OP, DC sweep, AC, TRAN, PZ (pole-zero), NOISE, SP (S-parameter), FFT. OP and PZ print to the log. — [KiCad 9 Eeschema manual, Simulator](https://docs.kicad.org/9.0/en/eeschema/eeschema.html)
- Model assignment: Symbol Properties → "Simulation Model…".
  - Data is stored in fields `Sim.Device`, `Sim.Type` and `Sim.Params`.
  - Model sources are inferred R/L/C, built-in models (R/L/C, TL, switches, sources, diodes, transistors), "SPICE model from file" (`.lib`/`.sub`/`.model`/`.subckt`, "must not be encrypted"), or IBIS `.ibs`.
  - A Pin Assignments tab maps symbol pins to model pins. The manual warns that mapping mistakes cause erroneous results.
  - Source: [KiCad 9 manual](https://docs.kicad.org/9.0/en/eeschema/eeschema.html)
- Compatibility: there is a "Compatibility mode" dropdown and a "User configuration" option that refers to `.spiceinit`. The manual warns that some simulators' extensions are unsupported by ngspice. — [KiCad 9 manual](https://docs.kicad.org/9.0/en/eeschema/eeschema.html)
- Other simulator features:
  - "Simulation → Show SPICE netlist…" exposes the netlist.
  - Dot-directives can go in schematic text, and the Simulation Command dialog overrides them.
  - The Tuner works on R/L/C/DC sources and snaps to E-series.
  - Limitations: no ngspice `.plot` directive, user signals plot only after completion, and oscillators may fail to start.
  - Suggested convergence options: `gmin=1e-10`, `abstol=1e-10`, `reltol=0.003`, `cshunt=1e-15`, flagged "can lead to erroneous results".
  - Source: [KiCad 9 manual](https://docs.kicad.org/9.0/en/eeschema/eeschema.html)
- XSPICE code models in KiCad: install `Simulation_XSPICE.kicad_sym` plus `Simulation_XSPICE.sp`. More than 60 code models are available, and users can write their own in C. Examples include a 2.5 kW class-D amplifier built with `d_pwm` and others. — [FOSDEM 2025 slides, Holger Vogt](https://fosdem.org/2025/events/attachments/fosdem-2025-5619-ngspice-xspice-elemental-devices-made-available-in-kicad/slides/237470/Fosdem202_8rKMx6m.pdf)
- IPC API:
  - Remote control of a running KiCad over Protocol Buffers + NNG on UNIX sockets. The first stable version was for KiCad 9.0. — [dev-docs IPC API](https://dev-docs.kicad.org/en/apis-and-binding/ipc-api)
  - In KiCad 9 and 10, IPC plugins work only in the PCB Editor and need a running GUI, and plotting/export is unsupported (call `kicad-cli` instead).
  - KiCad 11 adds headless operation via `kicad-cli`, plotting/export, and schematic-editor plugins.
  - The official binding is `kicad-python` on PyPI. Executable (non-Python) plugins are also possible.
  - No simulator API is mentioned.
  - Source: [dev-docs, For Add-on Developers](https://dev-docs.kicad.org/en/apis-and-binding/ipc-api/for-addon-developers/)
- KiCad links to libngspice through a C++ interface. The ngspice page lists "a C++ interface used by KiCad". — [ngspice shared](https://ngspice.sourceforge.io/shared.html); KiCad source docs: [ngspice.h doxygen](https://docs.kicad.org/doxygen/ngspice_8h_source.html)
- **KiCad-Parasitics** (GPL-3.0) is a plugin that computes DC resistance between two marked points.
  - It builds a resistance network from track length, width and stackup copper thickness and solves it with ngspice.
  - An "Inductance" tab computes loop inductance of the shortest path using bfieldtools (BEM). Limits: shortest path only, planes not modelled, arcs treated as chords, no mutual coupling.
  - It models microstrip/stripline traces (distributed RLGC above λ/20) and vias as R-L with C to the planes.
  - Tested with KiCad 9 and 10, via the IPC API or the deprecated pcbnew API.
  - Source: [GitHub Steffen-W/KiCad-Parasitics](https://www.github.com/Steffen-W/KiCad-Parasitics)
- **openEMS integration:**
  - Antmicro's `gerber2ems` exports a PCB for openEMS FDTD simulation (SI/S-parameters). — [github antmicro/gerber2ems](https://github.com/antmicro/gerber2ems), [Antmicro blog](https://antmicro.com/blog/2023/11/open-source-signal-integrity-analysis)
  - `kicad2ems` (forum post Oct 2026, repo github.com/lowprocess/kicad2ems) is a Python wrapper/KiCad plugin. It has openEMS setup, a 2.5D MoM solver with optional CuPy GPU, its own GPU FDTD, E/H/J field dumps and S-parameter viewing. The author says it is "entirely vibecoded", and no licence is stated. — [KiCad forum](https://forum.kicad.info/t/kicad2ems-direct-layout-to-electromagnetic-simulation-tool/72007)
- **FastHenry2:** frequency-dependent self/mutual inductance and resistance of 3D conductors (magnetoquasistatic). It can emit SPICE-compatible equivalent circuits. The site version is a Windows port of the original MIT Unix code, with source included. — [fastfieldsolvers.com](https://fastfieldsolvers.com/software.htm). A GitHub fork exists: [hpretl/FastHenry2](https://github.com/hpretl/FastHenry2)
- **FasterCap:** 2D/3D capacitance extractor, binaries and source for Windows and 32/64-bit Linux. — [fastfieldsolvers.com](https://fastfieldsolvers.com/software.htm)
- FreeCAD's EM Workbench drives FastHenry/FasterCap from FreeCAD geometry. — [FreeCAD wiki EM Workbench](https://wiki.freecad.org/EM_Workbench)

### Inferences
- Practical KiCad path for the ESC:
  1. Draw the half-bridge, bus caps and battery leads in Eeschema.
  2. Attach vendor `.lib` MOSFET models (Infineon OptiMOS L3, Nexperia, onsemi, Toshiba) through "SPICE model from file" and map G/D/S plus Tj/Tcase pins.
  3. Add lumped parasitic L/R for loop and lead inductance, obtained from KiCad-Parasitics or FastHenry, or from kicad2ems/openEMS for HF ringing.
- KiCad's own simulator is not scriptable through the IPC API. For batch runs, export the netlist, or write a netlist by hand, and drive ngspice (CLI or libngspice) directly from C. This is the better route for a C programmer anyway.
- Encrypted vendor models (some PSpice `.lib` files are encrypted) will not work in KiCad/ngspice.

### Gaps
- KiCad 10 simulator changes beyond "plotting improvements" were not found, and the v10 manual host was blocked for direct download.
- KiCad's built-in PCB Calculator capabilities (track width/inductance calculators) were not verified.
- Elmer FEM and Sparselizard workflows with KiCad were not researched. No primary source was found in time, so their thermal/EM suitability is unverified here.
- No tool found does full automatic PCB thermal + electrical co-extraction from a KiCad file.

## 2. ngspice: embedding (libngspice), co-simulation, XSPICE, OSDI, electro-thermal

### Takeaway
ngspice (latest 47, Aug 2026, BSD) is the best fit for embedding into the user's C simulator.
- libngspice exposes `ngSpice_Init_Sync` with callbacks. The host supplies the value of "EXTERNAL" voltage/current sources at each time point and can veto or adjust the timestep.
- It can also read back all vectors every step, set breakpoints, and alter parameters mid-run.
- The VDMOS model has built-in self-heating with Tj/Tc thermal nodes, and since ngspice-47 a body-diode soft-recovery option.
- d_cosim couples Verilator, Icarus or GHDL HDL (and, by the same mechanism, C shared libraries).

### Cited Findings
- **Shared library basics:**
  - ngspice builds as `.so`/`.dll`. A controlling app can send a netlist, run in a background thread, read data at each time point, stop on a condition, alter device/model parameters and resume.
  - Bindings exist for C, C++ (KiCad), Python (PySpice), Rust (paprika), Go, Octave and others. Example C console apps (`ngspice_cb.7z`) include a feedback loop that changes a device parameter when an output crosses a limit.
  - The API is documented in manual chapter 19 and in `sharedspice.h`.
  - Source: [ngspice shared library page](https://ngspice.sourceforge.io/shared.html)
- **API from `sharedspice.h`** (Copyright 2021-2024 Holger Vogt, modified BSD):
  - `ngSpice_Init(SendChar*, SendStat*, ControlledExit*, SendData*, SendInitData*, BGThreadRunning*, void* userData)`.
  - `ngSpice_Init_Sync(GetVSRCData*, GetISRCData*, GetSyncData*, int* ident, void* userData)`.
  - `GetVSRCData(double* retval, double time, char* nodename, int ident, void*)` "ask for VSRC EXTERNAL value". `GetISRCData` is the same for current sources.
  - `GetSyncData(double time, double* delta, double olddelta, int redostep, int ident, int location, void*)` "ask for new delta time depending on synchronization requirements".
  - Other functions: `ngSpice_Command`, `ngSpice_Circ(char**)` (send a netlist as a string array), `ngGet_Vec_Info`, `ngSpice_running`, `ngSpice_SetBkpt(double time)`, `ngSpice_LockRealloc/UnlockRealloc`, `ngSpice_Reset`.
  - XSPICE event callbacks: `ngSpice_Init_Evt`, `ngSpice_Raw_Evt`, `ngGet_Evt_NodeInfo`.
  - `SendData` delivers all current vector values after each accepted time step.
  - Source: [sharedspice.h (GitHub mirror imr/ngspice)](https://raw.githubusercontent.com/imr/ngspice/master/src/include/ngspice/sharedspice.h)
- **Releases:**
  - ngspice-47 (2026-08-11): "Soft recovery model for VDMOS power transistors", pyplot, .wav I/O.
  - ngspice-46 (2026-03-29): new diode soft-recovery model, CIDER on KLU.
  - ngspice-45 (2025-09-01): d_cosim supports VHDL via GHDL, BSIM 4.8.3.
  - ngspice-44 (2024-12-29): d_cosim supports Icarus Verilog, new shared-API reset/no-spiceinit functions.
  - OSDI (Verilog-A via OpenVAF) was introduced in ngspice-39 (Jan 2023).
  - Source: [ngspice news](https://ngspice.sourceforge.io/news.html)
- **d_cosim + Verilator:**
  - `ngspice vlnggen adc.v` calls Verilator and compiles to `adc.so`.
  - The netlist uses `adut [ins] [outs] null dut` with `.model dut d_cosim simulation="./adc.so"`.
  - Details are in manual ch. 12.4.25 (d_cosim) and 14.3.
  - Source: [ngspice Verilog-CoSim PDF](https://ngspice.sourceforge.io/docs/others/Verilog-CoSim.pdf)
  - `d_process` allows C-code co-simulation (used in a DC-DC converter example). — [FOSDEM 2025 slides](https://fosdem.org/2025/events/attachments/fosdem-2025-5619-ngspice-xspice-elemental-devices-made-available-in-kicad/slides/237470/Fosdem202_8rKMx6m.pdf)
- **Electro-thermal VDMOS:**
  - "Since version 32 ngspice contains a VDMOS power MOS model with comprehensive electro-thermal modeling capability."
  - Parameters: RTHJC, CTHJ, RTHCA (typical 40-120 K/W without heatsink). Enable with instance flag `thermal`: `M1 d g s tj tc PowerM thermal`.
  - The tj/tc nodes are readable and connectable to heatsink RC networks (Rch, Rha, Ch).
  - The tutorial uses a single-stage RC, not Foster/Cauer.
  - Example: IPP083N10N5 gives Tj ≈ 105.8 °C at 30.4 W.
  - A Pass Labs F5 Turbo amp with VDMOS runs "a factor of 10 faster" than the subcircuit version.
  - Vendor subcircuits with tj/tcase nodes (e.g. Infineon Level 3, GaN FETs) are also usable.
  - Source: [ngspice electro-thermal tutorial](https://ngspice.sourceforge.io/ngspice-electrothermal-tutorial.html)

### Inferences
- **Co-simulation design for the user's C sim** (the API makes this feasible; it has not been tested here):
  - Put the ESC + bus + leads netlist in ngspice.
  - Model each motor phase as R + L + an EXTERNAL voltage source for back-EMF, whose value the C sim returns in `GetVSRCData` from rotor angle/speed.
  - Gate drive can also come from EXTERNAL sources driven by the user's C commutation/PWM logic, or from XSPICE digital code models.
  - Read the phase currents back via `SendData`, then compute torque in C and step the 6DOF.
  - `GetSyncData` lets the C side clamp the step size to its own integration step or force breakpoints at PWM edges.
- Self-heating: use the VDMOS `thermal` flag, or Infineon L3 models with Tj pins. Attach a multi-stage Cauer network from vendor data to Tcase.
- Speed: switching-level simulation at a 24-48 kHz PWM with ns edges over seconds of flight will be slow. A common approach (inference) is to run full switching sims for short windows to calibrate the averaged C model (loss vs I, Tj, dV/dt spikes), then fly the averaged model.

### Gaps
- No primary benchmark of ngspice transient speed for 3-phase switching circuits was found.
- The exact shared-library EXTERNAL source syntax (e.g. `V1 n 0 dc 0 external`) was not read directly from manual ch. 19. The header confirms the "VSRC EXTERNAL" concept only.
- No ngspice-native BLDC motor code model was found (there is no dedicated motor device documented in the sources checked).

## 3. LTspice, QSPICE, Xyce, Qucs-S (and GeckoCIRCUITS)

### Takeaway
- LTspice: freeware, Windows/macOS, runs under Wine on Linux, no embedding API.
- QSPICE: free, Windows-only, but uniquely lets you compile C++/Verilog blocks into the sim, with timestep control via `Trunc()`.
- Xyce: open source (Sandia), parallel (MPI), with a C/Python API that steps the sim (`simulateUntil`) plus DAC/ADC devices for mixed-signal coupling.
- Qucs-S: an open GUI front-end (26.2.0, Dec 2026) for ngspice/Xyce with native Linux packages.

### Cited Findings
- **LTspice:**
  - Freeware, no feature/node limits. Platforms are Windows and macOS. Has run on Linux under Wine since 2003. Latest version listed is 26.0.1 (2026-01-14). Original author Mike Engelhardt. — [Wikipedia LTspice](https://en.wikipedia.org/wiki/LTspice)
  - ADI's download page offers macOS, Windows x64 and Windows ARM64 builds only. — [ADI EngineerZone](https://ez.analog.com/design-tools-and-calculators/ltspice/a/faqs-docs/FD560/latest-download-release-notes)
  - "LTspice 26" is promoted by ADI as faster. — [ADI video](https://www.analog.com/en/resources/media-center/videos/6393288638112.html)
- **QSPICE (Qorvo):**
  - Free, including for commercial use. Requires Windows 10/11 64-bit. "C++/Verilog compilers included." — [Qorvo QSPICE page](https://www.qorvo.com/design-hub/design-tools/interactive/qspice)
  - Users "write C++ or Verilog source code into native object code". It has removed device I-V discontinuities and a rearchitected error-based adaptive timestep. Created by Mike Engelhardt (also LTspice's creator). — [Qorvo article](https://www.qorvo.com/design-hub/technical-articles/spicier-spice-free-fast-circuit-simulation-for-mixed-analog-and-digital)
  - C-block features from the Qorvo forum:
    - `Trunc()` can reduce timestep count and "significantly improve timing accuracy for switching events".
    - `EngAtof()` was added 2025-08-20.
    - Access to `*CKTtime`, `*CKTdelta` and `*InstallDirectory`.
    - Source: [Qorvo forum](https://forum.qorvo.com/t/new-cblock-feature-function-and-trunc-example/23321)
- **Xyce (Sandia):**
  - Latest version 7.10 (Aug 2025), previously 7.9 (Jan 2025). Open-source release since 2013, C++ with MPI parallelism. — [Xyce news](https://xyce.sandia.gov/news/)
  - Verilog-A device models via Xyce/ADMS. — [Xyce news](https://xyce.sandia.gov/news/)
  - Xyce 7.10 release notes and user guide are on OSTI. — [OSTI 2585573](https://www.osti.gov/biblio/2585573), [Users' Guide 7.10](https://www.osti.gov/biblio/2585574)
- **Xyce mixed-signal API** (AppNote, Xyce 7.1, 2020):
  - C API (XyceCInterface): `xyce_open/initialize/runSimulation/simulateUntil/close`. A Python ctypes wrapper is `xyce_interface.py`.
  - `simulateUntil(t)` resumes from the last stop and returns the actual time.
  - Device-parameter get, DAC input via `updateTimeVoltagePairs`, ADC output via `getTimeVoltagePairsADC`. YDAC acts as a voltage source.
  - Icarus Verilog coupling via VPI.
  - Known issues (in 2020): YADC breakpoints are not honoured, Python wrapper limits, and RHEL7/Python2 only at that time.
  - Source: [Xyce AppNote Mixed Signal](https://xyce.sandia.gov/files/xyce/AppNote-MixedSignal.pdf)
- **Qucs-S:**
  - Latest 26.2.0 (2026-12-01), previously 26.1.0 (2026-04-09). "Not a simulator by itself".
  - Backends: ngspice (recommended), Xyce (including harmonic balance), QucsatorRF, SpiceOpus.
  - Packages for Linux (AppImage, Flatpak, distros), Windows 64-bit, macOS (Homebrew) and FreeBSD.
  - Features: tuner, parametric sweep, equation-defined sources/RCLs, and "direct support of SPICE models from components datasheets".
  - Source: [Qucs-S site](https://ra3xdh.github.io/), [GitHub ra3xdh/qucs_s](https://github.com/ra3xdh/qucs_s)
  - An AUR package exists. — [AUR qucs-s](https://aur.archlinux.org/packages/qucs-s/)
- **GeckoCIRCUITS** (Java power-electronics simulator) has a documented six-step BLDC drive example.
  - It covers a 3-phase bridge, PWM speed loop, motor Ra = 0.2 Ω, La = 2 mH, back-EMF, Hall and sensorless commutation, and copper/iron/mechanical losses.
  - Thermal is only an exercise, and no licence is stated on that page.
  - Source: [GeckoCIRCUITS BLDC example](https://tinix84.github.io/GeckoCIRCUITS/examples/motor-drives/bldc)

### Inferences
- For an Arch Linux user writing C, the ranking for embedding/co-simulation is: ngspice (native, BSD, in-process C API) > Xyce (native, open, C/Python stepping API, heavier build, MPI) > QSPICE (best C-block ergonomics, but Windows/Wine only, no external embedding API found) > LTspice (GUI/batch only via Wine).
- LTspice and QSPICE are still useful as cross-checks, because vendor MOSFET models are usually tested in LTspice/PSpice.

### Gaps
- No primary statement was found on QSPICE running under Wine on Linux.
- Xyce Python 3 / current mixed-signal API status in 7.10 was not verified (the AppNote is from 2020).
- No speed comparison between simulators for power-switching circuits from a primary source.
- LTspice 26 feature specifics (multithreading etc.) were not retrieved from a primary text source.

## 4. MOSFET thermal modelling (Foster vs Cauer, vendor data, which simulators)

### Takeaway
Vendor "Level 3" electro-thermal models (Infineon) expose Tj and Tcase pins, so self-heating works in any simulator that accepts the PSpice-style subcircuit. ngspice's VDMOS has native thermal nodes. Cauer networks are preferred for chaining die → package → PCB/heatsink, because each node is physical. Nexperia publishes PCB Cauer models (via Siemens PartQuest) and shows Rth(j-amb) varies 4x with board type.

### Cited Findings
- **Infineon model levels:**
  - L0: fast basic subcircuit, 3 pins.
  - L1: constant temperature, set in the analysis.
  - L3: electro-thermal, 5 pins G, D, S, Tj, Tcase. Power is fed as a current into the thermal network, V(Tj) gives °C, and Tcase must be connected (to an external RC, or shorted to Tj).
  - L3 options: dRDS(on), dZth (0 typical .. 1 max) and dVth.
  - Models are delivered as PSpice code, with `.lib` files for SIMetrix/LTspice/Multisim.
  - Recommended settings: Gear method, Abstol 10n. Add external source inductance of about 1 nH per mm of trace plus package L.
  - Source: [Infineon AN Power MOSFET Simulation Models](https://www.infineon.com/dgdl/Infineon-ApplicationNote_PowerMOSFET_SimulationModels-AN-v01_00-EN.pdf)
- Infineon also has a separate app note on thermal equivalent circuit models (Foster/Cauer). — [Infineon Thermal equivalent circuit models AN](https://community.infineon.com/gfawx74859/attachments/gfawx74859/cnigbt/53/1/Infineon-Thermal_equivalent_circuit_models-ApplicationNotes-v01_02-EN.pdf) (not fetched in detail)
- **Nexperia AN50019** (Rev 3.0, Sep 2025):
  - "Foster or Cauer models… can represent the temperature response". They chose Cauer because "each node bears physical significance to a position in the model".
  - PCB Cauer models are free on Siemens PartQuest with Nexperia electrical and Precision Electrothermal models.
  - Connect PCB Cauer after the MOSFET Cauer. Use one PCB model per MOSFET (no thermal coupling between devices). Drive it with the power-loss profile as a current source.
  - LFPAK88 Rth(j-amb) in still air ranges from 36 K/W (1-layer FR4) to 12 K/W (IMS). On a cold plate it ranges from 9.8 to 2.1 K/W.
  - Source: [Nexperia AN50019](https://assets.nexperia.com/documents/application-note/AN50019.pdf)
- ngspice VDMOS thermal (RTHJC/CTHJ/RTHCA, `thermal` flag, tj/tc nodes). — [ngspice electro-thermal tutorial](https://ngspice.sourceforge.io/ngspice-electrothermal-tutorial.html)
- Other vendor documents on SPICE thermal models:
  - [onsemi AND90096](https://onsemi.com/pub/collateral/and90096-d.pdf)
  - [onsemi AN-7532](https://www.onsemi.com/pub/Collateral/AN-7532.pdf), [AN-7534](https://www.onsemi.com/pub/Collateral/AN-7534.pdf)
  - [ST UM1575 SPICE model tutorial](https://st.com/resource/ja/user_manual/um1575-spice-model-tutorial-for-power-mosfets-stmicroelectronics.pdf)
  - [Nexperia AN11261](https://mouser.com/pdfDocs/AN11261-3.pdf)
  - [Using RC Thermal Models](https://www.mouser.com/pdfDocs/UsingRCThermalModels.pdf)
  - These were found in search but not read in detail.

### Inferences
- For a 4-in-1 ESC (eight to twelve small PQFN/DFN MOSFETs on one board), per-device Cauer chains miss board-level thermal coupling, as Nexperia notes. A shared board-node RC network, written as a hand-made Cauer ladder in SPICE or in the user's C code, would be needed.
- The datasheet Zth(j-c) curve can be fit to a 3-4 stage Foster network in C (cheap to evaluate). The Foster form is only valid junction-to-case, so convert to Cauer before adding a PCB/ambient stage. This is standard practice, but no fetched source states the conversion rule explicitly.

### Gaps
- Infineon's thermal-equivalent AN content (exact Foster/Cauer guidance) was not read.
- No confirmation of whether specific vendor L3 models run unmodified in ngspice (PSpice syntax compatibility mode is needed, untested).
- No source found on where Toshiba/Vishay publish RC parameters.

## 5. Concrete examples of simulating a 3-phase BLDC inverter / drone power train in SPICE

### Takeaway
Ready-made open SPICE examples specific to FPV ESC power trains were not found. The closest are GeckoCIRCUITS' six-step BLDC example, Bee Technologies' LTspice 3-phase motor "concept kit" slides, and MATLAB/Simscape examples (proprietary). A custom ngspice netlist plus C co-simulation is the realistic path.

### Cited Findings
- GeckoCIRCUITS BLDC six-step example (`.ipes` files for basic, Hall, speed control, current limiting and sensorless). — [GeckoCIRCUITS BLDC](https://tinix84.github.io/GeckoCIRCUITS/examples/motor-drives/bldc)
- Bee Technologies "Concept Kit: 3-phase AC motor drive simulation, LTspice version" (2012). — [SlideShare](https://www.slideshare.net/slideshow/concept-kit-3phase-ac-motor-drive-circuit-simulation-ltspice-version/14258416), [3-phase AC motor model LTspice](https://www.slideshare.net/TsuyoshiHorigome/3phase-ac-motor-model-ltspice)
- A forum thread on basic BLDC inverter switching simulation. — [Electro-Tech-Online](https://electro-tech-online.com/threads/does-this-simulation-correctly-show-basic-switching-of-a-bldc-inverter.143625)
- MathWorks six-step BLDC inverter example (Simscape, proprietary). — [MathWorks](https://au.mathworks.com/help/sps/ug/power-motordrive-BLDC-SixStepInverter.html)

### Inferences
- A minimal realistic ngspice ESC model per phase would contain:
  - Two vendor MOSFET subcircuits (L3 with Tj) or VDMOS with `thermal`, with body diodes (soft recovery in ngspice-46/47).
  - A gate driver as a source with Rg plus dead time.
  - Loop parasitics from KiCad-Parasitics/FastHenry (a few nH).
  - The bus electrolytic plus MLCC with ESR/ESL.
  - Battery leads as R+L, with battery internal R.
  - Motor phase as R + L + B-source/EXTERNAL back-EMF.
  - Mechanics (J, prop torque ∝ ω²) either in C via libngspice callbacks or as an electrical analog inside SPICE.
- These details are general engineering practice, not drawn from a fetched example.

### Gaps
- No open-source GitHub repo was found that simulates an FPV/drone ESC power train in SPICE end to end.
- No published validation of SPICE vs measured Vds ringing on hobby 4-in-1 ESCs was found.
