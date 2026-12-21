# Power-train simulation for an FPV drone: power electronics, motor drives, batteries (state late 2026)

Context: the user already has a C simulator with averaged models (Thevenin R0+R1C1 battery, wires, LC bus, MOSFET conduction/switching/dead-time losses, BLDC with R(T), L, back-EMF, iron losses, heating). These notes cover tools and data that could add realism and FMI coupling to a flight-physics sim.

## 1. PLECS (Plexim): approach, thermal, motors, C-Script, FMU, licensing, Linux

### Takeaway
PLECS is the most direct commercial match for "switched inverter + thermal + motor". PLECS 5.0 (Feb 2026) imports and exports FMI 2.0/3.0 FMUs (Model Exchange and Co-Simulation) and runs on Linux. It is expensive: Blockset costs 7,000 EUR for an individual permanent license. A Standalone trial, student license and save-disabled demo mode exist.

### Cited Findings
- **Versions:** PLECS 5.0 was released 6 Feb 2026. It imports and exports Model Exchange and Co-Simulation FMUs under FMI 2.0 and 3.0, and adds a PLECS Spice add-on and an analytical Jacobian in the Standalone solvers. — [Plexim release notes](https://plexim.com/node/1576)
- **FMU history:** 4.5 (Jan 2021) added an FMU import block for Model Exchange. 4.7 (Mar 2023) exported atomic subsystems as Model Exchange FMUs. 5.0 is the first version with full import/export of both FMU types. — [Plexim release notes](https://plexim.com/node/1576)
- **Thermal:**
  - 4.8 (Feb 2024) added a thermal impedance matrix for thermal coupling between semiconductors and a Thermal Package Description.
  - 4.9 (Dec 2024) detects and fixes errors in thermal impedance parameters in semiconductor XML datasheets.
  - 4.6 added a "thermal interface resistance" parameter.
  - Source: [Plexim release notes](https://plexim.com/node/1576)
- **C-Script:** the C-Script block (custom C components) has existed since 3.0 (2010). Dynamic I/O and state counts came in 3.1. Multiple ports and string parameters came in 3.7. — [Plexim release notes](https://plexim.com/node/1576)
- **Machine models:**
  - 3.2 (2011): two PMSM implementations, including voltage-behind-reactance.
  - 3.4: full VBR for the synchronous machine models.
  - 4.0 (2016): synchronous-machine lookup-table models that can be imported from FEM tools.
  - Source: [Plexim release notes](https://plexim.com/node/1576)
- **Scripting:** JSON-RPC (4.6) and Octave scripting (4.4/4.5). The release notes do not mention Python explicitly. — [Plexim release notes](https://plexim.com/node/1576)
- **Platforms:** Windows, macOS and Linux are covered for both Standalone and Blockset. Standalone installs without admin rights. Blockset requires MATLAB/Simulink. — [PLECS 5.0 docs, Before You Begin](https://docs.plexim.com/plecs/5.0/before-you-begin/)
- **Trial, student and demo:** Standalone can request a trial or student license, or run in demo mode, where simulation works but saving is disabled. Floating licenses use FlexNet. — [PLECS 5.0 docs](https://docs.plexim.com/plecs/5.0/before-you-begin/)
- **Commercial prices (EUR, permanent, 1 year of maintenance included):**
  - PLECS Blockset: 14,000 concurrent / 9,800 dongle / 7,000 individual.
  - PLECS Coder add-on: same prices.
  - Annual lease is 50% of the permanent price.
  - No Standalone price is shown on the page.
  - Dongle licenses work only on Windows and macOS.
  - RT Box 1 costs 9,800 EUR.
  - Source: [Plexim commercial price list](https://www.plexim.com/store/commercial). A separate academic list exists: [Plexim academic price list](https://www.plexim.com/store/academic).

### Inferences
- **What PLECS adds over the user's C models:** PLECS uses an ideal-switch, piecewise-linear method, and its thermal descriptions use loss lookup tables from manufacturer XML datasheets. Losses are looked up as E_on/E_off(V, I, Tj) and conduction curves rather than computed from analytic formulas. That is the main realism gain. A practical alternative is to copy the method into C: tabulate E_on/E_off/V_ce(I, Tj) from MOSFET datasheets and add a Foster/Cauer RC network per device.
- **Coupling to a flight sim:** with 5.0 FMU export, a PLECS ESC+motor+thermal model could in principle be exported as a Co-Simulation FMU and stepped from a C flight sim through the FMI C API. Whether the demo or trial license permits FMU export was not verified.
- **Cost:** for a hobbyist, the price makes the trial or student route (KPI enrolment in 2027) the only realistic access.

### Gaps
- PLECS Standalone list price was not shown on the page.
- No information found on whether exported FMUs need a PLECS license at runtime.
- No explicit statement found on Python API support (only JSON-RPC/XML-RPC, which Python could call).

## 2. PSIM, SIMetrix/SIMPLIS, Simscape Electrical

### Takeaway
- **PSIM** is now Siemens "Simcenter PSIM" after Siemens acquired Altair. It has motor-drive templates, average blocks and, as of 2026.1, FMU import.
- **SIMetrix/SIMPLIS** has a free "Elements" edition but no confirmed motor, thermal or FMU support.
- **Simscape Electrical** has a ready BLDC + thermal example and full FMI 2.0/3.0 export through Simulink FMU Builder, but needs costly MATLAB toolboxes.

### Cited Findings
- **Simcenter PSIM 2026.1:**
  - FMI/FMU import for co-simulation.
  - New average blocks (impulse and variable-frequency variants).
  - Solver license pooling.
  - Motor-control design templates (MCDS) separate the rotor reference angle from the initial angle, which can be imported from Flux motor models.
  - New nonlinear C and L models (2026).
  - Source: [Siemens Simcenter blog: Simcenter PSIM 2026.1](https://blogs.sw.siemens.com/simcenter/simcenter-psim-2026-1/)
- **PSIM 2025.0 release notes** are hosted on Altair help. — [PSIM 2025.0 Release Notes PDF](https://2025.help.altair.com/2025/powersim/PSIM_2025.0_Release_Notes.pdf)
- **FEM link:** Altair FluxMotor / Flux e-Machine Toolbox export lookup-table motor models to PSIM. — [Altair FluxMotor help](https://help.altair.com/FluxMotor/topics/new_exports_of_lut_to_system_psim.htm)
- **Thermal device files:** a community thread discusses converting PLECS thermal device XML files to the PSIM Thermal Module format. — [Altair community](https://community.altair.com/discussion/39505/converter-for-thermal-device-xml-files-from-plecs-to-psim)
- **SIMetrix/SIMPLIS:**
  - The free version is "SIMetrix/SIMPLIS Elements".
  - Prices are by quote only; maintenance is 15% of list price.
  - The FAQ does not mention Linux, FMU, motors or thermal.
  - Source: [SIMetrix FAQ](https://www.simetrix.co.uk/support/faqs.html)
  - Edition comparison: [SIMetrix product matrix](https://www.simetrix.co.uk/products/product-matrix.html)
- **Simscape Electrical BLDC + thermal:** MathWorks ships a "BLDC Position Control with Thermal Model" example. — [MathWorks example](https://au.mathworks.com/help/sps/ug/bldc-position-control-thermal.html)
- **Switching vs averaged inverter models:** MathWorks has a page on modelling inverter switching dynamics with Simscape Electrical. — [MathWorks MCB: Modeling switching dynamics in inverter](https://www.mathworks.com/help/mcb/gs/modeling-switching-dynamics-in-inverter-using-simscape-electrical.html)
- **Drive blocks:** [Simscape Electrical: Electric Drives](https://www.mathworks.com/help/simscape-electrical/single-three-multi-phase-drive.html)
- **FMU export from Simulink:**
  - Simulink FMU Builder exports standalone FMUs compliant with FMI 2.0 or 3.0.
  - Supports Co-Simulation or Model Exchange, Linux binaries built on Windows, and source-code FMUs.
  - Simscape is needed to export Simscape models with tunable parameters.
  - Source: [MathWorks: Export Simulink Model as Standalone FMU](https://www.mathworks.com/help/slcompiler/create-standalone-fmus.html)

### Inferences
- A source-code FMU from Simulink/Simscape could be compiled and linked into a C flight sim on Arch Linux. This is the cleanest commercial path for C coupling, but it needs MATLAB + Simulink + Simscape + Simscape Electrical + FMU Builder licenses.
- PSIM and SIMetrix are Windows-centric, as far as the sources show. Linux support for PSIM was not found.

### Gaps
- No public prices found for PSIM or SIMetrix, or for the full MATLAB/Simscape bundle; the MathWorks store page was not checked.
- PSIM Linux support and FMU export (as opposed to import) not confirmed.
- SIMPLIS motor/thermal capability not confirmed from primary sources.

## 3. Open-source: OpenModelica + MSL, GeckoCIRCUITS (Falstad/SimulIDE/Wokwi not covered here)

### Takeaway
- **OpenModelica + the Modelica Standard Library (MSL)** is the strongest free option for a multi-physics power train. The MSL PM synchronous machine has seven thermal heat ports, and OpenModelica exports FMUs.
- **GeckoCIRCUITS** is a free, Java-based power-electronics simulator with thermal, loss and BLDC/PMSM models. It is maintained in a fork (v3.1.0).

### Cited Findings
- **MSL PM machine thermal port:** the PM synchronous machine thermal port (MSL 4.1.0 in the OpenModelica build) has seven heat ports:
  1. stator winding
  2. stator core
  3. rotor core
  4. stray load
  5. friction
  6. damper cage (rotor winding)
  7. permanent magnet
  - Parameters: m = 3 phases and useDamperCage.
  - Source: [OpenModelica MSL docs: ThermalPortSMPM](https://build.openmodelica.org/Documentation/Modelica.Electrical.Machines.Interfaces.InductionMachines.ThermalPortSMPM.html)
- **Related MSL models:**
  - Model reference: [SM_PermanentMagnet (Wolfram SystemModeler mirror of MSL)](https://reference.wolfram.com/system-modeler/libraries/Modelica/Modelica.Electrical.Machines.BasicMachines.SynchronousMachines.SM_PermanentMagnet.html)
  - Lossy magnet component: [PermanentMagnetWithLosses (MSL 4.0.0)](https://doc.modelica.org/Modelica%204.0.0/Resources/helpWSM/Modelica/Modelica.Electrical.Machines.BasicMachines.Components.PermanentMagnetWithLosses.html)
  - Ambient thermal model: [ThermalAmbientSMPM](https://reference.wolfram.com/system-modeler/libraries/Modelica/Modelica.Electrical.Machines.Thermal.SynchronousMachines.ThermalAmbientSMPM.html)
- **OpenModelica FMI work:** there is an active OpenModelica "v1.25-fmi" library-testing branch, with history entries into mid-2026. — [OpenModelica library testing, v1.25-fmi](https://libraries.openmodelica.org/branches/history/v1.25-fmi/2026-05-30%2020:02:53..2026-06-06%2020:11:55.html)
- **OMSimulator** (the OpenModelica FMI co-simulation tool) was presented at the OpenModelica Workshop 2026. — [OMSimulator talk, OM Workshop 2026](https://openmodelica.org/images/M_images/OpenModelicaWorkshop_2026/Lennart_Arun_OMSimulator_talk_OM_2026.pdf)
- **FMI 3.0** is released. — [NAFEMS news](https://www.nafems.org/about-us/media/news/industrynews1003/fmi-3-0-released---a-major-milestone-for-interoperability-in-system-modeling-and-simulation/)
- **GeckoCIRCUITS:**
  - Open source, specialized for power electronics; v3.1.0 marked "latest"; code at github.com/tinix84/GeckoCIRCUITS.
  - Features: thermal modelling, loss calculation, PMSM/BLDC/induction motor models, BLDC control and PMSM FOC examples, Java custom blocks.
  - Automation: GeckoSCRIPT, Python integration, REST API, MATLAB/Simulink co-simulation.
  - Builds and runs on Linux, Windows and macOS.
  - Source: [GeckoCIRCUITS site (tinix84 fork)](https://tinix84.github.io/GeckoCIRCUITS/)
  - Original org: [github.com/geckocircuits](https://github.com/geckocircuits)
  - Python wrappers: [pygeckocircuits](https://github.com/MauererM/pygeckocircuits), [PyGeckoCircuits2 (UPB-LEA)](https://upb-lea.github.io/pygeckocircuits2/intro.html)

### Inferences
- **What OpenModelica fits:** a phase-level, equation-based model of LiPo ECM + DC link + switched or averaged 3-phase bridge + MSL PMSM, with thermal networks from Modelica.Thermal.HeatTransfer. It can be exported as an FMU and called from C. Ideal switches in Modelica cause many events, so a fast flight-sim coupling would likely need an averaged inverter model. This is an inference, not benchmarked.
- **Where GeckoCIRCUITS fits:** good for offline studies of ESC losses and junction temperature. It is Java/GUI-oriented, and no FMU export was found, so it is a poor fit for tight runtime coupling.
- **Falstad, SimulIDE, Wokwi:** not researched in this note (likely covered by another researcher). From general knowledge they are educational or real-time tools without proper thermal or motor-loss models; treat this as unverified.

### Gaps
- No benchmark found for OpenModelica switched-inverter simulation speed.
- Exact OpenModelica release version as of Dec 2026 and FMI 3.0 export status not confirmed from a release page.
- Third-party Modelica power-electronics libraries (e.g., PowerElectronics, Buildings) not checked.
- GeckoCIRCUITS license name and last release date not stated on the fork page.

## 4. Battery modelling: ECM vs PyBaMM, parameter sets, HPPC fitting, measuring FPV pack IR

### Takeaway
For a real-time flight sim, an ECM (1RC or 2RC, with parameters depending on SOC and temperature) fitted from HPPC-style pulse tests is the practical choice. MathWorks notes that 2RC fits mild conditions well, while linear RC models fail in the cold and below about 10% SOC. PyBaMM (v26.12.1.0) is physics-based (SPM/SPMe/DFN with thermal) and uses the fast IDAKLU solver. It has no LiPo/FPV-cell parameter set; the closest are Kokam pouch cells and the high-power Molicel P45B.

### Cited Findings
- **PyBaMM solvers:** the current stable docs show PyBaMM 26.12.1.0. IDAKLUSolver is the default and recommended solver; IDAKLUJax and JaxSolver are experimental. — [PyBaMM solvers notebook](https://docs.pybamm.org/en/stable/source/examples/notebooks/performance/03-pybamm-solvers.html)
- **PyBaMM thermal options:** [Thermal model options notebook](https://docs.pybamm.org/en/stable/source/examples/notebooks/models/using-model-options_thermal-example.html)
- **MATLAB bridge:** MathWorks has an article on running PyBaMM from MATLAB. — [MathWorks technical article](https://www.mathworks.com/company/technical-articles/running-pybamm-from-matlab.html)
- **PyBaMM parameter sets:**
  - Chen2020 / OKane2022 / ORegan2022: LG M50.
  - Ecker2015: Kokam SLPB 75106100 pouch; thermal data from a 5 Ah Kokam power pouch.
  - Marquis2019 / Xu2019: Kokam SLPB78205130H.
  - Mohtat2020: NMC532 pouch.
  - NCA_Kim2011: NCA pouch.
  - Prada2013: LFP.
  - MolicelP45B_AboutEnergy2026: high-power 21700 NCA/Si; needs pybamm[bpx].
  - Several 2026 Paten sets.
  - None of these is a hobby LiPo.
  - Source: [PyBaMM parameter sets](https://docs.pybamm.org/en/latest/source/api/parameters/parameter_sets.html)
- **liionpack:** a Python package for simulating battery packs with PyBaMM (JOSS paper). — [JOSS liionpack paper](https://joss.theoj.org/papers/10.21105/joss.04051.pdf); [OSTI record](https://www.osti.gov/pages/biblio/1847507-liionpack-python-package-simulating-packs-batteries-pybamm)
- **PyBaMM reference paper:** [Sulzer et al., JORS](https://www.doi.org/10.5334/JORS.309)
- **HPPC workflow (MathWorks Simscape Battery):**
  - Constant-current charge and discharge pulses, recording voltage and temperature.
  - Standards cited: USABC, IEC 62660-1, SAE J1798, ISO 12405-1, INL/EXT-15-34184.
  - R0 = |ΔU / I| at a threshold time after the pulse edge; RC terms fitted with fitECM, with 0 to 3 RC pairs.
  - 2RC fits linear mild-condition data well; linear RC models fail at cold temperatures or SOC below about 10%.
  - Parameter tables can be merged across temperature, SOC and current.
  - Source: [MathWorks HPPC parameter estimation workflow](https://mathworks.com/help/simscape-battery/ug/hppc-parameter-estimation-workflow.html)
- **Measuring internal resistance:**
  - DC load: R = (OCV − V_loaded)/I with a pulse of 1 s or more.
  - Two-tier DC (IEC 61951-1): low current for 10 s, then high current for 3 s.
  - The AC 1 kHz reading is much lower than DC (example 18650: about 36 mΩ AC vs about 110 mΩ DC).
  - EIS separates the Randles R1, R2 and C.
  - Source: [Battery University BU-902](https://batteryuniversity.com/article/how-to-measure-internal-resistance)
  - Related: [Keysight blog on Li-ion IR measurement](https://blogs.keysight.com/blogs/tech/bench.entry.html/2022/05/31/a_deeper_look_atlithium-ioncellinternalresista-FDxT.html)

### Inferences
- **DIY HPPC for an FPV pack:** use flight blackbox logs (Betaflight vbat + current sensor) or a bench electronic load. Run pulses at several SOCs, take R0 from the instantaneous voltage drop, and fit R1/τ1 (and R2/τ2) from the relaxation curve. This maps directly onto the user's existing Thevenin model.
- **Charger IR readings:** hobby chargers and 1 kHz meters understate the DC resistance the drone actually sees under punch-outs, so the DC step method is more relevant.
- **PyBaMM coupling:** PyBaMM is likely too slow and too Python-bound for in-loop real-time coupling with a C flight sim. It is better used offline to generate OCV and R tables or to validate the ECM. This is an inference; no timing numbers were found.

### Gaps
- No published PyBaMM timing figures for SPM/SPMe/DFN were found in the fetched docs.
- No open, validated ECM parameter set specifically for high-C (75–150C) hobby LiPo or Li-ion packs was found.

## 5. BLDC/PMSM realism, parameter sources, open FPV motor data, relevant papers

### Takeaway
- **Bench data:** two main sources:
  - The Tyto Robotics/RCbenchmark database: over 900 propulsion systems; thrust, torque, RPM, V, I, power and efficiencies.
  - miniquadtestbench: FPV-specific thrust/current/RPM/efficiency curves, but older and without temperature or R/Kv.
- **Papers:** the arXiv "Digital Twin of a BLDC motor-propeller" (2023) shows that measured behaviour departs substantially from textbook linear models.

### Cited Findings
- **Tyto database contents:**
  - Fields: thrust, torque, RPM, voltage, current, electrical and mechanical power, motor/ESC, propeller and overall efficiency.
  - Coverage: over 900 propulsion systems, 71 motors, 115 props, 35 ESCs (as of a May 2023 article).
  - Account creation is free. Uploading requires an RCbenchmark stand. No CSV export is mentioned. Temperature is not mentioned.
  - Source: [Tyto Robotics: how to use the database](https://tytorobotics.com/blogs/articles/how-to-use-the-database-for-drone-motors-propellers-and-escs); [database](https://database.tytorobotics.com/)
  - Example FPV-class entry: [Brother Hobby 1404 4600KV](https://database.tytorobotics.com/tests/7xzn/brother-hobby-1404-4600kv)
- **miniquadtestbench Motor Explorer:**
  - Throttle-ramp graphs of thrust, RPM, V and A; tables of weight, W, g and g/W.
  - Graphs export as PNG or to Plot.ly; no raw download is mentioned.
  - No Kv, R or temperature data; footer copyright 2015.
  - Source: [miniquadtestbench Motor Explorer](https://www.miniquadtestbench.com/motor-explorer.html); [miniquadtestbench.com](https://miniquadtestbench.com)
  - Per-motor data page example: [motorinfo uid=282](https://www.miniquadtestbench.com/assets/components/motordata/motorinfo.php?uid=282)
- **Digital-twin paper:**
  - Gauthier, Biederman, Gyovai, Wilhelm, arXiv:2312.09981 (Dec 2023): a BLDC motor + propeller digital twin with back-EMF, propeller drag, and the finite response from winding L and R.
  - Validated on KDE2315XF-885 + 9.5" prop and AIR 2216/880 + 10" prop, driven by a Holybro ESC.
  - Finds steady-state and transient behaviour departs substantially from linearized literature models.
  - Source: [arXiv 2312.09981](https://arxiv.org/abs/2312.09981); [HTML version](https://ar5iv.labs.arxiv.org/html/2312.09981)
- **Other candidates (not fetched or verified):**
  - MDPI Aerospace 11(1):16: [MDPI](https://mdpi.com/2226-4310/11/1/16)
  - KU Leuven "virtual" drone propulsion paper: [Lirias PDF](https://lirias.kuleuven.be/bitstream/123456789/673668/2/theysvirtual.pdf)
  - NASA multirotor test paper: [NASA rotorcraft PDF](https://rotorcraft.arc.nasa.gov/Publications/files/72-2016-374.pdf)
  - Static thrust datasets: [IEEE DataPort static thrust test](https://ieee-dataport.org/keywords/static-thrust-test)

### Inferences
- **Getting motor parameters for the user's model:**
  - Phase-phase R: 4-wire milliohm measurement, halved for wye.
  - L: LCR meter.
  - Kv: spin the motor with a drill and measure back-EMF frequency and amplitude.
  - No-load current vs RPM at several voltages to separate friction from iron loss (Steinmetz-style k_h·f + k_e·f²).
  - Thermal R/C: heating and cooling curves at fixed load.
  - Cross-check thrust and current against Tyto/MQTB curves for the same motor and prop.
  - This is a standard method from engineering practice, not from the sources above.
- **Model choice:** a phase-level 6-step (trapezoidal, BLHeli/Bluejay/AM32 style) model with a switched or averaged bridge captures commutation ripple, demag and timing effects that a DC-equivalent model misses. FOC models suit sinusoidal-drive ESCs. Most FPV ESCs run 6-step firmware, which is an inference from general knowledge.

### Gaps
- No open database with FPV motor winding R, L, iron-loss coefficients or thermal time constants was found.
- eCalc was not researched (it is a paid web calculator).
- Accuracy numbers for the arXiv digital twin were not extracted.

## 6. Electro-thermal co-simulation and FMI support summary

### Takeaway
FMI is the common coupling route. PLECS 5.0 (import and export, FMI 2.0/3.0), Simulink FMU Builder (export, FMI 2.0/3.0, source code, Linux) and OpenModelica/OMSimulator (export and co-simulation) all support it. Simcenter PSIM 2026.1 imports FMUs. No FMU support was found for GeckoCIRCUITS or SIMetrix.

### Cited Findings
- **PLECS 5.0:** FMI 2.0/3.0 Model Exchange and Co-Simulation import and export. — [Plexim release notes](https://plexim.com/node/1576)
- **Simulink FMU Builder:** FMI 2.0/3.0, Co-Simulation or Model Exchange, Linux binaries, source-code FMU. — [MathWorks](https://www.mathworks.com/help/slcompiler/create-standalone-fmus.html)
- **Simcenter PSIM 2026.1:** FMU import. — [Siemens blog](https://blogs.sw.siemens.com/simcenter/simcenter-psim-2026-1/)
- **OpenModelica:** FMI testing branch active through 2026; OMSimulator presented in 2026. — [OM library testing](https://libraries.openmodelica.org/branches/history/v1.25-fmi/2026-05-30%2020:02:53..2026-06-06%2020:11:55.html); [OMSimulator 2026 talk](https://openmodelica.org/images/M_images/OpenModelicaWorkshop_2026/Lennart_Arun_OMSimulator_talk_OM_2026.pdf)
- **GeckoCIRCUITS:** coupling is via MATLAB/Simulink co-simulation, Python or REST rather than FMI. — [GeckoCIRCUITS site](https://tinix84.github.io/GeckoCIRCUITS/)

### Inferences
- **Recommended architecture for the user:**
  1. Keep the flight sim and a fast averaged power-train model in C at about 1–10 kHz.
  2. Calibrate that model offline against detailed switched or thermal models (PLECS trial, OpenModelica, GeckoCIRCUITS), PyBaMM, and real bench and blackbox data.
  3. Optionally load a source-code FMU (from OpenModelica or Simulink) via an FMI C loader, such as the reference FMI library or fmi4c (not verified here), when higher fidelity is needed.
- **Why not switch every cycle in the loop:** fully switched ESC simulation (24–96 kHz PWM per phase) in-loop with flight physics would be orders of magnitude slower than real time. Averaged inverter models with loss lookup tables are the standard compromise. This is an inference; no benchmark was found.

### Gaps
- No measured speed comparisons of these tools on a 3-phase BLDC inverter benchmark were found.
- FMI C-loader libraries for a pure-C host were not researched.
