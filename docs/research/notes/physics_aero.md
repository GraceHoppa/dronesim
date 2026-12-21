# Physics/"reality" simulators for multirotors + rotor aerodynamics tools and data (state as of Dec 2026)

Context: 5" 6S FPV quad on Betaflight, Linux/Arch; user already has an own C sim (6DOF, Ct/Cp props + inflow correction, empirical ground/ceiling/wall, simple VRS, prop imbalance). Goal: pick a physics/world sim to couple with detailed electronics models, and find better aero models/data.

## Q1. Gazebo (gz-sim): versions, multicopter motor model, physics engines, plugin API, SITL lockstep, ROS 2, aero realism

### Takeaway
Gazebo is the most practical open "world" host for an electronics co-sim (C++ system plugins, headless, faster-than-real-time stepping, Betaflight/PX4/ArduPilot SITL bridges), but its stock rotor model is very simple (thrust = k·ω², drag torque = c·thrust, linear rotor drag ∝ |ω|·v⊥, first-order motor lag) — less physics than the user's own C sim. The value is the world/contacts/sensors/rendering and plugin API; rotor aero must be supplied by a custom plugin.

### Cited Findings
- Gazebo Jetty = 10th major release, announced 30 Sep 2025, LTS supported until Sep 2030; primary platform Ubuntu 24.04 amd64 (ARM/Windows/macOS best-effort); ROS 2 Jazzy referenced; new: Zenoh transport option (`GZ_TRANSPORT_IMPLEMENTATION=zenoh`), RL tutorials with Stable-Baselines3, ROS `simulation_interfaces`, Qt6 GUI (plugin migration needed), auto-inertia from mass — [Gazebo Jetty release post](https://discourse.openrobotics.org/t/gazebo-jetty-released/50349)
- Release notes index for all versions — [Gazebo release notes](https://gazebosim.org/docs/all/release_notes/)
- gz-physics engines: DART (reference implementation), Bullet, Bullet-Featherstone (active dev, e.g. kinematic link support in 9.6.0), TPE (trivial physics engine for fast kinematics of large environments); MuJoCo not listed — [gz-physics page](https://gazebosim.org/libs/physics); engine switching docs — [switch physics engines](https://gazebosim.org/api/physics/6/switchphysicsengines.html)
- `MulticopterMotorModel` system is a C++ `System` with `Configure()` and `PreUpdate()` overrides; example world `examples/worlds/quadcopter.sdf` — [API docs](https://gazebosim.org/api/sim/9/classgz_1_1sim_1_1systems_1_1MulticopterMotorModel.html)
- Source (read directly) of `MulticopterMotorModel.cc` on gz-sim main: SDF params `rotorDragCoefficient`, `rollingMomentCoefficient` (default 1e-6), `maxRotVelocity`, `motorConstant`, `momentConstant` (default 0.016), `timeConstantUp` (default 1/80 s), `timeConstantDown` (default 1/40 s), `rotorVelocitySlowdownSim`, `motorType`, `motorSpeedPubTopic`. Physics: thrust = motorConstant·ω² (symmetric props assumed); rotor air drag = −|ω|·rotorDragCoefficient·v⊥ (v⊥ = air-relative velocity perpendicular to rotor axis, uses world Wind entity); rolling moment = −|ω|·rollingMomentCoefficient·v⊥; yaw drag torque = −dir·thrust·momentConstant; rotor speed through asymmetric first-order filter (separate up/down time constants). Comments cite Martin & Salaün 2010 ICRA ("The True Role of Accelerometer Feedback in Quadrotor Control") and port of the Gazebo-classic `gazebo_motor_model.cpp` (RotorS lineage) — [MulticopterMotorModel.cc](https://github.com/gazebosim/gz-sim/blob/main/src/systems/multicopter_motor_model/MulticopterMotorModel.cc)
- Gazebo battery system `LinearBatteryPlugin`: params voltage, open-circuit voltage constant/linear coefs, initial charge (Ah), capacity (Ah), internal resistance (Ω), current smoothing tau, `power_load` (W), recharge options, start/stop draining via topics — i.e. a linear OCV-vs-SoC + R_int model, with load given as fixed power, not coupled to motor current by default — [LinearBatteryPlugin.hh](https://github.com/gazebosim/gz-sim/blob/main/src/systems/battery_plugin/LinearBatteryPlugin.hh)
- Real-world use: aerial-autonomy-stack (2026) uses Gazebo Harmonic (ODE physics, Ogre2/OpenGL render) headless, physics step 4 ms for PX4 and 2 ms for ArduPilot; raw real-time factor ~15–20× (capped at 15× for stability), ~3–10× with four PX4 drones — [arXiv 2602.07264](https://arxiv.org/html/2602.07264v2)
- PX4 gz integration docs (gz-bridge, lockstep) — [PX4 Gazebo docs](https://docs.px4.io/main/en/sim_gazebo_gz/); PX4 simulation overview incl. SIH — [PX4 simulation](https://docs.px4.io/main/en/simulation/)
- Betaflight SITL: `make TARGET=SITL` → `obj/main/betaflight_SITL.elf`; UDP 9002 (BF→sim), 9003 (sim→BF, 136-byte FDM packet), 9004 RC input, 9001 RealFlightBridge; UARTs on TCP 576x; supported sims: Gazebo (`iris_arducopter_demo.world`, i.e. ArduPilot-style gazebo plugin) and RealFlight 9 via RealFlightBridge; from Betaflight 2025.12 SITL needs the online configurator over websockets; docs say nothing about lockstep, only advise high PID loop freq — [Betaflight SITL docs](https://betaflight.com/docs/development/SITL)
- aerial-autonomy-stack paper notes Betaflight "offers limited SITL support and minimal autonomy features" — [arXiv 2602.07264](https://arxiv.org/html/2602.07264v2)
- gym-pybullet-drones README states compatibility with Betaflight SITL (so a Python/PyBullet path to Betaflight SITL exists) — [gym-pybullet-drones README](https://github.com/learnsyslab/gym-pybullet-drones)

### Inferences
- For the user: Gazebo stock motor model has no Ct/Cp(J), no inflow, no ground/ceiling/wall/VRS, no motor electrical model — his C sim already exceeds it. Best path: write a custom gz-sim System plugin (C++, `PreUpdate`) that calls his C rotor/electronics library and applies wrenches via `Link::AddWorldForce`/`ExternalWorldWrenchCmd`, using Gazebo only for world geometry (ray queries to ground/walls/ceiling for proximity effects), contacts, sensors and rendering.
- Betaflight SITL does not appear to be lockstep (docs silent); real-time pacing is a constraint when co-simulating heavy electronics models. PX4/ArduPilot have proper lockstep in Gazebo.
- On Arch, Gazebo is officially Ubuntu-targeted; Docker/distrobox with Ubuntu 24.04 is the low-friction route (inference; AUR packages exist but not verified here).

### Gaps
- Gazebo Ionic (Sept 2024, non-LTS) and Harmonic (LTS, ~to 2028) EOL dates not verified in this session. Whether a gz-physics MuJoCo plugin landed in 2025–26 — not found on gz-physics page.
- No source found quantifying Gazebo rotor model accuracy vs flight data.

## Q2. Research simulators compared (AirSim family, Flightmare, RotorS, Pegasus/Isaac, MuJoCo, Webots, jMAVSim, FlightGoggles, gym-pybullet-drones, Genesis, rotorpy, new 2026 entries)

### Takeaway
None of the open research sims ships rotor aero beyond lumped "k·ω² + linear rotor drag (+ blade flapping)"; rotorpy has the richest documented lumped aero set in pure Python, Crazyflow/MuJoCo-Drones-Gym are the 2026 GPU-RL newcomers, Pegasus/Isaac and Project AirSim give photoreal worlds but trivial rotor physics. For realism the aero must come from the user's own model or NeuroBEM-style data; pick the host by world/sensor/rendering needs.

### Cited Findings
**AirSim / Colosseum / Project AirSim**
- Microsoft AirSim site now leads with "Project AirSim announcement" (original AirSim superseded/archived) — [microsoft.github.io/AirSim](https://microsoft.github.io/AirSim/); AirSim was an Unreal plugin with SITL for PX4/ArduPilot and HITL for PX4 — [AirSim README](https://github.com/microsoft/AirSim)
- Colosseum (CodexLabs, AirSim successor): main branch supports only Unreal Engine 5.6; Linux Ubuntu 22.04/24.04 (20.04 branch), Windows 10; macOS experimental — [Colosseum](https://github.com/CodexLabsLLC/Colosseum)
- Project AirSim: now maintained by IAMAI Consulting (IAMAI Simulations) after Microsoft discontinued it; MIT license; UE 5.2 LTS / 5.7 / 5.8; physics backends: built-in "Fast Physics" (C++), JSBSim, Simulink/MATLAB, or no physics; Ubuntu 22.04 primary, ROS 2 Humble bridge; docs for v1.0.0 — [Project AirSim (IAMAI)](https://iamaisim.github.io/ProjectAirSim)

**Flightmare / Agilicious (UZH RPG)**
- Flightmare: Unity rendering + separate physics engine, fully decoupled; can simulate hundreds of quads in parallel for RL; point clouds, VR headset; MIT; README updates stop at 2020 (CoRL 2020 release) — [Flightmare repo](https://github.com/uzh-rpg/flightmare); paper — [arXiv 2009.00563](https://arxiv.org/abs/2009.00563)
- Agilicious stack lists "BEM" dynamics + Flightmare as backend, with SITL/HITL, and Betaflight as autopilot firmware — [arXiv 2602.07264 Table I](https://arxiv.org/html/2602.07264v2); Flightmare integration docs — [Agilicious docs](https://agilicious.readthedocs.io/en/latest/integration/flightmare.html)

**RotorS** — origin of Gazebo's motor model (see Q1, ported `gazebo_motor_model.cpp`) — [MulticopterMotorModel.cc](https://github.com/gazebosim/gz-sim/blob/main/src/systems/multicopter_motor_model/MulticopterMotorModel.cc); RotorS characterized as prioritizing compute speed and hardware integration — [RotorPy paper](https://ar5iv.labs.arxiv.org/html/2306.04485)

**Pegasus Simulator (NVIDIA Isaac Sim)**
- v5.1.0 released 2025-10-26 for Isaac Sim 5.1.0 (not backward compatible); PX4 1.14.3, ArduPilot Copter 4.4 (experimental, untested in 5.1), Ubuntu 22.04; only multirotors — [Pegasus README](https://github.com/PegasusSimulator/PegasusSimulator)
- Dynamics: F_i = c·ω_i² with no time delay, yaw torque k·ΣF, linear drag diag(dx,dy,dz); atmosphere model has no wind/turbulence; sensors (IMU, baro, mag, GPS) with noise + random-walk bias, default 250 Hz (GPS 1 Hz); PhysX physics, RTX rendering decoupled — [Pegasus paper arXiv 2307.05263](https://arxiv.org/html/2307.05263v2)
- OmniDrones (Isaac Sim/Lab) = large-scale GPU RL but tied to NVIDIA Isaac/proprietary drivers — [MuJoCo-Drones-Gym paper](https://arxiv.org/html/2606.08039)

**MuJoCo**
- Menagerie drone models: Skydio X2 (Apache-2.0) and Bitcraze Crazyflie 2 (MIT) — [Menagerie README](https://github.com/google-deepmind/mujoco_menagerie)
- Skydio X2 model: `timestep=0.01`, air density 1.225/viscosity set, four `motor` actuators at thrust sites with `gear="0 0 1 0 0 ±0.0201"`, ctrlrange 0–13 → i.e. control input IS thrust (N) with fixed yaw torque ratio; no rotor speed or motor dynamics — [x2.xml](https://github.com/google-deepmind/mujoco_menagerie/blob/main/skydio_x2/x2.xml)
- MuJoCo-Drones-Gym (M. Tayal, arXiv 2606.08039, 6 Jun 2026): MJX (JAX) GPU back end, Gymnasium/SB3; optional ground effect (Shi et al. model, off when roll/pitch>90°), blade drag ∝ Σ motor speeds (Forster model), downwash between drones (DSL fitted Crazyflie coefficients, lateral <10 m), quadratic thrust/torque — [arXiv 2606.08039](https://arxiv.org/html/2606.08039)

**gym-pybullet-drones / Crazyflow (learnsyslab, Toronto/TUM)**
- gym-pybullet-drones refactor: Gymnasium, SB3 2.0, Betaflight SITL compatible; downwash example; tested Ubuntu 24.04 & macOS 26; Python 3.12 (pybullet built from source beyond 3.10); featured in GitHub Maintainer Spotlight 2026 — [README](https://github.com/learnsyslab/gym-pybullet-drones); original paper (IROS 2021) — [arXiv 2103.02142](https://arxiv.org/pdf/2103.02142)
- Crazyflow (Schuck et al., arXiv 2606.01478): JAX, batched n_worlds×n_drones, differentiable; first-principles model with asymmetric nonlinear motor model (separate spin-up/spin-down), reaction torque, gyroscopic effects, linear drag, params from load cell + flight data; plus "abstracted" data-driven model fit from <4 min of flight data; up to 914 M steps/s on RTX 4090; reports ≥46% smaller sim-to-real gap than gym-pybullet-drones, L2F, CrazySim on Crazyflie 2.1 — [paper](https://arxiv.org/pdf/2606.01478), [repo](https://github.com/learnsyslab/crazyflow)

**rotorpy (UPenn, Folk et al.)**
- Lumped aero: parasitic drag (quadratic), rotor drag (linear in airspeed), blade flapping (pitching moment linear in airspeed), induced drag, translational lift, translational drag; per-rotor hub drag + CoM parasitic force; first-order motor lag; ignores frame lift and spatial wind variation over the airframe — [rotorpy vehicles README](https://github.com/spencerfolk/rotorpy/blob/main/rotorpy/vehicles/README.md)
- Wind: steps, sinusoids, Dryden turbulence; integration via SciPy `solve_ivp` RK45 variable step; no battery model in paper — [RotorPy paper](https://ar5iv.labs.arxiv.org/html/2306.04485)
- v3.0 adds fast non-photoreal pinhole camera, batched cameras — [rotorpy README](https://github.com/spencerfolk/rotorpy); on PyPI — [pypi rotorpy](https://pypi.org/project/rotorpy/)

### Inferences
- Rough fit for this user:
  - World + sensors + SITL + C++ plugins: **Gazebo Jetty/Harmonic** (open, Linux-native, headless, faster-than-real-time).
  - Photoreal camera/FPV video for vision/OSD tests: **Colosseum / Project AirSim** (Unreal; heavy GPU), **Pegasus/Isaac** (NVIDIA-only, Ubuntu 22.04).
  - Fast parameter sweeps / identification / RL: **Crazyflow**, **MuJoCo(-MJX)**, **rotorpy**.
  - Flightmare: useful reference code but appears dormant since ~2020 (README).
- MuJoCo's contact model + `mj_step` C API makes it a credible lightweight alternative host for a C program (link directly, no middleware) — rotor forces via `xfrc_applied`/actuators computed by the user's code (inference from MuJoCo design; not verified in a fetched doc this session).

### Gaps
- Not verified this session: Webots (Cyberbotics, Mavic/Crazyflie examples), jMAVSim (PX4 legacy, Java), FlightGoggles (MIT, Unity, likely dormant), Genesis (drone entity file path not found at expected location), Isaac Lab/OmniDrones/Aerial Gym version status, exact archive date of microsoft/AirSim (GitHub API blocked in this session).

## Q3. Consumer FPV sims (Liftoff, Velocidrone, Uncrashed, DRL, others): physics tuning, modding, data export

### Takeaway
Consumer FPV sims are closed; the only first-party physics detail found is Liftoff's (thrust from independent test-lab part data, drag from projected area sampled at 42 angles). No documented physics API or telemetry export was found; they're unsuitable as a co-sim host.

### Cited Findings
- Liftoff Physics 3.0 reworked thrust from part characteristics using "data from independent testing labs"; Physics 4.0 focuses on drag via projected area sampled from 42 angles at load, interpolating 3 nearest samples, claimed ">98%" accuracy; configurable motor idle speed — [Liftoff Physics 4.0 post](https://www.liftoff-game.com/node/80), [Physics 4.0 upgrade](https://www.liftoff-game.com/node/102)
- Betaflight SITL officially supports only Gazebo and RealFlight 9 (commercial, Windows) as sims — [Betaflight SITL docs](https://betaflight.com/docs/development/SITL)
- Many 2026 "Liftoff vs Velocidrone vs Uncrashed" comparisons exist but are marketing/SEO blog content without physics specifics — e.g. [uavmodel blog](https://blog.uavmodel.com/fpv-simulator-comparison-2026-liftoff-velocidrone-tryp-uncrashed-and-drl/) (low-quality source; not used for facts)

### Inferences
- RealFlight + Betaflight SITL is the only commercial-sim path with real Betaflight firmware in the loop (Windows only).

### Gaps
- No primary sources found on Velocidrone, Uncrashed, DRL Simulator, FPV.SkyDive physics models, modding APIs, or telemetry export. Reverse-engineering would require decompiling (Unity/Unreal builds) — not researched.

## Q4. Aerodynamics: BEMT/vortex/CFD tools, prop data, empirical proximity/VRS models, data-driven models

### Takeaway
Best near-term upgrade path for a 5" quad: (1) NeuroBEM dataset+approach (BEM + learned residual, 400 Hz agile flight data with motor speeds and battery voltage); (2) QPROP/XROTOR-style BEMT with motor model for Ct/Cp(J, RPM); (3) published proximity models (Hsiao ceiling momentum model, ground-effect F_G(h)=g₂/(h²+g₁) with leveling torque, wall suction model); (4) mid-fidelity vortex codes (DUST, FLOWUnsteady) offline to generate lookup tables. UIUC data is mostly larger props.

### Cited Findings
**Data-driven / hybrid**
- NeuroBEM (Bauersfeld, Kaufmann, Foehn, Sun, Scaramuzza, RSS 2021): blade-element model + learned residual; flight data up to 65 km/h in mocap; "50% reduced prediction errors" vs existing models — [project page](https://rpg.ifi.uzh.ch/NeuroBEM.html), [arXiv 2106.08015](https://arxiv.org/abs/2106.08015)
- NeuroBEM dataset: ~1 h 15 min agile flight, 400 Hz, 29 columns (time, body ang. accel/vel, quaternion, body accel/vel, position, 4 motor speeds, 4 motor speed derivatives, battery voltage) + prediction files with predicted/residual forces & torques; quad mass 0.772 kg, inertia diag [0.0025, 0.0021, 0.0043]; per-motor current not included; license not stated — [Readme](https://rpg.ifi.uzh.ch/neuro_bem/Readme.html), download at download.ifi.uzh.ch/rpg/NeuroBEM/

**Prop data / BEMT**
- UIUC Propeller Data Site: Vol 1 (Brandt 2005–08), Vol 2 (Deters 2009–15), Vol 3 (Dantsker 2020), Vol 4 (Dantsker 2021–22, last update 6/12/22); many APC props; static C_T0/C_P0 vs Re plus geometry files; full-zip download — [UIUC propDB](https://m-selig.ae.illinois.edu/props/propDB.html), [Vol 4](https://m-selig.ae.illinois.edu/props/volume-4/propDB-volume-4.html); small-prop test paper — [Deters, Ananda, Selig 2014](https://m-selig.web.engr.illinois.edu/pubs/DetersAnandaSelig-2014-AIAA-2014-2151.pdf)
- QPROP (Mark Drela, MIT): analyzes propeller–motor (or windmill–generator) combinations; tabular output for batch sweeps; companion QMIL for design; latest listed QPROP 1.22 (Dec 2007) — [QPROP page](https://web.mit.edu/drela/Public/web/qprop); motor/prop theory doc — [motorprop.pdf](https://web.mit.edu/drela/Public/web/qprop/motorprop.pdf); XROTOR — [XROTOR](https://web.mit.edu/drela/Public/web/xrotor/); MATLAB port — [Qprop_Matlab](https://github.com/robjds/Qprop_Matlab)

**Mid-fidelity vortex / CFD**
- DUST (Politecnico di Milano + A^3 by Airbus): open-source MIT; potential-flow boundary problem + mixed panel wake / vortex particle method for free vorticity; used for eVTOL/tiltrotor interactional aero; coupled with MBDyn for aeroelastic sim — [DUST project](https://www.aero.polimi.it/en/research-projects/dust), site [dust.polimi.it](https://www.dust.polimi.it/)
- FLOWUnsteady (BYU FLOW Lab, Alvarez): interactional aerodynamics solver for multirotor aircraft and wind energy using vortex particle method — [NSF PAR entry](https://par.nsf.gov/biblio/10354835-flowunsteady-interactional-aerodynamics-solver-multirotor-aircraft-wind-energy), [multirotor VPM post](https://flow.byu.edu/posts/multirotor-vpm2)

**Ground effect**
- Yang et al. (Zhejiang Univ., arXiv 2506.19424, 2025): model f_G = F_G(h)·T·z_B with F_G(h) = g₂/(h²+g₁); leveling torque M_G(h) = g₅h/(h²+g₃h+g₄)²; altitude-dependent rotor drag; on 7" props: √T(0.1 m)/√T(2 m)=0.9486 (i.e. ~11% thrust gain at 0.1 m), rotor drag coefficients drop to ~0.60× near ground, k_T changes ~30% vs torque coeff <10%; leveling torque peaks at h≈0.18 m; RMSE −45.3% with compensation — [arXiv 2506.19424](https://arxiv.org/html/2506.19424v1)
- Sanchez-Cuevas et al. 2017 multirotor ground/ceiling/wall characterization (Cheeseman–Bennett-based) — [Zenodo PDF](https://zenodo.org/record/2621464/files/2017-ROBOT-AerodynamicEffectsModelling.pdf)

**Ceiling effect**
- Hsiao & Chirarattananon (2019, arXiv 1905.04632): momentum-theory ceiling coefficient γ = ½ + ½√(1+δ²/8), δ = R/D (radius/ceiling distance); multirotor corrections α₀ and α₁ (wake recirculation): γ = ½(1−α₁δ²) + ½√((1−α₁δ²)² + (α₀/8)δ²); power at fixed thrust ∝ 1/γ; measured ~3× power reduction near ceiling with 23 mm Crazyflie props (also 50 mm props tested); notes ground effect ≤~50% power cut, negligible beyond ~1 diameter — [arXiv 1905.04632](https://ar5iv.labs.arxiv.org/html/1905.04632)

**Wall effect**
- Yang et al. "Wall Inspector" (arXiv 2509.21496, Sept 2025): near-wall vortices produce destabilizing suction toward the wall; physics-based suction model f(rotor speed, wall distance), parameters identified experimentally; SC-MPC on ducted quad 2.1/2.0 cm RMSE — [arXiv 2509.21496](https://arxiv.org/abs/2509.21496)
- Additional wall-effect references: potential flow model for wall effects (APS DFD 2019) — [APS abstract](https://archive.aps.org/dfd/2019/b17/6); proximity flight study (Nature npj Robotics 2023) — [s44182-023-00002-9](https://doi.org/10.1038/s44182-023-00002-9)

**Vortex ring state**
- Veismann et al. (NASA/Caltech, VFS 2021): Stingray 500 quad (R=0.143 m, v_h=5.12 m/s) in axial descent; critical VRS regime generally −2v_h < v_z < 0; measured mean thrust loss up to ~20% (CFD ~15%), thrust std rising ~4× (0.025→0.1 normalized), attitude oscillation ±2°→>±10°; induced velocities matched Johnson's VRS model with κ=1.15 — [Veismann 2021 PDF](https://rotorcraft.arc.nasa.gov/Publications/files/77-2021-0193_Veismann.pdf)
- Johnson's VRS/induced-velocity model in descent — [Johnson NASA TP-2005-213477](https://rotorcraft.arc.nasa.gov/Publications/files/Johnson%20TP-2005-213477.pdf); quad descent trajectories avoiding VRS — [arXiv 1909.09069](https://ar5iv.labs.arxiv.org/html/1909.09069)

**Rotor drag / flapping in sims**
- Rotor drag ∝ airspeed·rotor speed; blade flapping as longitudinal moment (Svacha et al.); k_z term actually approximates thrust loss from inflow — [RotorPy paper](https://ar5iv.labs.arxiv.org/html/2306.04485)

### Inferences
- For a 5" 6S quad, VRS onset scales with hover induced velocity v_h = √(T/(2ρA)); with Johnson's κ≈1.15 model the user can replace his "simple VRS" with a published induced-velocity curve and add thrust noise (~4× std) from Veismann's data.
- Hsiao's γ formula and Yang's F_G(h) are drop-in replacements for "empirical" ceiling/ground terms in his C sim, with coefficients to re-identify for 5" props (both papers used other prop sizes: 23/50 mm radius, 7").
- NeuroBEM data is a ready validation set for his sim: feed recorded motor speeds + voltage, compare predicted vs measured accelerations (but the platform is ~0.77 kg, not a 5" 6S freestyle quad).

### Gaps
- Exact Cheeseman–Bennett expression (commonly quoted T_IGE/T_OGE = 1/(1−(R/4z)²)) was not confirmed in fetched text; Bangura (rotor flapping) and Kai et al. papers not fetched.
- No verified data on whether UIUC covers 5" (e.g. 5x4.3 tri-blade) FPV props; likely few/none — check Vol 3/4 lists. Tri-blade FPV prop data likely only from vendor/community thrust stands (Tyto/RCbenchmark databases) — not verified.
- OpenFOAM/SU2 setups for small-rotor ground/wall effect, pyBEMT, OpenProp, QBlade status — not researched this session.

## Q5. Battery / motor / electrical models already in sims

### Takeaway
Electrical modelling in existing drone sims is minimal: Gazebo has a linear OCV+R_int battery with a fixed power load; motors everywhere are first-order lag (Gazebo, rotorpy) or an asymmetric nonlinear spin-up/down (Crazyflow); none model ESC commutation, phase currents or Kv/R-based torque. This gap is exactly where the user's electronics models would add value.

### Cited Findings
- Gazebo LinearBatteryPlugin: OCV linear in charge, internal resistance, smoothed current, fixed `power_load` W — [LinearBatteryPlugin.hh](https://github.com/gazebosim/gz-sim/blob/main/src/systems/battery_plugin/LinearBatteryPlugin.hh)
- Gazebo motor: asymmetric first-order rotor speed filter (default τ_up 12.5 ms, τ_down 25 ms) — [MulticopterMotorModel.cc](https://github.com/gazebosim/gz-sim/blob/main/src/systems/multicopter_motor_model/MulticopterMotorModel.cc)
- rotorpy: first-order motor lag, τ from thrust-stand tests; no battery — [rotorpy README](https://github.com/spencerfolk/rotorpy/blob/main/rotorpy/vehicles/README.md), [paper](https://ar5iv.labs.arxiv.org/html/2306.04485)
- Crazyflow: asymmetric nonlinear motor model (separate spin-up/down) identified from load cell — [arXiv 2606.01478](https://arxiv.org/pdf/2606.01478)
- Pegasus: no rotor lag at all — [arXiv 2307.05263](https://arxiv.org/html/2307.05263v2)
- NeuroBEM data: motor speeds, their derivatives and battery voltage at 400 Hz (no currents) — [Readme](https://rpg.ifi.uzh.ch/neuro_bem/Readme.html)
- QPROP couples prop and motor (motor model per Drela's motorprop doc) — [QPROP](https://web.mit.edu/drela/Public/web/qprop), [motorprop.pdf](https://web.mit.edu/drela/Public/web/qprop/motorprop.pdf)

### Inferences
- Coupling plan: electronics sim (ESC/motor/battery, e.g. from the KiCad/SPICE side) computes per-motor ω and bus voltage/current → physics host gets per-rotor wrench from the user's aero model; Gazebo's battery plugin can be replaced by a custom System publishing voltage to the FC SITL.

### Gaps
- PX4/ArduPilot SITL internal battery/motor models and ArduPilot's built-in SITL multicopter (with its own motor/battery model) not researched here.
