# Running REAL drone firmware (FC + ESC) against simulated hardware: SITL, MCU emulators, HITL (state as of Dec 2026)

Context: user flies a 5" Betaflight quad with AM32/BLHeli_32 or Bluejay ESCs, writes his own FC on ESP32-C3, runs Arch Linux, and has his own C physics+electronics simulator he wants to plug real firmware into. Research done 2026-12-21. Several GitHub sources were read directly from raw.githubusercontent.com (master/main branches as of today).

## 1. Flight-controller SITL: Betaflight, INAV, ArduPilot, PX4 — how to feed them from a custom C simulator

### Takeaway
All four major FC stacks can be compiled as a native Linux process with virtual sensors and talk to an external physics engine over UDP/TCP. For a home-made C simulator the easiest, best-documented targets are ArduPilot's JSON backend (fully lockstepped, documented text protocol) and Betaflight SITL (four tiny binary C structs over UDP, very easy to implement in C, but not lockstepped by default). These abstract away the gyro chip, DShot, and the RX — so they test control logic, not electronics.

### Cited Findings
**Betaflight SITL (master, Dec 2026)**
- Build: `make TARGET=SITL`, run `./obj/main/betaflight_SITL.elf`; README still says "only tested on Ubuntu 16.04" and documents the Gazebo 8 + ArduCopterPlugin (iris_arducopter_demo.world) workflow; UARTs bind to `tcp://127.0.0.1:576x`; config is stored in an 8192-byte `eeprom.bin`; README recommends setting ESC protocol to PWM in the configurator to avoid slowdowns — [Betaflight SITL README](https://github.com/betaflight/betaflight/blob/master/src/platform/SIMULATOR/target/SITL/README.md)
- UDP ports in current source: 9001 = raw PWM out (RealFlight bridge), 9002 = PWM out (Gazebo), 9003 = state/FDM in, 9004 = RC in; `--ip`, and `--instance <n>` shifts all ports by 10·n for multiple instances — [sitl.c](https://github.com/betaflight/betaflight/blob/master/src/platform/SIMULATOR/sitl.c)
- Packet structs (doubles): `fdm_packet { timestamp[s]; imu_angular_velocity_rpy[3] rad/s; imu_linear_acceleration_xyz[3] m/s² body; imu_orientation_quat[4] w,x,y,z; velocity_xyz[3]; position_xyz[3]; pressure }`; `rc_packet { timestamp; uint16 channels[16] }`; `servo_packet { float motor_speed[4] }` (0..1, or −1..1 in 3D); `servo_packet_raw { uint16 motorCount; float pwm_output_raw[16] }` (1100–1900) — [SITL target.h](https://github.com/betaflight/betaflight/blob/master/src/platform/SIMULATOR/target/SITL/target.h)
- Sensors are virtual drivers: USE_VIRTUAL_ACC / GYRO (2000 dps scale) / MAG / BARO / GPS, RX over UDP (`ENABLE_RX_UDP`), virtual blackbox; gyro from the FDM packet is converted rad/s → deg/s × 16.4 LSB and pushed via `virtualGyroSet()` — [target.h](https://github.com/betaflight/betaflight/blob/master/src/platform/SIMULATOR/target/SITL/target.h), [sitl.c](https://github.com/betaflight/betaflight/blob/master/src/platform/SIMULATOR/sitl.c)
- Timing: sync options `ENABLE_SIMULATOR_GYRO_SYNC`, `IMU_SYNC`, `GYROPID_SYNC` exist but are commented out by default; a rate estimator compares sim time to real time (`simRate`); `TASK_GYROPID_DESIRED_PERIOD` is set to 100 µs; `ENABLE_GAZEBO_BRIDGE=1` by default (set 0 for legacy X-Plane/RealFlight bridges) — [target.h](https://github.com/betaflight/betaflight/blob/master/src/platform/SIMULATOR/target/SITL/target.h)
- Telemetry to QGroundControl possible by setting a UART to MAVLink on TCP 5762 — [README](https://github.com/betaflight/betaflight/blob/master/src/platform/SIMULATOR/target/SITL/README.md)

**INAV SITL**
- Still marked "under development"; compiled with a normal PC compiler; supported sims: RealFlight, X-Plane, and fl2sitl (blackbox replay over the X-Plane protocol) — [INAV SITL.md](https://github.com/iNavFlight/inav/blob/master/docs/SITL/SITL.md)
- Emulated sensors: IMU, GPS, pitot, mag, rangefinder, baro, battery; select "FAKE" sensor type; UARTs → TCP 5760+; "All other interfaces (I2C, SPI, etc.) are not emulated"; by default uses attitude straight from the simulator, `--useimu` to use IMU data instead ("not recommended") — [INAV SITL.md](https://github.com/iNavFlight/inav/blob/master/docs/SITL/SITL.md)
- RC: MSP_RX over TCP (18 ch), joystick via sim, a real serial receiver on a USB-UART (SBUS 100000 / CRSF 420000 baud; FTDI/CH340 OK, CP2102 not), or a real FC acting as RX proxy (`--fcproxy`) — [INAV SITL.md](https://github.com/iNavFlight/inav/blob/master/docs/SITL/SITL.md)

**ArduPilot SITL JSON backend (most relevant for a custom C sim)**
- Launch `sim_vehicle.py -v ArduCopter -f octaquad --model JSON:127.0.0.1`; physics backend listens on UDP 9002 and replies to the sender — [JSON readme](https://github.com/ArduPilot/ardupilot/blob/master/libraries/SITL/examples/JSON/readme.md)
- ArduPilot → sim (binary): `uint16 magic=18458; uint16 frame_rate; uint32 frame_count; uint16 pwm[16]` (32-channel variant magic 29569 with SERVO_32_ENABLE); frame_rate = SIM_RATE_HZ (keep above loop rate, 400 Hz on copter) — [JSON readme](https://github.com/ArduPilot/ardupilot/blob/master/libraries/SITL/examples/JSON/readme.md)
- Sim → ArduPilot (newline-terminated JSON): required `timestamp`, `imu.gyro`, `imu.accel_body`, `position` (NED), `velocity` (NED), plus `attitude` or `quaternion`; optional `rng_1..6`, `windvane`, `velocity_wind`, `airspeed`, `rc` (12 ch), `battery {voltage,current}` — [JSON readme](https://github.com/ArduPilot/ardupilot/blob/master/libraries/SITL/examples/JSON/readme.md)
- Lockstep by default (simulator is stepped by ArduPilot); `"no_lockstep":true` for real-time backends (must have no space after colon); examples in Python, MATLAB/Simulink and C++ under `libraries/SITL/examples/JSON` — [ArduPilot dev docs: SITL with JSON](https://ardupilot.org/dev/docs/sitl-with-JSON.html)

**PX4**
- Custom simulators implement the Simulator MAVLink API: sim listens on TCP 4560, PX4 connects; sim sends HIL_SENSOR, HIL_GPS, HIL_OPTICAL_FLOW, HIL_STATE_QUATERNION, HIL_RC_INPUTS_RAW; PX4 sends HIL_ACTUATOR_CONTROLS; start with `make px4_sitl none_iris`; SITL runs in lockstep, `PX4_SIM_SPEED_FACTOR` for faster-than-real-time — [PX4 Simulation](https://docs.px4.io/main/en/simulation/)
- HITL: normal firmware on real FC hardware, simulator provides sensor data (same MAVLink HIL messages, handled by mavlink_receiver.cpp) — [PX4 Simulation](https://docs.px4.io/main/en/simulation/)
- SIH: physics model inside the PX4 process over uORB; runs as SITL or on the FC itself (`SYS_HITL=2`, community supported); quad X stable, other airframes experimental; lockstep; `make px4_sitl_sih sihsim_quadx` — [PX4 SIH](https://docs.px4.io/main/en/sim_sih/)

### Inferences
- For plugging into his own C simulator, the user can implement Betaflight's 4 structs in ~100 lines of C (UDP sockets, ports 9002/9003/9004); to make it deterministic he needs to enable the commented-out `ENABLE_SIMULATOR_GYROPID_SYNC` path and rebuild (lockstep-ish). ArduPilot JSON is already lockstepped and documented, so it's the cleanest "reference" target to validate his physics against.
- Since he flies Betaflight, Betaflight SITL is the one that runs his actual PIDs/filters; but SITL gives "perfect" virtual gyro data — any realism (noise, vibration, aliasing, gyro LPF of the chip, DShot latency, motor response) must be modeled on the simulator side.

### Gaps
- Betaflight has no official HITL mode (feeding a real FC simulated gyro); I found no Betaflight HITL docs. INAV has HITL (below). Not verified whether Betaflight 2025.12/2026.x release notes changed SITL further beyond what is in master today.
- Exact RealFlight bridge program for Betaflight not researched (port 9001 "RF9" raw PWM link exists in code).

## 2. Renode (Antmicro): MCU emulation, peripherals, timing, co-simulation, drone firmware examples

### Takeaway
Renode is the most capable open emulator for running unmodified STM32 drone firmware: ArduPilot now ships a full Renode workflow (STM32 F1/F3/F4/F7/G4/H7/L4) with a lockstepped physics sidecar, and AM32 has an official Renode-based ESC simulator (ESCSim). ESP32 support in Renode is still partial (Xtensa ESP32/S3 groundwork); no ESP32-C3 platform found.

### Cited Findings
- Latest releases: Renode 1.17.1 (2026-11-23), 1.17.0 (2026-09-06), 1.16.1 (2026-02-16); Renode now targets .NET 10; Arch Linux package `renode-latest.pkg.tar.xz` is offered — [Renode CHANGELOG](https://github.com/renode/renode/blob/master/CHANGELOG.md), [Renode README](https://github.com/renode/renode)
- 1.17.x additions relevant here: LSM6DSO IMU model with gyro/accel interrupts; ESP32 RTC, SPI controller, Timer Group, USB Serial JTAG, ESP32-S3 external memory; Xtensa LX7 decoding "laying the groundwork for ESP32-S2 and ESP32-S3 support"; SPI and CAN analyzer panels with virtual-time timestamps; RESD (Renode Sensor Data) timestamps now nanosecond resolution; External Control API client library gained in-process transport, `renode_start/pause/set_quantum/run_script`, and optional override of host time functions so host programs see virtual time; SystemC integration for RISC-V; Native Interface examples "including lockstep co-simulation" — [Renode CHANGELOG](https://github.com/renode/renode/blob/master/CHANGELOG.md)
- Older changelog entries: ICM20948 tests on Renesas RA6M5, GD32 UART, "translation support for Espressif ESP32 chips", Xtensa architecture support — [Renode CHANGELOG](https://github.com/renode/renode/blob/master/CHANGELOG.md)
- Peripheral modelling: four levels — SVD auto-tags, manual tags, Python peripherals (simple logic), C# models (full logic); C# classes implement IPeripheral + IDoubleWordPeripheral etc.; Register Framework is preferred; `peakrdl-renode` generates C# from SystemRDL — [Renode peripheral modeling guide](https://renode.readthedocs.io/en/latest/advanced/writing-peripherals.html)
- HDL co-simulation with Verilator and other HDL simulators (DPI) — [Co-simulating your verilated model](https://renode.readthedocs.io/en/latest/tutorials/co-simulating-custom-hdl.html), [Co-simulating with an HDL simulator](https://renode.readthedocs.io/en/latest/advanced/co-simulating-with-an-hdl-simulator.html)
- **ArduPilot in Renode** (docs page, retrieved 2026-12-21): support is per-MCU family — STM32 F1, F3, F4, F7, G4, H7, L4; platform descriptions are generated at launch from each board's `hwdef.dat`; models for IMU, baro, compass, GPS, airspeed, rangefinder, battery, IOMCU, FRAM, dataflash, SD; UART/MAVLink, DroneCAN multicast, Ethernet on H7; USB exported via USB/IP on Linux; `--sigrok` logic analyser stream (MAVLink UART, first SPI bus, GPIOs) viewable in PulseView; GDB with `--reverse-debug` — [ArduPilot: Renode MCU Emulation](https://ardupilot.org/dev/docs/renode-emulation.html)
- Flight dynamics come from a physics sidecar `renode-physics` that reuses ArduPilot's SITL models and exchanges actuator and sensor state with Renode "over a localhost lockstep protocol"; commands e.g. `./waf configure --board KakuteF4 && ./waf copter` then `Tools/renode/run.py KakuteF4`; `build/sitl/tool/renode-physics --model quad --physics-port 9002` — [ArduPilot: Renode](https://ardupilot.org/dev/docs/renode-emulation.html)
- Limitations stated: STM32 only (no ESP32), "peripheral models are functional, not high-fidelity electrical or physical models", wall-clock paced by default (`--unthrottled` option), warns against flight testing/tuning with Renode — [ArduPilot: Renode](https://ardupilot.org/dev/docs/renode-emulation.html)
- An ArduPilot PR titled "fix bdshot ESC error rate with silent ESCs, add Renode bdshot tests" (#35229, by tridge) exists — i.e. bidirectional DShot is being tested in Renode — [PR #35229](https://github.com/ArduPilot/ardupilot/pull/35229) (title from search result only; page could not be fetched due to rate limit)
- Community ESP32-S3 Renode port by Sean Cross (xobs) — [renode-esp32s3](https://git.xobs.io/xobs/renode-esp32s3/src/commit/3e8d00a65fe759629fd70c5f19d7007bd2d474c7)

### Inferences
- Renode is the realistic path to run the *actual Betaflight .hex for his F405 board* (SpeedyBee F405 V5 is STM32F405) — the STM32F4 base platform exists and ArduPilot proves the approach. But nobody has published a Betaflight-on-Renode setup (search found none); he'd need a .repl for his board, a model for his gyro chip (likely ICM-42688-P/BMI270 — not in Renode; LSM6DSO and ICM20948 are), and a DShot-capture peripheral that hands motor commands to his C sim. The ArduPilot `Tools/renode` scripts and ESCSim are the best templates to copy.
- His C simulator can drive Renode via the External Control API client library (C) — including the in-process transport and virtual-time host override added in 1.17 — which is a natural fit for lockstep with his own physics loop.

### Gaps
- No ESP32-C3 (RISC-V) Renode platform found in changelog or search; Renode's RISC-V cores are generic, so a C3 platform would have to be built by hand (no Espressif peripheral models for C3 found).
- Renode's exact timing model (instructions-per-quantum / MIPS-based virtual time, not cycle-accurate) — docs page on Time Framework not read; changelog mentions quantum and `PerformanceInMips`.
- No public Betaflight-in-Renode project found.

## 3. QEMU: upstream STM32, xPack, Espressif fork (ESP32-C3)

### Takeaway
Upstream QEMU's STM32 support is too thin for flight firmware (no GPIO, I2C, DMA, USB); Espressif's QEMU fork runs ESP32-C3 ESP-IDF apps but lacks GP-SPI, I2C, RMT, LEDC, USB, Wi-Fi and the GPIO matrix — so it can't talk to an IMU or output DShot without custom work.

### Cited Findings
- Upstream QEMU STM32 machines: stm32vldiscovery (F100), netduino2 (F205), netduinoplus2 and olimex-stm32-h405 (F405), b-l475e-iot01a (L475); supported: Cortex-M3/M4F, ADC, EXTI, USART, SPI, SYSCFG, timers, minimal RCC; missing: DMA, GPIO, I2C, USB OTG, CAN, flash interface, watchdogs, RTC, etc. — [QEMU STM32 docs](https://qemu.readthedocs.io/en/master/system/arm/stm32.html)
- xPack/GNU MCU Eclipse QEMU (legacy Cortex-M board fork) is marked deprecated — [GNU MCU Eclipse QEMU](https://gnu-mcu-eclipse.github.io/qemu)
- Espressif QEMU supports ESP32, ESP32-S3, ESP32-C3. ESP32-C3 emulated: UART, interrupt matrix, GPIO strap, SPI flash/MMU/encryption, eFuse, RNG, GDMA, AES/SHA/RSA/HMAC/DS, SysTimer, Timer Groups, TWAI, OpenCores Ethernet (emulation-only), RGB framebuffer, DirectBoot. Not emulated on C3: LEDC, Wi-Fi, BT, USB, RMT, GP SPI, I2C, I2S, ULP, GPIO matrix/IOMUX. Espressif says QEMU isn't officially supported and `esp-develop` is force-pushed — [esp-toolchain-docs QEMU README](https://github.com/espressif/esp-toolchain-docs/blob/main/qemu/README.md)
- Zephyr also documents running Espressif targets on Espressif QEMU — [Zephyr: Using Espressif QEMU](https://docs.zephyrproject.org/latest/boards/espressif/common/qemu.html)

### Inferences
- For the ESP32-C3 FC, Espressif QEMU is good for boot/scheduler/logic tests and as a base to *add* his own models (QEMU device models in C — he already writes C), e.g. a fake GP-SPI + IMU and an RMT/LEDC model feeding DShot timings to his physics sim. That's substantial work.

### Gaps
- Didn't verify current xPack QEMU Arm release status in 2026 beyond the deprecation page. Didn't find community qemu_stm32 forks that model F4 DMA/I2C well enough for Betaflight.

## 4. ESC firmware emulation: AM32 (yes, officially), Bluejay/BLHeli_S (no)

### Takeaway
AM32 is now fully simulatable: it has an official native SITL target (`make AM32_SITL_CAN`) with a PWM-switching-level BLDC motor model, a DShot/bidirectional-DShot UDP wire protocol, and an official Renode backend (ESCSim). Nothing comparable exists for Bluejay (EFM8 8051 assembly) or closed BLHeli_32.

### Cited Findings
- AM32 supports STSPIN32F0, STM32F051, STM32G071, GD32E230, AT32F415, AT32F421, MCXA133; features DShot300/600, bidirectional DShot, KISS telemetry — [AM32 README](https://github.com/am32-firmware/AM32)
- AM32 repo contains `Mcu/SITL`: emulated MCU peripherals plus motor/battery physics (`sim/`); `make AM32_SITL_CAN` → native ELF; options for ASan/UBSan, gcov, MinGW cross build — [AM32 Mcu/SITL README](https://github.com/am32-firmware/AM32/tree/main/Mcu/SITL)
- **ESCSim** (am32-firmware/ESCSim): two backends — Renode (real hardware firmware on emulated MCU) and SITL (firmware compiled for host); motor controls and a virtual DHO804 scope; `escsim renode install`, `escsim generate VIMDRONES_L431`; downloads verified firmware from firmware.ardupilot.org, same cache as ArduPilot's Renode launcher; GPL-3.0 — [ESCSim README](https://github.com/am32-firmware/ESCSim)
- SITL architecture: firmware runs unmodified in one thread; a simulation thread advances time in fixed 500 ns physics steps and delivers emulated interrupts (BEMF comparator, commutation timer, 20 kHz loop, CAN RX) by suspending the firmware thread with a signal; emulated MCU follows the G431 target (TIM1 PWM, timers, comparator/EXTI blanking) — [ESCSim SITL README](https://github.com/am32-firmware/ESCSim/blob/main/SITL/README.md)
- Motor model (`Mcu/SITL/sim/motor.c`): trapezoidal back-EMF BLDC based on open-bldc-csim; per-phase currents, solved star-point voltage (physical floating-phase zero crossings), FET Rds_on, body-diode clamping, battery sag from internal resistance; comparator vs virtual neutral with configurable noise/hysteresis; GUI model builder from spec sheet (stator size e.g. 2216, poles, Kv, optional winding resistance) — [ESCSim SITL README](https://github.com/am32-firmware/ESCSim/blob/main/SITL/README.md)
- DShot input over UDP 57733: packet `u16 magic 0x4453; u8 type (0=PWM,1=DSHOT150,2=DSHOT300,3=DSHOT600,4=SERIAL19200,5=LINE_LEVEL); u8 len; u16 flags (bit0 idle-high for bidir); u16 data (pulse µs or full 16-bit DShot frame)`; decoded by unmodified `Src/dshot.c`, incl. CRC, arming, DShot commands, bidir auto-detect; bidir eRPM/EDT replies come back in the same format; state streaming on UDP 57734; DroneCAN over multicast UDP compatible with ArduPilot SITL; `--speedup X` (0 = free running) — [ESCSim SITL README](https://github.com/am32-firmware/ESCSim/blob/main/SITL/README.md)
- Unmodified configurators (am32.ca, Betaflight 4-way passthrough via an MSP stub FC, virtual USB serial via USB/IP) can talk to the simulated ESC; GUI runs 1–8 ESCs, ports +10 per ESC — [ESCSim SITL README](https://github.com/am32-firmware/ESCSim/blob/main/SITL/README.md)
- Demag bench, models at ~50 A full duty, load step into desync; scope shows phase currents, terminal voltages, BEMF — [AM32 Mcu/SITL README](https://github.com/am32-firmware/AM32/tree/main/Mcu/SITL); ESCSim PR "Bench-calibrated comparator front end, demag models and headless demag runners" by tridge — [ESCSim PR #9](https://github.com/am32-firmware/ESCSim/pull/9)
- Bluejay: fork of BLHeli_S 16.7, EFM8 BB21/BB51 (BB10 deprecated after 0.18.1), DShot300/600, bidir DShot + extended telemetry, PWM 24/48/96 kHz; README mentions no simulator — [Bluejay README](https://github.com/bird-sanctuary/bluejay); detailed flowchart docs — [bluejay-documentation](https://github.com/bird-sanctuary/bluejay-documentation)
- uCsim (SDCC's simulator, `s51` for 8051 family) is a generic MCS-51 simulator available on Arch — [ucsim man page (Arch)](https://man.archlinux.org/man/ucsim.1.en), [ucsim GitHub](https://www.github.com/danieldrotos/ucsim)

### Inferences
- The killer combo for the user: Betaflight SITL (or Betaflight-in-Renode) → his C sim → 4× AM32 SITL over the UDP DShot protocol, with bidir-DShot eRPM fed back to Betaflight's RPM filter. His physics sim would own rigid-body + props; AM32 SITL owns electrical motor dynamics at 500 ns. Note his physics would need to supply load torque to the AM32 motor model (check the state-port protocol/`example.json` for how external load is injected — not verified).
- Bluejay emulation would require writing EFM8-specific peripheral models (PCA, comparator, timers, crossbar) on top of uCsim or a new 8051 core — no existing project found. BLHeli_32 is closed-source and discontinued, so not emulatable meaningfully.

### Gaps
- Whether ESCSim/AM32 SITL accepts external load torque / shaft speed from an outside physics engine (for coupling with a quad model) not confirmed.
- uCsim's EFM8 peripheral coverage not verified (likely only classic 8051 timers/UART).

## 5. Verilator / cycle-accurate options; Wokwi and Velxio for ESP32-C3

### Takeaway
Wokwi is the most complete ready-made ESP32-C3 simulator (I2C, SPI, RMT, LEDC, timers, ADC, Wi-Fi) with a C/WASM custom-chip API — good for modelling an IMU and capturing motor output — but it's not cycle-accurate and CPU is throttled. Verilator is only useful if you have RTL (e.g. an open RISC-V core), via Renode co-simulation.

### Cited Findings
- Wokwi supports ESP32, S2, S3, C3, C5(beta), C6, C61, H2, S31(beta), P4(beta). On C3: GPIO w/ interrupts, IOMUX, UART, SPI, I2C (master only), RMT, LEDC, DMA, timers, watchdog, ADC, RNG, crypto, GDB debugging, Wi-Fi, USB Serial/JTAG (serial only); no PCNT on C3, no Bluetooth, no MCPWM — [Wokwi ESP32 guide](https://docs.wokwi.com/guides/esp32)
- Wokwi CPU capped at ~8 MHz by default (`cpuFrequency: "auto"`), affects instruction speed only, not peripheral timing — [Wokwi ESP32 guide](https://docs.wokwi.com/guides/esp32)
- Wokwi Custom Chips API (beta): C or any WASM language (Rust, AssemblyScript), experimental Verilog; APIs for GPIO, analog, time simulation, UART, I2C device, SPI device, attributes, framebuffer; VS Code extension and Wokwi CI exist — [Wokwi Chips API](https://docs.wokwi.com/chips-api/getting-started)
- Velxio: open-source (AGPLv3) browser simulator; ESP32-C3 boards (DevKit, XIAO C3, SuperMini) on a QEMU fork with RV32IMC; peripherals GPIO, UART, ADC, I2C, SPI, RMT, LEDC, Wi-Fi; analog circuits via ngspice-WASM; self-hostable with Docker; Espressif blog 31 Jul 2026 — [Espressif blog: Velxio](https://developer.espressif.com/blog/2026/07/velxio-browser-based-esp32-simulation/), [velxio repo](https://github.com/davidmonterocrespo24/velxio)
- Renode + Verilator co-simulation for HDL blocks — [Renode docs](https://renode.readthedocs.io/en/latest/tutorials/co-simulating-custom-hdl.html), [Antmicro blog](https://antmicro.com/blog/2021/06/advanced-co-simulation-with-renode-and-verilator)

### Inferences
- For his ESP32-C3 FC: Wokwi (VS Code/CLI) + a custom chip written in C that emulates his IMU over SPI/I2C and reads RMT/LEDC motor outputs, with that chip talking to his physics sim — is the fastest way to "real firmware vs simulated hardware". Velxio is the open-source alternative (QEMU-based, modifiable, has ngspice) — attractive because he can fork it. Neither is cycle-accurate; 8 MHz throttling means real-time 1–8 kHz loops won't run at real speed.
- True cycle accuracy for ESP32-C3 isn't available anywhere public; the closest is running an open RISC-V RTL core in Verilator, which wouldn't be the C3's peripherals.

### Gaps
- Whether a Wokwi custom chip can open sockets/IPC to an external process (needed to couple with his C sim) — not documented on pages read; Wokwi CI/automation scripting likely the route. Licensing/offline limits of Wokwi CLI not checked.

## 6. HITL: feeding a real FC simulated sensor data

### Takeaway
INAV and PX4 have real HITL (real FC board, sim sensors over MSP/MAVLink); Betaflight does not. Timing is the main limitation: MSP-based HITL runs at ~40–100 Hz, far below a racing gyro loop, so it's for navigation/logic, not for rate-PID realism.

### Cited Findings
- INAV-X-Plane-HITL: plugin connects to the FC over USB; replaces gyro, accel, baro, mag, GPS, pitot with X-Plane data; FC sends controls back; needs ≥50–100 FPS — [INAV-X-Plane-HITL](https://github.com/RomanLut/INAV-X-Plane-HITL)
- Protocol: single `MSP_SIMULATOR` command; behaviour unchanged unless `ARMING_FLAG(SIMULATOR_MODE)`; "INAV can handle 100 MSP commands per second"; update rate ≈ X-Plane FPS (40–100); plugin supports "Airplane" only — [INAV HITL development.md](https://github.com/RomanLut/INAV-X-Plane-HITL/blob/main/doc/development.md)
- Also usable with INAV SITL; alternative XITL plugin — [INAV SITL.md](https://github.com/iNavFlight/inav/blob/master/docs/SITL/SITL.md), [INAV-X-Plane-XITL](https://github.com/Scavanger/INAV-X-Plane-XITL)
- PX4 HITL: real FC, MAVLink HIL_* messages, motors blocked by MAV_MODE_FLAG_HIL_ENABLED; SIH can run physics on the FC itself (`SYS_HITL=2`) — [PX4 Simulation](https://docs.px4.io/main/en/simulation/), [PX4 SIH](https://docs.px4.io/main/en/sim_sih/)

### Inferences
- For a gyro-loop-rate HITL on Betaflight, the only realistic way is electrical: replace/emulate the gyro on the SPI bus (e.g. a microcontroller/FPGA pretending to be the IMU, fed by the sim) and capture DShot on the motor pads — a custom project. For his own ESP32-C3 FC he controls the firmware, so he can add an "MSP_SIMULATOR-like" UART/USB injection mode himself.

### Gaps
- No Betaflight HITL implementation found. No public "fake IMU over SPI" HITL rig for Betaflight found (not searched exhaustively).

## 7. Examples/repos where firmware runs in emulation against a drone physics model

### Takeaway
The strongest existing reference implementations are ArduPilot's Renode toolchain (real STM32 firmware + lockstep physics sidecar) and AM32's ESCSim (real ESC firmware + switching-level motor model); together they cover FC-in-emulator and ESC-in-emulator.

### Cited Findings
- ArduPilot `Tools/renode/` (run.py, launch.py, test_all.py, renode-physics, sigrok, CAN, USB/IP), CI workflow `.github/workflows/test_renode.yml`; the docs also mention a perf branch `pr-arudpilot-am32-perf` and `./build.sh --net` on .NET 10 — [ArduPilot: Renode](https://ardupilot.org/dev/docs/renode-emulation.html)
- ESCSim (Renode + SITL for AM32, calibration datasets from real hardware) — [ESCSim](https://github.com/am32-firmware/ESCSim)
- Betaflight SITL + Gazebo ArduCopterPlugin, MSP RC controller example (cs8425/msp-controller) — [Betaflight SITL README](https://github.com/betaflight/betaflight/blob/master/src/platform/SIMULATOR/target/SITL/README.md)
- Memfault blog series on Renode for Cortex-M and CI testing — [Intro to Renode](https://interrupt.memfault.com/blog/intro-to-renode), [Test automation with Renode](https://interrupt.memfault.com/blog/test-automation-renode)

### Inferences
- Suggested architecture for the user's C sim: (a) physics core in C with fixed step; (b) FC adapter: Betaflight SITL UDP structs (quick win) → later Renode with STM32F405 + gyro model via External Control API; (c) ESC adapter: 4× AM32 SITL via UDP DShot protocol (bidir eRPM back); (d) for his ESP32-C3 FC: Wokwi custom chip or a forked Velxio/Espressif QEMU with added SPI/RMT models. Lockstep everything off the physics clock.

### Gaps
- No academic papers retrieved in this pass. No published Betaflight-in-Renode or ESP32-C3-FC-in-emulator projects found.
