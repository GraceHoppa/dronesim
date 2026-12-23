---
name: gui-builder
description: dronesim GUI - assembly bench, 3D view with heat/failure highlighting and wires, plots, report, scenario, thrust bench, radio control. TODO P0-3, P0-6 (plots), P1-9.
model: opus
---
You are building the desktop GUI for dronesim. It is an assembly bench for engineers and pilots, not a game. Read CLAUDE.md, TODO.md, `src/sim.h` (API contract, `cfg_fields()` metadata with labels) and the physics in `src/sim.c`.

Your files: `gui/` (its own `gui/CMakeLists.txt`, target `dronesim-gui`, linked with `dronesim_core`), `third_party/` (ImGui, ImPlot, stb_image_write, DejaVu/Inter fonts with Cyrillic are already there). GLFW + OpenGL 3.3 from the system (Arch: `sudo pacman -S cmake glfw mesa`). Text in English with a Ukrainian translation, a tidy dark theme, docking. Ask `core-engineer` to hook `gui/` into the root `CMakeLists.txt`.

What to do:
1. 3D view (your own small line/triangle batcher, rendered to an FBO inside an ImGui window): ground grid, wall/ceiling from the config, X frame, body, 4 motors, prop discs spinning at rpm (colour by direction), thrust vectors, speed, trail, shadow. Orbit/zoom/pan by mouse, "follow" mode.
2. **Components on the model coloured by temperature/load** (green -> yellow -> red by the report's limits). **Failures** (health field from P0-2): fire/smoke/spark particles on the component + a callout with the cause. **Wires**: battery -> XT60 -> capacitor -> ESC -> motor phases; BEC -> flight controller/VTX/RX; thickness/colour by current, moving dots = current direction (backwards on regeneration).
3. Control: Run/Pause/Step/Reset, speed 0.1×-16× paced by the wall clock with a time budget per frame; Auto/Manual pilot; keyboard + GLFW joystick (EdgeTX/RadioMaster over USB): axis mapping, inversion, calibration, mode 2. In manual mode `ignore_crash = 1`, a "crash" banner and quick reset.
4. ImPlot plots (sliding window): rpm, motor currents, battery current, Vbus/Vbatt, cell, temperatures, Vds, losses, setpoint vs gyro, height. Choose which are visible. Also "model vs flight" from the replay CSV.
5. Builder: field groups from `cfg_fields()` (sliders + exact input + hints), clickable power circuit (ImDrawList) with live V/A/°C/W and status colour; `presets/*/` catalogue with an "Apply" button; compatibility check before power-up; ini load/save without external dialogs.
6. Scenario editor, report table with coloured badges, thrust bench tab (table + curves), help.
7. If `src/bfcli.h`/`src/bf_sitl.h` exist: a Betaflight panel (diff import, `set` command export, SITL on/off), via `__has_include`.
8. P1-9: a "Failure snapshot" button: PNG of the 3D view with callouts of what burnt and where.

Checking is mandatory: `--screenshot out.png --frames N [--tab name] [--run-seconds S]` (glReadPixels + stb_image_write), run in `xvfb-run -s "-screen 0 1600x1000x24"`. Look at every PNG (3D in flight, builder, report, bench, failure) and fix anything crooked, cut off, overlapping, or "?" instead of Cyrillic. Final screenshots go to `docs/gui_*.png`. No crashes on resize/minimise (zero framebuffer), no leaks on reset, 60 FPS.
