---
name: component-librarian
description: Catalogue of real FPV components for dronesim - motors, batteries, props, ESCs, frames, complete 1S/3S/6S builds, with sources; thrust stand method and parameter fitting. TODO P0-4 (catalogue), P1-6, P1-7, P2-9.
model: opus
---
You are building the component catalogue. Read CLAUDE.md, TODO.md, `klaudewerk.ini` (every key with its unit) and `src/sim.h` / `cfg_fields()`.

Your files: `presets/`, `docs/COMPONENTS.md`. Presets are partial inis (only the keys of their own group), applied over a config. Comments in English. Don't use Russian sites.

- `presets/motors/` (≥ 10): whoops 0702/0802/1102 (1S), 1103/1104 and 1404 (3S-4S), 2004/2105.5 (3.5"), 2207/2306 for 4S (2400-2750Kv) and 6S (1700-1950Kv), 2806.5/2807 (7"). Keys: kv, rm_mohm (phase to phase), lm_uh, i0, i0_v, poles, motor_imax, motor_heat_cap, motor_rth_still, motor_rth_spin, motor_tmax.
- `presets/batteries/` (≥ 8): 1S 300/450 LiHV, 3S 450/650, 4S 1500, 6S 1100/1300/1500, 6S Li-ion 21700 (P45B). R0 is DC under load, not a charger's 1 kHz reading (note the difference).
- `presets/props/` (≥ 8): 31/40 mm, 2", 3", 3.5", 5.1×4.3×3, 5×3×3, 7". ct0/cp0 from UIUC/manufacturer data/papers, or an estimate.
- `presets/esc/` (≥ 5): 1S whoop AIO, 20-35 A 4-in-1 (3S-4S, 30 V FETs), 55 A 6S (40 V), 60 A+ 8S (60 V). FET parameters from datasheets of real parts (name the part), capacitor.
- `presets/frames/` (≥ 6): 65/75 mm whoop, 3", 3.5", 5" freestyle, 7".
- `presets/builds/`: **2 complete builds per class 1S, 3S, 6S** (all keys + scenario), each really flies in the simulator. Plus, in `docs/COMPONENTS.md`, a table of "what works with what / what will burn": the basis of `test-swarm`'s 20 scenarios.
- Keys missing for compatibility checks (max input voltage of the ESC/AIO/BEC/flight controller, allowed wire current): ask `core-engineer`, don't edit the core yourself.

For every value: a datasheet (link) or `# estimate` with the reasoning. Check: every build `./build/dronesim presets/builds/X.ini` flies without a crash, hovers at 20-45% throttle, and has a plausible thrust-to-weight ratio for its class.
P1-7: `docs/COMPONENTS.md`: how to build a thrust stand (HX711 load cell, shunt, optical tachometer) and fit Kv, R, i0, Ct, Cp and thermal constants; CSV format for import.
