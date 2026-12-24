#!/bin/sh
# Failure model checks: klaudewerk.ini with other parts must break (or not) for the expected reason.
# usage: tests/failures.sh path/to/dronesim
bin=$(realpath "$1"); base=$(cd "$(dirname "$0")/.." && pwd)/klaudewerk.ini
tmp=$(mktemp -d); trap 'rm -r "$tmp"' EXIT; bad=0

# fly name "key = value lines": a repeated key overrides the preset
fly() {
    { grep -v '^event' "$base"; echo "$2"; } > "$tmp/$1.ini"
    "$bin" "$tmp/$1.ini" --out "$tmp/$1.csv" > "$tmp/$1.txt" 2>&1 || bad=1
    if grep -qiE 'nan|inf' "$tmp/$1.csv"; then echo "FAIL $1: nan or inf in the log"; bad=1; fi
}
want()  { if grep -qE "$2" "$tmp/$1.txt"; then echo "ok   $1: $3"; else echo "FAIL $1: $3"; bad=1; fi; }
never() { if grep -qE "$2" "$tmp/$1.txt"; then echo "FAIL $1: $3"; bad=1; else echo "ok   $1: $3"; fi; }

# full throttle for a second, then a hard cut: the biggest Vds spikes
punch='duration = 5
wall_x = 0
event = 0 goto 0 0 3
event = 2 stick 1 0 0 0 1
event = 3 stick 1 0 0 0 0
event = 4 goto 0 0 3'

# 65 mm 1S whoop: every number is an estimate for the class, not one real quad
whoop='mass = 0.036
arm = 0.0375
leg_h = 0.012
rotor_z = 0.005
Ixx = 1e-5
Iyy = 1e-5
Izz = 1.8e-5
cda_xy = 0.0015
cda_z = 0.004
rotor_drag_k = 1e-6
rot_damp = 1e-7
cap_uf = 100
cap_esr_mohm = 10
cap_v_rating = 10
esc_rds_mohm = 10
esc_qg_nc = 8
esc_vgs = 4.5
esc_cont_a = 5
esc_burst_a = 6
esc_heat_cap = 0.3
esc_rth_still = 60
esc_rth_flow = 20
esc_fet_v = 20
esc_fet_rth = 5
esc_fet_ias = 10
kv = 25000
rm_mohm = 250
lm_uh = 8
i0 = 0.3
i0_v = 4
motor_heat_cap = 0.6
motor_rth_still = 80
motor_rth_spin = 25
motor_imax = 5
poles = 12
prop_d_in = 1.22
cp0 = 0.09
prop_j = 6e-9
imb_gmm = 0.005
wind = 0 0 0
turb = 0
wall_x = 0
duration = 5
event = 0 goto 0 0 1'

fly 6s_healthy "$punch"
never 6s_healthy 'degraded|FAILED' 'nothing breaks on the stock build'

fly 1s_quad_1s "$whoop
cells = 1
cap_mah = 300
r0_mohm = 20
batt_mass_g = 8"
never 1s_quad_1s 'degraded|FAILED|CRASH' 'the whoop flies on 1S'

fly 1s_quad_6s "$whoop"
want 1s_quad_6s '^ +0\.00.* ESC [1-4]: FAILED, 20 V MOSFET shorted: avalanche, 25.2 V bus' '6S shorts 20 V MOSFETs within 10 ms'

fly 40v_fets_8s "cells = 8
$punch"
want 40v_fets_8s 'ESC [1-4]: degraded, Vds spikes' 'spikes reach avalanche on the throttle cut'
# Not a FAILED: 5 nH of loop inductance holds too little energy to burn the FET. See P0-2 in TODO.md.

fly hot_fets 'esc_rds_mohm = 12
esc_heat_cap = 0.1
esc_rth_flow = 18
wall_x = 0
duration = 9
event = 0 goto 0 0 3
event = 2 stick 3 0 0 0 1
event = 5 goto 0 0 3'
want hot_fets 'ESC [1-4]: FAILED, MOSFET shorted: overheated' '12 mOhm FETs without copper to cool them: thermal breakdown'
want hot_fets 'CRASH' 'the quad falls after that'
exit $bad
