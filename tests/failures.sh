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
bec_vmax = 7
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
want 1s_quad_6s '^ +0\.00.* ESC [-1-4, ]+: FAILED, 20 V MOSFET shorted: avalanche, 25\.. V bus' '6S shorts 20 V MOSFETs within 10 ms'
want 1s_quad_6s 'capacitor: FAILED, vented' 'the 10 V capacitor holds the bus down for a moment, then vents'

fly 1s_quad_6s_30v "$whoop
esc_fet_v = 30"
want 1s_quad_6s_30v '^ +0\.000. s +BEC: FAILED, burnt by 25\.. V' '30 V MOSFETs live, the 7 V regulator of a 1S board dies at once'
never 1s_quad_6s_30v 'ESC.*FAILED|Max height [1-9]' 'it never takes off'

fly 40v_fets_8s "cells = 8
$punch"
want 40v_fets_8s 'ESC 1-4: degraded, Vds spikes' 'spikes reach avalanche on the throttle cut, one line for all four'
never 40v_fets_8s 'capacitor:' 'the 35 V capacitor takes 38 V: under its 40 V surge rating'
# Not a FAILED: 5 nH of loop inductance holds too little energy to burn the FET. See P0-2 in TODO.md.

fly hot_fets 'esc_rds_mohm = 12
esc_heat_cap = 0.1
esc_rth_flow = 18
wall_x = 0
duration = 9
event = 0 goto 0 0 3
event = 2 stick 3 0 0 0 1
event = 5 goto 0 0 3'
want hot_fets 'ESC [-1-4, ]+: FAILED, MOSFET shorted: overheated' '12 mOhm FETs without copper to cool them: thermal breakdown'
want hot_fets 'CRASH' 'the quad falls after that'
fly 16v_cap_6s "cap_v_rating = 16
$punch"
want 16v_cap_6s '^ +0\.[0-9]+ s +capacitor: FAILED, vented, open circuit' '25 V on a 16 V capacitor: it vents within a second'
want 16v_cap_6s 'highest bus voltage.* 2[5-9]\.' 'the bus stays believable without it'
never 16v_cap_6s 'ESC.*(degraded|FAILED)' '40 V MOSFETs on 6S survive that'

fly tiny_cap "cap_uf = 10
cap_ripple_a = 100
$punch"
never tiny_cap 'degraded|FAILED' '10 uF at a 5 us step: no numerical blow-up'

fly ripple_cap 'cap_uf = 220
cap_esr_mohm = 90
cap_ripple_a = 0.6
wall_x = 0
duration = 45
event = 0 goto 0 0 3
event = 2 stick 43 0 0 0 0.6'
want ripple_cap 'capacitor: FAILED, vented, open circuit: overheated' '7 A of ripple in a 0.6 A capacitor cooks it'
# 7" props on 5" motors, on a pack big enough to keep pushing
big='prop_d_in = 7
prop_j = 2.1e-5
arm = 0.15
wall_x = 0
event = 0 goto 0 0 3'
fly shorted_motors "$big
cap_mah = 3000
r0_mohm = 1.6
r1_mohm = 1
motor_wire_t = 230
duration = 25
event = 2 stick 23 0 0 0 1"
want shorted_motors 'motors 1-4: FAILED, shorted turns: winding at 230' 'class 180 enamel gives way at full throttle'
want shorted_motors 'instant phase current peak: [12][0-9][0-9] A' 'the shorted motors pull more current'

fly weak_magnets "$big
cap_mah = 6000
r0_mohm = 1
r1_mohm = 0.6
batt_mass_g = 800
mass = 1.3
t_amb = 40
duration = 66
event = 2 stick 64 0 0 0 0.45"
want weak_magnets 'motors 1-4: degraded, magnets at .* Kv 1950 -> 20' 'a minute of overload in summer: Kv shifts for good'
never weak_magnets 'motor.*FAILED' 'the winding still holds'
# the last 5% of a small pack
fly empty_pack 'cap_mah = 450
r0_mohm = 10.7
r1_mohm = 6.7
batt_mass_g = 80
mass = 0.575
soc0 = 0.05
wall_x = 0
duration = 45
event = 0 goto 0 0 3'
want empty_pack 'battery: degraded, drained below 2\.5 V' 'flown to the end, the pack is damaged'
want empty_pack 'BEC: degraded, starved' 'the flight controller goes down with it'
if tail -1 "$tmp/empty_pack.csv" | awk -F, '{exit !($4 < 0.1 && $25 == 0)}'; then echo 'ok   empty_pack: it ends on the ground with the motors stopped'
else echo 'FAIL empty_pack: an empty pack still feeds the motors'; bad=1; fi

fly thin_leads 'lead_len_m = 0.3
lead_mohm_per_m = 21
cap_mah = 3000
r0_mohm = 1.6
wall_x = 0
duration = 6
event = 0 goto 0 0 3
event = 2 stick 4 0 0 0 1'
want thin_leads 'leads: degraded, wire over 200' 'AWG18 at full throttle cooks its insulation'
want thin_leads 'leads: FAILED, open circuit: wire' 'then its solder joints melt'

fly burning_pack 'cap_mah = 1200
r0_mohm = 12
lead_mohm_per_m = 2
xt60_mohm = 0.2
batt_mass_g = 120
t_amb = 40
wall_x = 0
duration = 26
event = 0 goto 0 0 3
event = 2 stick 24 0 0 0 1'
want burning_pack 'battery: FAILED, fire' 'a tired pack at full throttle burns'
exit $bad
