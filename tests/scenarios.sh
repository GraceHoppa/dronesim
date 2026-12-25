#!/bin/sh
# The 20 "what if" scenarios of TODO P0-4: a build, what is swapped, what should happen, what the simulator says.
# The expectations were written and committed before the first run. A scenario that disagrees is listed as
# "differs" with the likely reason and doesn't fail the run; one that agreed and stops agreeing does.
# usage: tests/scenarios.sh path/to/dronesim
bin=$(realpath "$1"); root=$(cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d); trap 'rm -r "$tmp"' EXIT; bad=0; yes=0; no=0; list=; queue=

k5=klaudewerk.ini; w65=presets/builds/65mm-1s-air65.ini

# fly name build "key = value lines" [own flight]; without one the build flies the common hard flight
hard=$(echo 'wall_x = 0'; echo 'duration = 62'; echo 'event = 0 goto 0 0 3'
       i=0; while [ $i -lt 20 ]; do t=$((2 + i * 3)); echo "event = $t stick 0.7 0 0 0 1"; echo "event = $t.7 goto 0 0 3"; i=$((i + 1)); done)
fly() {
    { grep -v '^event' "$root/$2"; echo "$3"; echo "${4:-$hard}"; } > "$tmp/$1.ini"
    queue="$queue $1"
}
# fly everything queued, four at a time
takeoff() {
    printf '%s\n' $queue | xargs -P4 -I{} sh -c '"$1" "$2/$3.ini" --out "$2/$3.csv" > "$2/$3.txt" 2>&1 || touch "$2/$3.err"' _ "$bin" "$tmp" {} || bad=1
    for n in $queue; do
    set -- $n
    [ -e "$tmp/$1.err" ] && { echo "FAIL $1: the simulator failed"; bad=1; }
    if grep -qE 'unknown key|can.t read|too many' "$tmp/$1.txt"; then echo "FAIL $1: bad config"; bad=1; fi
    if grep -qiE 'nan|inf' "$tmp/$1.csv"; then echo "FAIL $1: nan or inf in the log"; bad=1; fi
    done
}

# readers of a report
has()   { grep -qE "$2" "$tmp/$1.txt"; }
val()   { grep -E "$2" "$tmp/$1.txt" | head -1 | sed -E "s/.*$2[^0-9-]*(-?[0-9.]+).*/\1/"; }
row()   { grep -E "^  $2" "$tmp/$1.txt" | head -1 | sed -E 's/^  .{55}[^0-9-]*(-?[0-9.]+).*/\1/'; }
is()    { awk "BEGIN{exit !($*)}"; }
col()   { awk -F, -v n="$2" 'NR==1{for(i=1;i<=NF;i++)if($i==n)c=i;next}{if(m==""||$c>m)m=$c}END{print m}' "$tmp/$1.csv"; }

# result number ok(0/1) "build + swap" "expected" "simulator says" "reason if it differs" known(agrees|differs)
result() {
    if [ "$2" = 0 ]; then v=agrees; yes=$((yes + 1)); else v=differs; no=$((no + 1)); fi
    printf '%2s %-7s %s\n      expected: %s\n      says:     %s\n' "$1" "$v" "$3" "$4" "$5"
    if [ $v = differs ]; then
        printf '      why:      %s\n' "$6"; list="$list $1"
        if [ "$7" = agrees ]; then echo "FAIL $1: agreed before"; bad=1; fi
    elif [ "$7" = differs ]; then echo "      note: this one used to differ, update the table"; fi
}

# ── the flights: build and what is swapped ──
fly s1 $w65 'cells = 6'
fly s2 $k5 'cells = 1' 'duration = 5
event = 0 goto 0 0 1'
fly s3 $k5 'esc_fet_v = 30' 'wall_x = 0
duration = 6
event = 0 goto 0 0 3
event = 2 stick 1 0 0 0 1
event = 3 stick 1 0 0 0 0
event = 4 goto 0 0 3'
fly s4 $k5 'cells = 4' 'duration = 5
event = 0 goto 0 0 1'
fly s5 $k5 'kv = 2750
rm_mohm = 35
i0 = 2'
fly s6 $k5 'prop_d_in = 7
prop_j = 2.1e-5
arm = 0.15'
fly s7 $k5 'cap_mah = 450
r0_mohm = 10.7
r1_mohm = 6.7
batt_mass_g = 80
mass = 0.575'
fly s8 $k5 'cap_uf = 1
cap_esr_mohm = 1000'
fly s9ref $k5 ''
fly s9 $k5 'lead_len_m = 0.3
lead_mohm_per_m = 21'
fly s10 $k5 't_amb = -10'
calm='wall_x = 0
duration = 8
event = 0 goto 0 0 2'
fly ref $k5 '' "$calm"
fly s11 $k5 'imb_gmm = 3' "$calm"
fly s12 $k5 'rpm_harm = 0' "$calm"
fly s13 $k5 'dshot = 300
pid_denom = 1' "$calm"
fly s14 $k5 'rx_hz = 500' "$calm"
fly s15 $k5 'pilot_vmax_down = 8' 'wall_x = 0
duration = 16
event = 0 goto 0 0 40
event = 7 goto 0 0 3'
fly s16 $k5 'wind = 0 0 0
turb = 0' 'wall_x = 5
duration = 10
event = 0 goto 4.75 0 2'
fly s17 $k5 'turb = 0' 'wall_x = 0
ceil_z = 3
duration = 10
event = 0 goto 0 0 2.9'
fly s18 $k5 '' 'wall_x = 0
duration = 9
event = 0 goto 0 0 10
event = 5 stick 0.55 1 0 0 0.05
event = 5.55 goto 0 0 10'
fly s19 $k5 'soc0 = 0.04'
fly s20 $k5 'I = 160 168 160' "$calm"
# one punch-out only: the long hard flight would empty this pack and prove nothing
fly s19 $k5 'soc0 = 0.04' 'wall_x = 0
duration = 5
event = 0 goto 0 0 3
event = 2 stick 0.7 0 0 0 1
event = 2.7 goto 0 0 3'
takeoff

# ── the table: expected against what the reports say ──
# 1
t=$(grep -E 'ESC .*FAILED' "$tmp/s1.txt" | head -1 | awk '{print $1}')
[ -n "$t" ] && is "$t < 0.05"; r=$?
result 1 $r '65 mm whoop + 6S' 'ESC burns within milliseconds' "ESC failed at ${t:-never} s" '' agrees

# 2
h=$(val s2 'Max height'); i=$(val s2 'instant: up to')
is "$h < 0.3 && $i < 5"; r=$?
result 2 $r '5 inch + 1S' "doesn't take off, tiny current" "max height $h m, battery current up to $i A" \
    "the script's pilot holds full throttle: about 12 A steady (111 A for ms at spool-up), small next to 6S but over the 5 A asked here" differs

# 3
t=$(grep -E 'ESC .*FAILED' "$tmp/s3.txt" | head -1 | awk '{print $1}')
[ -n "$t" ] && is "$t >= 2.9 && $t < 3.2"; r=$?
result 3 $r '5 inch 6S + 30 V FETs (a 4S ESC), full throttle then a cut at 3 s' 'breakdown on the first throttle cut' \
    "$(grep -E 'ESC .*(FAILED|degraded)' "$tmp/s3.txt" | head -1 | sed 's/^ *//' | grep . || echo 'ESC unharmed')" \
    "known: 39 V against a ~39 V breakdown, and 5 nH of loop inductance holds too little energy to burn a FET" differs

# 4
"$bin" "$tmp/s4.ini" --bench > "$tmp/s4.txt" || bad=1
h=$(val s4 'Hover:'); is "$h > 50"; r=$?
result 4 $r '5 inch, 1950Kv motors on 4S' 'sluggish, hover above 50% throttle' "hover at $h% throttle" \
    "wrong expectation: at 680 g a 1950Kv 5 inch has thrust to spare even on 4S" differs

# 5
c=$(row s5 'phase current, 0.1 s')
has s5 'phase current.*OVERLOAD|ESC [^:]*: (FAILED|degraded), (MOSFET|overheat)|MOSFET temperature.*OVERLOAD'; r=$?
result 5 $r '5 inch 6S + 2750Kv motors (35 mOhm, estimate), punch-outs' 'ESC overload on a punch-out' "phase current $c A against a 65 A burst rating" '' agrees

# 6
c=$(row s6 'winding temperature')
has s6 'winding temperature.*(WARNING|OVERLOAD)|motors? [^:]*: (FAILED|degraded)'; r=$?
result 6 $r '5 inch motors + 7 inch props, a minute of punch-outs' 'motors overheat' "winding $c °C" '' agrees

# 7
has s7 'lowest cell voltage.*OVERLOAD' && has s7 'burst current.*OVERLOAD'; r=$?
result 7 $r '5 inch + 6S 450 mAh' 'sag below 3.0 V a cell, C overload' \
    "lowest cell $(row s7 'lowest cell voltage') V, $(row s7 'burst current') C" '' agrees

# 8
v=$(row s8 'highest bus voltage'); is "$v > 40"; r=$?
result 8 $r '5 inch 6S without a capacitor' 'bus spikes above 40 V' "highest bus voltage $v V" \
    "not modelled: PWM is averaged, so a missing capacitor gives no spikes (TODO P1-4)" differs

# 9
p0=$(val s9ref 'leads\+XT60:'); p=$(val s9 'leads\+XT60:'); v0=$(row s9ref 'highest bus voltage'); v=$(row s9 'highest bus voltage')
is "$p > 2 * $p0 && $v > $v0"; r=$?
result 9 $r '5 inch + 30 cm of AWG18 to the battery' 'more loss and higher spikes than stock' "lead loss $p0 -> $p W, bus peak $v0 -> $v V" '' agrees

# 10
a=$(row s9ref 'lowest cell voltage'); b=$(row s10 'lowest cell voltage'); is "$b < $a - 0.05"; r=$?
result 10 $r '5 inch at -10 °C' 'battery resistance up, more sag' "lowest cell $a V at 10 °C, $b V at -10 °C" \
    "not modelled: battery resistance doesn't depend on temperature" differs

# 11
a=$(val ref 'sensor\): raw'); b=$(val s11 'sensor\): raw'); is "$b > 3 * $a"; r=$?
result 11 $r '5 inch + bent props (3 g·mm)' 'much more gyro noise' "raw gyro noise $a -> $b °/s RMS" \
    "report bug: 'raw noise' is gyro minus the true rate, which already holds the shake, so imbalance cancels out" differs

# 12
a=$(val ref 'PID output\):'); b=$(val s12 'PID output\):'); is "$b > 1.3 * $a"; r=$?
result 12 $r '5 inch, RPM filter off' 'more noise reaches the motors' "motor jitter $a -> $b % RMS" '' agrees

# 13
has s13 'DShot: frame share.*OVERLOAD'; r=$?
result 13 $r '5 inch, DShot300 with an 8 kHz PID loop' "the frame doesn't fit the loop" "frame takes $(row s13 'DShot: frame share')% of the period" '' agrees

# 14
u=$(row ref 'CRSF UART'); a=$(val ref 'stick to motor delay: ~'); b=$(val s14 'stick to motor delay: ~')
is "$u < 20 && $a - $b >= 2"; r=$?
result 14 $r '5 inch, CRSF at 150 Hz (against 500 Hz)' 'the UART has room; a stick waits for the next packet, ms more than at 500 Hz' \
    "UART $u% busy, delay $a ms at 150 Hz, $b ms at 500 Hz" \
    "the report's delay counts sending a packet and the PID wait, not the wait for the next packet" differs

# 15
v=$(val s15 'vortex ring: thrust -'); is "$v >= 10"; r=$?
result 15 $r '5 inch, coming down at 8 m/s' 'vortex ring: thrust lost' "thrust down $v% at worst" '' agrees

# 16
w=$(val s16 'wall: pulls up to'); is "$w >= 0.02"; r=$?
result 16 $r '5 inch hovering, prop tips 10 cm from a wall' 'the wall pulls the quad towards it' "pull up to $w N" '' agrees

# 17
c=$(val s17 'ceiling: up to x'); is "$c >= 1.05"; r=$?
result 17 $r '5 inch just under a ceiling' 'the ceiling adds thrust' "thrust up to x$c" '' agrees

# 18
p=$(col s18 p); ! has s18 CRASH && is "$p > 500"; r=$?
result 18 $r '5 inch, roll flip at 5% throttle' 'airmode holds control, the flip completes' \
    "roll rate up to $p °/s, $(has s18 CRASH && echo crashed || echo 'no crash')" '' agrees

# 19
v=$(row s19 'lowest cell voltage'); is "$v < 3.3"; r=$?
result 19 $r '5 inch, pack at 3.5 V a cell, a punch-out' 'sags below the 3.3 V warning' "lowest cell $v V" '' agrees

# 20
a=$(val ref 'PID output\):'); b=$(val s20 'PID output\):'); ! has s20 CRASH && is "$b < 1.3 * $a"; r=$?
result 20 $r '5 inch, I term doubled' "still flies, hover isn't noisier (I alone doesn't oscillate)" "motor jitter $a -> $b % RMS, $(has s20 CRASH && echo crashed || echo 'no crash')" '' agrees

printf '\n%s agree, %s differ:%s\n' $yes $no "$list"
exit $bad
