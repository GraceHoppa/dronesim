#!/bin/sh
# The 20 "what if" scenarios of TODO P0-4: a build, what is swapped, what should happen, what the simulator says.
# The expectations were written and committed before the first run. A scenario that disagrees is listed as
# "differs" with the likely reason and doesn't fail the run; one that agreed and stops agreeing does.
# usage: tests/scenarios.sh path/to/dronesim
bin=$(realpath "$1"); root=$(cd "$(dirname "$0")/.." && pwd)
tmp=$(mktemp -d); trap 'rm -r "$tmp"' EXIT; bad=0; yes=0; no=0; list=

k5=klaudewerk.ini; w65=presets/builds/65mm-1s-air65.ini

# fly name build "key = value lines" [own flight]; without one the build flies the common hard flight
hard=$(echo 'wall_x = 0'; echo 'duration = 62'; echo 'event = 0 goto 0 0 3'
       i=0; while [ $i -lt 20 ]; do t=$((2 + i * 3)); echo "event = $t stick 0.7 0 0 0 1"; echo "event = $t.7 goto 0 0 3"; i=$((i + 1)); done)
fly() {
    { grep -v '^event' "$root/$2"; echo "$3"; echo "${4:-$hard}"; } > "$tmp/$1.ini"
    "$bin" "$tmp/$1.ini" --out "$tmp/$1.csv" > "$tmp/$1.txt" 2>&1 || bad=1
    if grep -qE 'unknown key|can.t read|too many' "$tmp/$1.txt"; then echo "FAIL $1: bad config"; bad=1; fi
    if grep -qiE 'nan|inf' "$tmp/$1.csv"; then echo "FAIL $1: nan or inf in the log"; bad=1; fi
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

# 1
fly s1 $w65 'cells = 6'
t=$(grep -E 'ESC .*FAILED' "$tmp/s1.txt" | head -1 | awk '{print $1}')
[ -n "$t" ] && is "$t < 0.05"; r=$?
result 1 $r '65 mm whoop + 6S' 'ESC burns within milliseconds' "ESC failed at ${t:-never} s" "${why1:-}" "${known1:-}"

# 2
fly s2 $k5 'cells = 1' 'duration = 5
event = 0 goto 0 0 1'
h=$(val s2 'Max height'); i=$(val s2 'instant: up to')
is "$h < 0.3 && $i < 5"; r=$?
result 2 $r '5 inch + 1S' "doesn't take off, tiny current" "max height $h m, battery current up to $i A" "${why2:-}" "${known2:-}"

# 3
fly s3 $k5 'esc_fet_v = 30' 'wall_x = 0
duration = 6
event = 0 goto 0 0 3
event = 2 stick 1 0 0 0 1
event = 3 stick 1 0 0 0 0
event = 4 goto 0 0 3'
t=$(grep -E 'ESC .*FAILED' "$tmp/s3.txt" | head -1 | awk '{print $1}')
[ -n "$t" ] && is "$t >= 2.9 && $t < 3.2"; r=$?
result 3 $r '5 inch 6S + 30 V FETs (a 4S ESC), full throttle then a cut at 3 s' 'breakdown on the first throttle cut' \
    "$(grep -E 'ESC .*(FAILED|degraded)' "$tmp/s3.txt" | head -1 | sed 's/^ *//' | grep . || echo 'ESC unharmed')" "${why3:-}" "${known3:-}"

# 4
fly s4 $k5 'cells = 4' 'duration = 5
event = 0 goto 0 0 1'
"$bin" "$tmp/s4.ini" --bench > "$tmp/s4.txt"
h=$(val s4 'Hover:'); is "$h > 50"; r=$?
result 4 $r '5 inch, 1950Kv motors on 4S' 'sluggish, hover above 50% throttle' "hover at $h% throttle" "${why4:-}" "${known4:-}"

# 5
fly s5 $k5 'kv = 2750
rm_mohm = 35
i0 = 2'
c=$(row s5 'phase current, 0.1 s')
has s5 'phase current.*OVERLOAD|ESC [^:]*: (FAILED|degraded), (MOSFET|overheat)|MOSFET temperature.*OVERLOAD'; r=$?
result 5 $r '5 inch 6S + 2750Kv motors (35 mOhm, estimate), punch-outs' 'ESC overload on a punch-out' "phase current $c A against a 65 A burst rating" "${why5:-}" "${known5:-}"

# 6
fly s6 $k5 'prop_d_in = 7
prop_j = 2.1e-5
arm = 0.15'
c=$(row s6 'winding temperature')
has s6 'winding temperature.*(WARNING|OVERLOAD)|motors? [^:]*: (FAILED|degraded)'; r=$?
result 6 $r '5 inch motors + 7 inch props, a minute of punch-outs' 'motors overheat' "winding $c °C" "${why6:-}" "${known6:-}"

# 7
fly s7 $k5 'cap_mah = 450
r0_mohm = 10.7
r1_mohm = 6.7
batt_mass_g = 80
mass = 0.575'
has s7 'lowest cell voltage.*OVERLOAD' && has s7 'burst current.*OVERLOAD'; r=$?
result 7 $r '5 inch + 6S 450 mAh' 'sag below 3.0 V a cell, C overload' \
    "lowest cell $(row s7 'lowest cell voltage') V, $(row s7 'burst current') C" "${why7:-}" "${known7:-}"

# 8
fly s8 $k5 'cap_uf = 1
cap_esr_mohm = 1000'
v=$(row s8 'highest bus voltage'); is "$v > 40"; r=$?
result 8 $r '5 inch 6S without a capacitor' 'bus spikes above 40 V' "highest bus voltage $v V" "${why8:-}" "${known8:-}"

# 9
fly s9ref $k5 ''
fly s9 $k5 'lead_len_m = 0.3
lead_mohm_per_m = 21'
p0=$(val s9ref 'leads\+XT60:'); p=$(val s9 'leads\+XT60:'); v0=$(row s9ref 'highest bus voltage'); v=$(row s9 'highest bus voltage')
is "$p > 2 * $p0 && $v > $v0"; r=$?
result 9 $r '5 inch + 30 cm of AWG18 to the battery' 'more loss and higher spikes than stock' "lead loss $p0 -> $p W, bus peak $v0 -> $v V" "${why9:-}" "${known9:-}"

# 10
fly s10 $k5 't_amb = -10'
a=$(row s9ref 'lowest cell voltage'); b=$(row s10 'lowest cell voltage'); is "$b < $a - 0.05"; r=$?
result 10 $r '5 inch at -10 °C' 'battery resistance up, more sag' "lowest cell $a V at 10 °C, $b V at -10 °C" "${why10:-}" "${known10:-}"

calm='wall_x = 0
duration = 8
event = 0 goto 0 0 2'
fly ref $k5 '' "$calm"
# 11
fly s11 $k5 'imb_gmm = 3' "$calm"
a=$(val ref 'sensor\): raw'); b=$(val s11 'sensor\): raw'); is "$b > 3 * $a"; r=$?
result 11 $r '5 inch + bent props (3 g·mm)' 'much more gyro noise' "raw gyro noise $a -> $b °/s RMS" "${why11:-}" "${known11:-}"

# 12
fly s12 $k5 'rpm_harm = 0' "$calm"
a=$(val ref 'PID output\):'); b=$(val s12 'PID output\):'); is "$b > 1.3 * $a"; r=$?
result 12 $r '5 inch, RPM filter off' 'more noise reaches the motors' "motor jitter $a -> $b % RMS" "${why12:-}" "${known12:-}"

# 13
fly s13 $k5 'dshot = 300
pid_denom = 1' "$calm"
has s13 'DShot: frame share.*OVERLOAD'; r=$?
result 13 $r '5 inch, DShot300 with an 8 kHz PID loop' "the frame doesn't fit the loop" "frame takes $(row s13 'DShot: frame share')% of the period" "${why13:-}" "${known13:-}"

# 14
fly s14 $k5 'rx_hz = 500' "$calm"
u=$(row ref 'CRSF UART'); a=$(val ref 'stick to motor delay: ~'); b=$(val s14 'stick to motor delay: ~')
is "$u < 20 && $a - $b >= 2"; r=$?
result 14 $r '5 inch, CRSF at 150 Hz (against 500 Hz)' 'the UART has room; a stick waits for the next packet, ms more than at 500 Hz' \
    "UART $u% busy, delay $a ms at 150 Hz, $b ms at 500 Hz" "${why14:-}" "${known14:-}"

# 15
fly s15 $k5 'pilot_vmax_down = 8' 'wall_x = 0
duration = 16
event = 0 goto 0 0 40
event = 7 goto 0 0 3'
v=$(val s15 'vortex ring: thrust -'); is "$v >= 10"; r=$?
result 15 $r '5 inch, coming down at 8 m/s' 'vortex ring: thrust lost' "thrust down $v% at worst" "${why15:-}" "${known15:-}"

# 16
fly s16 $k5 'wind = 0 0 0
turb = 0' 'wall_x = 5
duration = 10
event = 0 goto 4.75 0 2'
w=$(val s16 'wall: pulls up to'); is "$w >= 0.02"; r=$?
result 16 $r '5 inch hovering, prop tips 10 cm from a wall' 'the wall pulls the quad towards it' "pull up to $w N" "${why16:-}" "${known16:-}"

# 17
fly s17 $k5 'turb = 0' 'wall_x = 0
ceil_z = 3
duration = 10
event = 0 goto 0 0 2.9'
c=$(val s17 'ceiling: up to x'); is "$c >= 1.05"; r=$?
result 17 $r '5 inch just under a ceiling' 'the ceiling adds thrust' "thrust up to x$c" "${why17:-}" "${known17:-}"

# 18
fly s18 $k5 '' 'wall_x = 0
duration = 9
event = 0 goto 0 0 10
event = 5 stick 0.55 1 0 0 0.05
event = 5.55 goto 0 0 10'
p=$(col s18 p); ! has s18 CRASH && is "$p > 500"; r=$?
result 18 $r '5 inch, roll flip at 5% throttle' 'airmode holds control, the flip completes' \
    "roll rate up to $p °/s, $(has s18 CRASH && echo crashed || echo 'no crash')" "${why18:-}" "${known18:-}"

# 19
fly s19 $k5 'soc0 = 0.04'
v=$(row s19 'lowest cell voltage'); is "$v < 3.3"; r=$?
result 19 $r '5 inch, pack at 3.5 V a cell, punch-outs' 'sags below the 3.3 V warning' "lowest cell $v V" "${why19:-}" "${known19:-}"

# 20
fly s20 $k5 'I = 160 168 160' "$calm"
a=$(val ref 'PID output\):'); b=$(val s20 'PID output\):'); ! has s20 CRASH && is "$b < 1.3 * $a"; r=$?
result 20 $r '5 inch, I term doubled' "still flies, hover isn't noisier (I alone doesn't oscillate)" "motor jitter $a -> $b % RMS, $(has s20 CRASH && echo crashed || echo 'no crash')" "${why20:-}" "${known20:-}"

printf '\n%s agree, %s differ:%s\n' $yes $no "$list"
exit $bad
