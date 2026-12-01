#!/bin/sh
# Host test for mx2208a: fake sysfs GPIOs, traced writes, decoded words.
set -e
cd "$(dirname "$0")"
T=$(pwd)/build-test
rm -rf "$T"
mkdir -p "$T/gpio"
for g in 51 40 15; do
	mkdir -p "$T/gpio/gpio$g"
	: >"$T/gpio/gpio$g/direction"
	: >"$T/gpio/gpio$g/value"
done
: >"$T/gpio/export"
printf 'clk=51 data=40 latch=15\npan_max=100 tilt_max=50\nstep_us=1 ircut_day=1 ircut_ms=1\n' >"$T/conf"
${CC:-cc} -std=gnu99 -Wall -Wextra -Werror -DMX2208A_TRACE \
	-DCONF="\"$T/conf\"" -DPOSFILE="\"$T/pos\"" -DGPIO_ROOT="\"$T/gpio\"" \
	-o "$T/mx2208a" main.c
ln -sf mx2208a "$T/gpio-motors"

fail=0
# the trace names each pin: clk=, data=, latch=
check() {
	want=$1; shift
	got=$("$@" 2>"$T/trace" >/dev/null; python3 decode.py "$T/trace" clk data latch)
	if [ "$got" = "$want" ]; then
		echo "PASS  $*"
	else
		echo "FAIL  $*: got '$got', want '$want'"
		fail=1
	fi
}
pos() {
	got=$("$T/mx2208a" pos)
	if [ "$got" = "$1" ]; then echo "PASS  pos $1"; else echo "FAIL  pos: '$got', want '$1'"; fail=1; fi
}

check "100 000" "$T/mx2208a" ircut day
check "200 000" "$T/mx2208a" ircut night
check "000" "$T/mx2208a" off
# pan and tilt together, then pan alone: the idle axis is released
check "0cc 004 006 000" "$T/mx2208a" move 3 1
pos "pan 3/100 tilt 1/50"
# clamped at the low end: back 3 and 1, the table walked in reverse
check "084 00c 008 000" "$T/mx2208a" move -9 -9
pos "pan 0/100 tilt 0/50"
# already at the stop: nothing to do but release
check "000" "$T/mx2208a" move -9 -9
check "00c 000" "$T/gpio-motors" 1 0 0
# a negative PAN through the WebUI's link is a move, not an option
check "008 000" "$T/gpio-motors" -1 0 0
pos "pan 0/100 tilt 0/50"
"$T/mx2208a" move 999 999 >/dev/null 2>&1
pos "pan 100/100 tilt 50/50"
"$T/mx2208a" home >/dev/null 2>&1
pos "pan 50/100 tilt 25/50"
# the repository's PTZ convention
"$T/mx2208a" -d h -x 10 -y 5
pos "pan 10/100 tilt 5/50"
# from coil phase 0 on both axes: the table walked forward
echo "10 5 0 0" >"$T/pos"
check "00c 004 000" "$T/mx2208a" -d r -x 2
check "0c0 040 000" "$T/mx2208a" -d u -y 2
got=$("$T/mx2208a" -i)
want='{"status":"0","xpos":"12","ypos":"7","xmax":"100","ymax":"50"}'
if [ "$got" = "$want" ]; then echo "PASS  -i"; else echo "FAIL  -i: '$got'"; fail=1; fi

expect() {
	if [ "$2" = "$3" ]; then echo "PASS  $1"; else echo "FAIL  $1: '$2', want '$3'"; fail=1; fi
}

# a failed GPIO write: nonzero exit, the step is not counted
echo "10 5 0 0" >"$T/pos"
mv "$T/gpio/gpio40/value" "$T/value40"
ln -s /dev/full "$T/gpio/gpio40/value"
rc=0; "$T/mx2208a" move 3 0 >/dev/null 2>&1 || rc=$?
rm "$T/gpio/gpio40/value"; mv "$T/value40" "$T/gpio/gpio40/value"
expect "failed write exits 1" "$rc" 1
pos "pan 10/100 tilt 5/50"

# two moves at once are serialised: both land in the position
echo "0 0 0 0" >"$T/pos"
"$T/mx2208a" move 10 0 2000 2>/dev/null &
"$T/mx2208a" move 10 0 2000 2>/dev/null
wait
pos "pan 20/100 tilt 0/50"

# interrupted homing keeps the relative count and sets no origin
echo "60 30 0 0" >"$T/pos"
cp "$T/conf" "$T/conf.fast"
printf 'clk=51 data=40 latch=15\npan_max=100 tilt_max=50\nstep_us=50000\n' >"$T/conf"
"$T/mx2208a" home 2>/dev/null &
sleep 0.3
kill -TERM $!
rc=0; wait $! || rc=$?
mv "$T/conf.fast" "$T/conf"
expect "interrupted home exits 1" "$rc" 1
got=$("$T/mx2208a" pos)
case "$got" in
"pan 50/100 tilt 25/50"|"pan 0/100 tilt 0/50") echo "FAIL  interrupted home: $got"; fail=1 ;;
*) echo "PASS  interrupted home: $got" ;;
esac

# no limit on an axis: homing centres it at half the fallback travel
printf 'clk=51 data=40 latch=15\npan_max=0 tilt_max=50\nstep_us=1 ircut_day=1 ircut_ms=1\n' >"$T/conf"
"$T/mx2208a" home >/dev/null 2>&1
pos "pan 2048/0 tilt 25/50"
printf 'clk=51 data=40 latch=15\npan_max=100 tilt_max=50\nstep_us=1 ircut_day=1 ircut_ms=1\n' >"$T/conf"

# a link at the position path is refused, its target left alone
rm -f "$T/pos"
echo keep >"$T/victim"
ln -s "$T/victim" "$T/pos"
rc=0; "$T/mx2208a" -d h -x 1 >/dev/null 2>&1 || rc=$?
expect "link at the position path refused" "$rc:$(cat "$T/victim")" "1:keep"
rm -f "$T/pos"

exit $fail
