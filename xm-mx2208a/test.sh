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
# fds 3, 4, 5 are clock, data and latch: opened in that order
check() {
	want=$1; shift
	got=$("$@" 2>"$T/trace" >/dev/null; python3 decode.py "$T/trace" 3 4 5)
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
exit $fail
