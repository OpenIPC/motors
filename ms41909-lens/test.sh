#!/bin/sh
# Runs the tool against fake.h: a chip and a lens with a real position the tool
# cannot see. After every step the position it reports must be the real one.
set -eu
cd "$(dirname "$0")"
rm -rf build-test
mkdir -p build-test/tmp build-test/etc
${CC:-cc} -std=gnu99 -Wall -Wextra -Werror -DLENS_TEST -o build-test/lensctl main.c
cd build-test

fail() { echo "FAIL: $*"; exit 1; }
is() {	# is ZOOM FOCUS WHAT
	[ "$(cat phys)" = "$1 $2" ] || fail "$3: the lens is at $(cat phys), not $1 $2"
	[ "$(./lensctl status)" = "zoom $1 focus $2 cs high" ] || fail "$3: reports $(./lensctl status)"
	echo "ok   $3"
}
saved() { cut -d' ' -f1,2 etc/lensctl.pos; }
ino() { ls -i etc/lensctl.pos | awk '{print $1}'; }

echo "700 1500" > phys
./lensctl init > /dev/null
[ ! -e etc/lensctl.pos ] || fail "init made up a position"
./lensctl zoom 100 2> /dev/null && fail "moved without a known position"
./lensctl home > /dev/null
is 0 320 "first home covers the whole range and ends on the curve"

./lensctl zoom 592 > /dev/null
is 592 2816 "zoom after home is on the curve"
./lensctl focus -16 > /dev/null
./lensctl zoom 1350 > /dev/null
is 1350 3264 "zoom keeps the focus offset"
[ "$(saved)" = "1350 3264" ] || fail "not saved: $(saved)"

# power cut: /tmp is gone, /etc has the last position
rm tmp/lensctl.pos
./lensctl home > /dev/null
is 0 320 "home after a power cut"

./lensctl zoom 592 > /dev/null
./lensctl reserve 3000
[ "$(saved)" = "592 3000" ] || fail "reserve: $(saved)"
i=$(ino)
for f in 2400 2900 2500 2700; do ./lensctl -n focus $f > /dev/null; done
[ "$(ino)" = "$i" ] || fail "-n moves inside the reserve wrote to /etc"
./lensctl save
[ "$(saved)" = "592 2700" ] || fail "save: $(saved)"
is 592 2700 "a series of moves writes /etc only at its start and end"
i=$(ino)
./lensctl focus 2700 > /dev/null
./lensctl save
[ "$(ino)" = "$i" ] || fail "an unchanged position was written again"

./lensctl -n focus 2750 > /dev/null
[ "$(saved)" = "592 2750" ] || fail "/etc says less than the real position"
rm tmp/lensctl.pos
./lensctl home > /dev/null
is 0 320 "home after a power cut during a series"

# a signal is taken only after the move is finished and recorded
LENS_SLOW=1 ./lensctl zoom 200 > /dev/null & p=$!
sleep 0.2; kill $p; wait $p 2> /dev/null || true
is 200 1539 "killed during a move"
echo "PASS"
