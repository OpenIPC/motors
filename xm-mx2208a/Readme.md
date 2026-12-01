# mx2208a — pan/tilt and IR-cut behind an MX2208A (XM cameras)

Drives the two pan/tilt steppers and the IR-cut filter of XM cameras that put
them behind an **MX2208A** clocked over three GPIOs, with no vendor kernel
module (`XmMotor.ko`) and no vendor app. First board: the XM
**IPC_GK7201V300_G2-WR-V** robot camera (Goke GK7201V300).

`xm-kmotor` drives the same heads, but only through the vendor's
`/dev/motor`; this tool talks to the chip itself, so it runs under OpenIPC.

## The chip, as XmMotor.ko drives it

XmMotor has several drive modes; `g_useI2c=2` is the MX2208A one. The
vendor loads it with `gpio_pin=<clock>,<data>,<latch>` (`51,40,15` on the
G2-WR-V) and the travel from `/mnt/mtd/Log/motorset`.

- **Word**: ten bits, sent as `MX2208A_control()` does — latch low, then each
  bit LSB first (data, clock high, clock low), then latch high.
- **Fields**: bits 0-3 the pan coils, 4-7 the tilt coils, 8-9 the IR-cut
  bridge. The driver keeps a shadow of the word and rewrites one field at a
  time; an axis that stops has its field written 0.
- **Steps**: the module's half-step table, the same for both axes (tilt
  shifted up four bits): `08 0c 04 06 02 03 01 09`.
- **Direction**: with `g_xyDir=0` (its default, and what the G2-WR-V loads),
  a move that raises the position — "right" (command 2) for pan, "up"
  (command 4) for tilt — walks the table backwards. Set `pan_invert=1` and
  `tilt_invert=1` to match it.
- **IR-cut**: libXmDvr's `MX2208A_setIrcutState` drives the bridge to 1 or 2
  for 150 ms, then releases it to 0.

## IR-cut polarity on the G2-WR-V

The vendor app boots its filter to "day" (mode 1). Its IR-cut call inverts
the mode when the board's `bIrCutReverseLevel` (1 in its LIBXMVIDEO.json)
differs from the unit's reverse flag, which is 0 on a unit carrying
`/mnt/mtd/Flags/NoIRCutReverseFlag`; libXmDvr then drives state 0 as 1. So
day is drive **1** (`ircut_day=1`) on such a unit. A unit whose stock
firmware carries `IRCutReverseFlag` instead needs `ircut_day=2`.

## Use

```
mx2208a ircut day|night|off
mx2208a move PAN TILT [STEP_US]    relative, in half-steps, clamped to travel
mx2208a home                       run into both stops, then centre
mx2208a pos | off
mx2208a follow                     IR-cut follows majestic's night_enabled
gpio-motors PAN TILT DELAY_MS      the WebUI's PTZ interface (via a link)
```

It also takes the repository's PTZ options: `-d l|r|u|d` moves by `-x`/`-y`
half-steps (100 by default), `-d g` moves both axes by `-x`/`-y`, `-d t` goes
to `-x`/`-y`, `-d h` sets the position, `-d b` homes, `-d s` releases the
coils; `-s 1..10` is the speed (5 is `step_us`). `-j` and `-i` print the
position as `xm-kmotor` does (`status`, `xpos`, `ypos`, and with `-i` `xmax`,
`ymax`).

Every run ends with the word at 0: no coil is left energised. The position
is kept in `/tmp/mx2208a.pos`; `home` makes it absolute.

`follow` reads `night_enabled` from majestic's `/metrics` on localhost every
two seconds and moves the filter when it changes.

## Configuration: `/etc/mx2208a.conf`

```
clk=51 data=40 latch=15     Linux GPIO numbers (group*8 + bit)
pan_max=4100 tilt_max=750   travel in half-steps, 0 for no limit
pan_invert=1 tilt_invert=1
step_us=2000
ircut_day=1 ircut_ms=150
```

The pads must already be GPIOs: on the G2-WR-V, GPIO6_3 (0x112c003c),
GPIO5_0 (0x112c0040) and GPIO1_7 (0x120c001c, function 2).

## Build and test

```sh
make                 # mx2208a-openipc with arm-openipc-linux-musleabi-gcc
make test            # on the host: fake sysfs, the GPIO writes decoded back
                     # into the words the chip would latch
```

Not yet run on a camera.
