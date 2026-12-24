# ms41909-lens - zoom/focus for the Dahua IPC-HFW4431R-Z / IPC-HFW5431R-Z

`lensctl` drives the motorized 2.8-12 mm lens of these cameras (HiSilicon Hi3516DV100,
OV4689) through their **MS41909** stepper driver, over `/dev/spidev1.0` and memory-mapped
GPIO. No vendor kernel module and no SDK.

[`ms41908-lens`](../ms41908-lens/) is for the same chip family on the same SoC family, but
the wiring is different: other GPIOs, zoom and focus swapped, no photo-interrupters.

## Wiring

| Signal | Where | Notes |
|---|---|---|
| SPI | SPI1, `/dev/spidev1.0`, mode 0, 2 MHz | the chip is LSB first, the bytes are bit-reversed in software |
| CS | GPIO0_6 | active **high**, driven by hand; pad 0x200F0004 = 0 |
| VD_FZ | GPIO12_7 | a 20 us high pulse takes over a step word; pad 0x200F01C8 = 0 |
| RSTB | GPIO15_2 | active low; pad 0x200F01A8 = 0 |
| IRQ | GPIO15_1 | input, not used; pad 0x200F01A4 = 0 |
| SCLK, SDO, SDI | pads 0x200F0060, 64, 68 = 1 | |

GPIO0_3, GPIO0_4 and GPIO10_5, which `ms41908-lens` uses, are the IR-cut coils and the IR
LEDs on this board.

A register access is `{address, low byte, high byte}`; a read sets bit 6 of the address.

| Register | Use |
|---|---|
| 0x24 | focus step word, channel AB, 0..3480 steps |
| 0x29 | zoom step word, channel CD, 0..1350 steps |
| 0x20, 0x25 | read back as 0x5201 and 0x0177 after init |

Step word: `steps << 3 | 0x0C00 | direction << 8`, up to 31 steps per burst; direction 0
counts up. The chip steps on the VD_FZ pulse alone, no streamer has to run.

## Use

```
lensctl init                reset and program the chip, check the read-back
lensctl home [full]         find the end stops; needed once before any move
lensctl zoom N|+N|-N        focus follows the tracking curve, keeping its offset from it
lensctl focus N|+N|-N
lensctl track               focus to the curve
lensctl status | json
```

A signed number is a relative move. There is no end-stop sensor: `home` drives both axes
into their low stops, then focus to the curve.

## Position files

`/tmp/lensctl.pos` is where the lens is, updated by every move. `/etc/lensctl.pos` survives
a power cut and is never lower than the real position, because the next `home` drives back
by that much plus 150 steps. It is written before a move that goes beyond it and when an
operation ends, and only if it changes.

For a series of moves, such as an autofocus search, this keeps it to two flash writes:

```
lensctl reserve 3200        # focus will not go above this
lensctl -n focus 2400       # any number of moves with -n
lensctl save
```

## Build and test

`make` uses `arm-openipc-linux-musleabi-gcc`. `make test` runs the tool on the host against
a simulated chip and lens (`fake.h`).

Run on one IPC-HFW5431R-Z under OpenIPC: init, homing, zoom and focus moves, tracking and an
autofocus search.
