/*
 * lensctl - zoom/focus for the MS41909 (AN41908A family) lens driver on the
 * Dahua IPC-HFW4431R-Z / IPC-HFW5431R-Z (Hi3516DV100, 2.8-12 mm lens).
 *
 * Wiring and protocol are in Readme.md. SPI over /dev/spidev1.0, GPIO and pad
 * mux over /dev/mem; no SDK and no kernel module.
 *
 * Two copies of the position:
 *   /tmp/lensctl.pos  where the lens is now, written by every move (RAM)
 *   /etc/lensctl.pos  where it was left, plus an upper bound during a move.
 * The lens has no position sensor. After a power cut the next "home" drives
 * back by the /etc position plus a margin, so that file must never say less
 * than the real position. It is therefore written before a move that goes
 * beyond it, and once when the operation ends; nothing is written when it
 * would not change.
 */
#include <errno.h>
#include <fcntl.h>
#include <linux/spi/spidev.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

/* musl's <sys/ioctl.h> does not define this; SPI_IOC_MESSAGE() needs it */
#ifndef _IOC_SIZEBITS
#define _IOC_SIZEBITS 14
#endif

#define ZMAX 1350
#define FMAX 3480
#define MARGIN 150	/* extra travel into the end stop when homing */

static void die(const char *what)
{
	if (errno)
		fprintf(stderr, "lensctl: %s: %s\n", what, strerror(errno));
	else
		fprintf(stderr, "lensctl: %s\n", what);
	exit(1);
}

/* ---------- hardware ---------- */

static int cs_active = 1;	/* chip select level, found at init */

#ifndef LENS_TEST

#define PINMUX 0x200F0000
#define GPIO_BASE(g) ((g) == 15 ? 0x20260000 : 0x20140000 + (g) * 0x10000)

struct pin {
	int gpio, bit;
	volatile uint32_t *base;
};
static struct pin CS = { 0, 6, NULL }, VD = { 12, 7, NULL },
		  RST = { 15, 2, NULL }, IRQ = { 15, 1, NULL };
static int spifd = -1;

static volatile uint32_t *map(off_t pa)
{
	static int fd = -1;
	void *p;

	if (fd < 0 && (fd = open("/dev/mem", O_RDWR | O_SYNC)) < 0)
		die("/dev/mem");
	p = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, pa);
	if (p == MAP_FAILED)
		die("mmap");
	return p;
}

static void pin_setup(struct pin *p, int output)
{
	if (!p->base)
		p->base = map(GPIO_BASE(p->gpio));
	if (output)
		p->base[0x400 / 4] |= 1u << p->bit;
	else
		p->base[0x400 / 4] &= ~(1u << p->bit);
}

/* PL061: the address selects the bits a data write touches */
static void pin_set(struct pin *p, int v)
{
	p->base[1u << p->bit] = v ? 0xff : 0;
}

static void hw_setup(void)
{
	volatile uint32_t *mux = map(PINMUX);
	uint8_t mode = SPI_MODE_0, bits = 8;
	uint32_t speed = 2000000;

	mux[0x004 / 4] = 0;	/* GPIO0_6  CS */
	mux[0x1C8 / 4] = 0;	/* GPIO12_7 VD_FZ */
	mux[0x1A4 / 4] = 0;	/* GPIO15_1 IRQ */
	mux[0x1A8 / 4] = 0;	/* GPIO15_2 RSTB */
	mux[0x060 / 4] = 1;	/* SPI1 SCLK, SDO, SDI */
	mux[0x064 / 4] = 1;
	mux[0x068 / 4] = 1;
	pin_setup(&CS, 1);
	pin_setup(&VD, 1);
	pin_setup(&RST, 1);
	pin_setup(&IRQ, 0);
	pin_set(&CS, !cs_active);
	pin_set(&VD, 0);
	pin_set(&RST, 1);

	if ((spifd = open("/dev/spidev1.0", O_RDWR)) < 0)
		die("/dev/spidev1.0");
	if (ioctl(spifd, SPI_IOC_WR_MODE, &mode) < 0 ||
	    ioctl(spifd, SPI_IOC_WR_BITS_PER_WORD, &bits) < 0 ||
	    ioctl(spifd, SPI_IOC_WR_MAX_SPEED_HZ, &speed) < 0)
		die("spidev setup");
}

/* the chip is LSB first, the controller is not */
static uint8_t rev8(uint8_t x)
{
	x = (x & 0xF0) >> 4 | (x & 0x0F) << 4;
	x = (x & 0xCC) >> 2 | (x & 0x33) << 2;
	return (x & 0xAA) >> 1 | (x & 0x55) << 1;
}

static uint16_t chip_xfer(int addr, int read, uint16_t val)
{
	uint8_t tx[3], rx[3] = { 0, 0, 0 };
	struct spi_ioc_transfer x;
	int r;

	memset(&x, 0, sizeof(x));
	tx[0] = rev8((addr & 0x3f) | (read ? 0x40 : 0));
	tx[1] = rev8(val & 0xff);
	tx[2] = rev8(val >> 8);
	x.tx_buf = (uintptr_t)tx;
	x.rx_buf = (uintptr_t)rx;
	x.len = 3;
	x.speed_hz = 2000000;
	x.bits_per_word = 8;
	pin_set(&CS, cs_active);
	usleep(2);
	r = ioctl(spifd, SPI_IOC_MESSAGE(1), &x);
	usleep(2);
	pin_set(&CS, !cs_active);
	usleep(2);
	if (r < 0)
		die("SPI transfer");
	return rev8(rx[1]) | rev8(rx[2]) << 8;
}

/* the chip takes over a step word on the VD_FZ pulse */
static void vd_pulse(void)
{
	pin_set(&VD, 0);
	usleep(5);
	pin_set(&VD, 1);
	usleep(20);
	pin_set(&VD, 0);
}

static void chip_reset(void)
{
	pin_set(&RST, 1);
	usleep(10000);
	pin_set(&RST, 0);
	usleep(10000);
	pin_set(&RST, 1);
	usleep(10000);
}

static void wait_us(long us)
{
	struct timespec t = { us / 1000000, us % 1000000 * 1000 };

	while (nanosleep(&t, &t) < 0 && errno == EINTR)
		;
}

#define ROOT ""

#else
#include "fake.h"	/* a chip and a lens for test.sh */
#endif

static void wr(int a, uint16_t v) { chip_xfer(a, 0, v); }
static uint16_t rd(int a) { return chip_xfer(a, 1, 0); }

/* ---------- position ---------- */

#define RUNFILE ROOT "/tmp/lensctl.pos"
#define SAVEFILE ROOT "/etc/lensctl.pos"

struct pos {
	int known;
	long z, f;
	int cs;
};
static struct pos cur, saved;
static int nosave;	/* -n: leave the final position to a later "save" */

static struct pos read_pos(const char *path)
{
	struct pos p = { 0, 0, 0, 1 };
	FILE *fp = fopen(path, "r");

	if (!fp)
		return p;
	p.known = fscanf(fp, "%ld %ld %d", &p.z, &p.f, &p.cs) >= 2;
	fclose(fp);
	if (!p.known)
		p.z = p.f = 0;
	return p;
}

static int write_pos(const char *path, const struct pos *p, int sync)
{
	char tmp[128];
	FILE *fp;
	int ok;

	snprintf(tmp, sizeof(tmp), "%s.tmp", path);
	if (!(fp = fopen(tmp, "w"))) {
		perror(tmp);
		return -1;
	}
	ok = fprintf(fp, "%ld %ld %d\n", p->z, p->f, p->cs) > 0 && !fflush(fp);
	if (ok && sync)
		ok = !fsync(fileno(fp));
	if (fclose(fp) || !ok || rename(tmp, path)) {
		perror(path);
		return -1;
	}
	return 0;
}

static void load_pos(void)
{
	saved = read_pos(SAVEFILE);
	cur = read_pos(RUNFILE);
	if (!cur.known)
		cur = saved;
	cs_active = cur.cs ? 1 : 0;
}

static void set_run(long z, long f)
{
	struct pos p = { 1, z, f, cs_active };

	write_pos(RUNFILE, &p, 0);
}

static void save_as(long z, long f)
{
	struct pos p = { 1, z, f, cs_active };

	if (saved.known && saved.z == z && saved.f == f && saved.cs == p.cs)
		return;
	if (!write_pos(SAVEFILE, &p, 1))
		saved = p;
}

static long max(long a, long b) { return a > b ? a : b; }

/* before a move: make sure /etc does not say less than z, f */
static void reserve(long z, long f)
{
	if (saved.known && saved.z >= z && saved.f >= f)
		return;
	save_as(saved.known ? max(saved.z, z) : z,
		saved.known ? max(saved.f, f) : f);
}

/* the operation is over */
static void done(void)
{
	cur.known = 1;
	set_run(cur.z, cur.f);
	if (!nosave)
		save_as(cur.z, cur.f);
}

/* ---------- chip ---------- */

static const uint16_t init_tab[][2] = {
	{ 0x10, 0x0000 }, { 0x20, 0x5201 }, { 0x21, 0x0087 }, { 0x22, 0x0001 },
	{ 0x23, 0x9090 }, { 0x24, 0x0000 }, { 0x25, 0x0177 }, { 0x27, 0x0001 },
	{ 0x28, 0x9090 }, { 0x29, 0x0000 }, { 0x2A, 0x0177 }, { 0x0B, 0x0080 },
};

static int chip_ok(void) { return rd(0x20) == 0x5201 && rd(0x25) == 0x0177; }

static void chip_init(int force)
{
	unsigned i;
	int pol;

	hw_setup();
	if (!force && chip_ok())
		return;
	for (pol = 0; pol < 2; pol++) {
		chip_reset();
		for (i = 0; i < sizeof(init_tab) / sizeof(init_tab[0]); i++)
			wr(init_tab[i][0], init_tab[i][1]);
		vd_pulse();
		if (chip_ok())
			return;
		cs_active = !cs_active;
	}
	fprintf(stderr, "lensctl: chip does not answer: reg 0x20 = 0x%04x\n", rd(0x20));
	exit(2);
}

/* ---------- moves ---------- */

static long us_per_count = 340;

/* Tracking curve: the focus position that is sharp at infinity for a zoom
 * position, straight lines between the points. */
static const short track_tab[][2] = {
	{ 0, 320 }, { 33, 408 }, { 105, 975 }, { 140, 1208 }, { 173, 1393 },
	{ 211, 1599 }, { 251, 1788 }, { 284, 1932 }, { 344, 2168 }, { 392, 2328 },
	{ 442, 2468 }, { 476, 2548 }, { 522, 2676 }, { 561, 2739 }, { 592, 2816 },
	{ 738, 3026 }, { 936, 3216 }, { 1010, 3248 }, { 1092, 3280 }, { 1350, 3280 },
};

static long clamp(long v, long lo, long hi) { return v < lo ? lo : v > hi ? hi : v; }

static long track(long z)
{
	const short (*p)[2] = track_tab;

	z = clamp(z, 0, ZMAX);
	while (z > p[1][0])
		p++;
	return p[0][1] + (p[1][1] - p[0][1]) * (z - p[0][0]) / (p[1][0] - p[0][0]);
}

/* Drive zoom (reg 0x29) by dz and focus (reg 0x24) by df steps, in bursts of
 * up to 31 steps, both channels in the same bursts so focus follows zoom. */
static void drive(long dz, long df)
{
	int zdir = dz < 0, fdir = df < 0;
	long zl = labs(dz), fl = labs(df);

	while (zl > 0 || fl > 0) {
		long zc = zl > 31 ? 31 : zl, fc = fl;

		if (zl > 0) {
			long bursts = (zl + 30) / 31;

			fc = (fl + bursts - 1) / bursts;
		}
		if (fc > 31)
			fc = 31;
		if (zc)
			wr(0x29, zc << 3 | 0x0C00 | zdir << 8);
		if (fc)
			wr(0x24, fc << 3 | 0x0C00 | fdir << 8);
		vd_pulse();
		wait_us((zc > fc ? zc : fc) * 8 * us_per_count + 2000);
		if (zc)
			wr(0x29, 0x0C00);
		if (fc)
			wr(0x24, 0x0C00);
		zl -= zc;
		fl -= fc;
	}
	vd_pulse();
}

static void move_to(long z, long f)
{
	if (z != cur.z || f != cur.f) {
		reserve(max(z, cur.z), max(f, cur.f));
		set_run(max(z, cur.z), max(f, cur.f));
		drive(z - cur.z, f - cur.f);
		cur.z = z;
		cur.f = f;
	}
	done();
}

/* Drive both into the low end stops, then focus to the curve, so that a later
 * zoom starts with no offset from it. With a known position only that far plus
 * a margin: the motors should not grind on the stop. */
static void home(int full)
{
	long z = ZMAX, f = FMAX;

	if (cur.known && !full) {
		z = clamp(cur.z, 0, ZMAX);
		f = clamp(cur.f, 0, FMAX);
	}
	drive(-(z + MARGIN), -(f + MARGIN));
	cur.known = 1;
	cur.z = cur.f = 0;
	move_to(0, track(0));
}

/* ---------- command line ---------- */

static void usage(void)
{
	fprintf(stderr,
		"usage: lensctl [-n] COMMAND\n"
		"  init               reset and program the chip, check the read-back\n"
		"  status | json      position\n"
		"  zoom N|+N|-N       0..%d; focus follows the tracking curve and keeps\n"
		"                     its offset from it\n"
		"  focus N|+N|-N      0..%d\n"
		"  track              focus to the curve\n"
		"  home [full]        find the end stops; needed once before any move\n"
		"  save               store the position in /etc\n"
		"  reserve F          store that focus may go up to F (see -n)\n"
		"  raw zoom|focus +-N move without limits\n"
		"  setpos Z F         correct the stored position\n"
		"  reg ADDR [VAL]     read or write a chip register, hex\n"
		"-n: do not store the final position in /etc. For a series of moves: reserve,\n"
		"    any number of -n moves, save = two flash writes.\n"
		"LENS_US_PER_COUNT (340): time per microstep count.\n", ZMAX, FMAX);
	exit(1);
}

static long number(const char *s, int base)
{
	char *end;
	long v;

	errno = 0;
	v = strtol(s, &end, base);
	if (end == s || *end || errno)
		usage();
	return v;
}

/* a sign makes it relative */
static long target(const char *s, long from)
{
	long v = number(s, 10);

	return *s == '+' || *s == '-' ? from + v : v;
}

static void need_pos(void)
{
	if (cur.known)
		return;
	fprintf(stderr, "lensctl: position unknown, run \"lensctl home\" first\n");
	exit(3);
}

static void status(void)
{
	printf("zoom %ld focus %ld cs %s\n", cur.z, cur.f, cs_active ? "high" : "low");
}

static void lock_lens(void)
{
	int fd = open(ROOT "/tmp/lensctl.lock", O_WRONLY | O_CREAT, 0644);

	if (fd >= 0)
		while (flock(fd, LOCK_EX) < 0 && errno == EINTR)
			;
}

int main(int argc, char **argv)
{
	const char *cmd, *arg, *env = getenv("LENS_US_PER_COUNT");
	sigset_t sigs;

	if (argc > 1 && !strcmp(argv[1], "-n")) {
		nosave = 1;
		argc--;
		argv++;
	}
	if (argc < 2)
		usage();
	cmd = argv[1];
	arg = argc > 2 ? argv[2] : NULL;
	if (env && atol(env) > 0)
		us_per_count = atol(env);

	if (!strcmp(cmd, "status") || !strcmp(cmd, "json")) {
		load_pos();
		if (*cmd == 's')
			status();
		else
			printf("{\"zoom\":%ld,\"focus\":%ld,\"track\":%ld,\"zoomMax\":%d,\"focusMax\":%d}\n",
			       cur.z, cur.f, track(cur.z), ZMAX, FMAX);
		return 0;
	}

	lock_lens();
	load_pos();
	/* a move is finished and recorded before a signal is taken */
	sigemptyset(&sigs);
	sigaddset(&sigs, SIGHUP);
	sigaddset(&sigs, SIGINT);
	sigaddset(&sigs, SIGTERM);
	sigaddset(&sigs, SIGPIPE);
	sigprocmask(SIG_BLOCK, &sigs, NULL);

	if (!strcmp(cmd, "save")) {
		need_pos();
		save_as(cur.z, cur.f);
		return 0;
	}
	if (!strcmp(cmd, "reserve") && arg) {
		need_pos();
		reserve(cur.z, max(cur.f, clamp(number(arg, 10), 0, FMAX)));
		return 0;
	}
	if (!strcmp(cmd, "setpos") && argc > 3) {
		cur.z = number(argv[2], 10);
		cur.f = number(argv[3], 10);
		done();
		status();
		return 0;
	}

	if (!strcmp(cmd, "init")) {
		chip_init(1);
		printf("chip ok, CS active %s\n", cs_active ? "high" : "low");
		return 0;
	}
	if (!strcmp(cmd, "home")) {
		chip_init(0);
		home(arg && !strcmp(arg, "full"));
	} else if (!strcmp(cmd, "zoom") && arg) {
		long z = clamp(target(arg, cur.z), 0, ZMAX);

		need_pos();
		chip_init(0);
		move_to(z, clamp(track(z) + cur.f - track(cur.z), 0, FMAX));
	} else if (!strcmp(cmd, "focus") && arg) {
		long f = clamp(target(arg, cur.f), 0, FMAX);

		need_pos();
		chip_init(0);
		move_to(cur.z, f);
	} else if (!strcmp(cmd, "track")) {
		need_pos();
		chip_init(0);
		move_to(cur.z, track(cur.z));
	} else if (!strcmp(cmd, "raw") && argc > 3) {
		long n = number(argv[3], 10);

		need_pos();
		chip_init(0);
		if (!strcmp(arg, "zoom"))
			move_to(cur.z + n, cur.f);
		else if (!strcmp(arg, "focus"))
			move_to(cur.z, cur.f + n);
		else
			usage();
	} else if (!strcmp(cmd, "reg") && arg) {
		long a = number(arg, 16);

		chip_init(0);
		if (argc > 3)
			wr(a, number(argv[3], 16));
		printf("0x%02lx = 0x%04x\n", a, rd(a));
		return 0;
	} else {
		usage();
	}
	status();
	return 0;
}
