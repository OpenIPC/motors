// SPDX-License-Identifier: MIT
/*
 * mx2208a: pan/tilt steppers and IR-cut behind an MX2208A, the way XM's
 * XmMotor.ko drives them in its MX2208A mode (on the XM G2-WR-V robot,
 * gpio_pin=51,40,15 g_useI2c=2).
 *
 * The chip takes a 10-bit word over three GPIOs, read from XmMotor.ko's
 * MX2208A_control(): latch low, then ten bits LSB first, each set on data
 * and clocked with a high-low pulse, then latch high. The word is three
 * fields: bits 0-3 the pan coils, 4-7 the tilt coils, 8-9 the IR-cut
 * bridge. The coils step through the half-step table 08 0c 04 06 02 03 01
 * 09; the IR-cut is driven 1 or 2 for 150 ms and released to 0, as
 * libXmDvr's MX2208A_setIrcutState() does. Every run ends with the word at
 * 0, so no coil is left energised.
 *
 * Configuration, /etc/mx2208a.conf, one key=value per line:
 *   clk=51 data=40 latch=15   Linux GPIO numbers (required)
 *   pan_max=4100 tilt_max=750 travel in half-steps, 0 for no limit
 *   pan_invert=0 tilt_invert=0
 *   step_us=2000              half-step period when none is given
 *   ircut_day=1               the value (1 or 2) that closes the filter
 *   ircut_ms=150
 *
 *   mx2208a ircut day|night|off
 *   mx2208a move PAN TILT [STEP_US]   relative, in half-steps
 *   mx2208a home                      run into both stops, then centre
 *   mx2208a pos | off
 *   mx2208a follow                    IR-cut follows majestic's
 *                                     night_enabled (localhost /metrics)
 *   mx2208a -d l|r|u|d|s|h|g|t|b [-s 1-10] [-x N] [-y N] | -j | -i
 *                                     the repository's PTZ convention
 *   gpio-motors PAN TILT DELAY_MS     the WebUI's PTZ interface
 */

#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#ifndef CONF
#define CONF "/etc/mx2208a.conf"
#endif
#ifndef POSFILE
#define POSFILE "/tmp/mx2208a.pos"
#endif
#ifndef GPIO_ROOT
#define GPIO_ROOT "/sys/class/gpio"
#endif

/* homing distance for an axis configured with no limit (max 0) */
#define PAN_FALLBACK 4096
#define TILT_FALLBACK 1024
/* bound for any step count, position or period taken from the command line */
#define ARG_MAX_ABS 1000000

static const unsigned char HALFSTEP[8] = {
	0x08, 0x0c, 0x04, 0x06, 0x02, 0x03, 0x01, 0x09
};

static struct {
	int clk, data, latch;
	int pan_max, tilt_max, pan_invert, tilt_invert;
	int step_us, ircut_day, ircut_ms;
} cfg = { -1, -1, -1, 0, 0, 0, 0, 2000, 1, 150 };

/* position in half-steps and the coil phase of each axis */
struct position {
	int x, y, px, py;
};
static struct position pos;

static int fd_clk = -1, fd_data = -1, fd_latch = -1, fd_pos = -1;
static volatile sig_atomic_t stop;

static void on_stop(int sig)
{
	(void)sig;
	stop = 1;
}

/* ------------------------------------------------------------ config */

static int load_config(void)
{
	char line[128], key[32];
	int v;
	FILE *f = fopen(CONF, "r");

	if (!f) {
		fprintf(stderr, "mx2208a: %s: %s\n", CONF, strerror(errno));
		return -1;
	}
	while (fgets(line, sizeof(line), f)) {
		char *p = line;

		while (*p) {
			if (sscanf(p, " %31[a-z_]=%d", key, &v) == 2) {
				if (!strcmp(key, "clk"))
					cfg.clk = v;
				else if (!strcmp(key, "data"))
					cfg.data = v;
				else if (!strcmp(key, "latch"))
					cfg.latch = v;
				else if (!strcmp(key, "pan_max"))
					cfg.pan_max = v;
				else if (!strcmp(key, "tilt_max"))
					cfg.tilt_max = v;
				else if (!strcmp(key, "pan_invert"))
					cfg.pan_invert = v;
				else if (!strcmp(key, "tilt_invert"))
					cfg.tilt_invert = v;
				else if (!strcmp(key, "step_us"))
					cfg.step_us = v;
				else if (!strcmp(key, "ircut_day"))
					cfg.ircut_day = v;
				else if (!strcmp(key, "ircut_ms"))
					cfg.ircut_ms = v;
			}
			if (*p == '#')
				break;
			p += strcspn(p, " \t\n");
			p += strspn(p, " \t\n");
		}
	}
	fclose(f);
	if (cfg.clk < 0 || cfg.data < 0 || cfg.latch < 0) {
		fprintf(stderr, "mx2208a: %s needs clk, data and latch\n", CONF);
		return -1;
	}
	if (cfg.ircut_day != 1 && cfg.ircut_day != 2)
		cfg.ircut_day = 1;
	return 0;
}


/* A number from the command line, clamped to [lo, hi]; junk reads as 0. */
static long num(const char *s, long lo, long hi)
{
	long v = strtol(s, NULL, 10);

	return v < lo ? lo : v > hi ? hi : v;
}

/* -------------------------------------------------------------- gpio */

static int gpio_out(int gpio)
{
	char path[256], nr[16];
	int fd;

	snprintf(path, sizeof(path), GPIO_ROOT "/gpio%d", gpio);
	if (access(path, F_OK)) {
		fd = open(GPIO_ROOT "/export", O_WRONLY);
		if (fd >= 0) {
			snprintf(nr, sizeof(nr), "%d", gpio);
			if (write(fd, nr, strlen(nr)) < 0)
				perror("mx2208a: export");
			close(fd);
		}
	}
	snprintf(path, sizeof(path), GPIO_ROOT "/gpio%d/direction", gpio);
	fd = open(path, O_WRONLY);
	if (fd < 0 || write(fd, "out", 3) != 3) {
		fprintf(stderr, "mx2208a: gpio%d: %s\n", gpio, strerror(errno));
		if (fd >= 0)
			close(fd);
		return -1;
	}
	close(fd);
	snprintf(path, sizeof(path), GPIO_ROOT "/gpio%d/value", gpio);
	return open(path, O_WRONLY | O_CLOEXEC);
}

static int put(int fd, int v)
{
#ifdef MX2208A_TRACE
	fprintf(stderr, "%s=%d\n", fd == fd_clk ? "clk" :
		fd == fd_data ? "data" : "latch", !!v);
#endif
	if (pwrite(fd, v ? "1" : "0", 1, 0) != 1) {
		perror("mx2208a: gpio");
		return -1;
	}
	return 0;
}

static int gpio_open(void)
{
	fd_clk = gpio_out(cfg.clk);
	fd_data = gpio_out(cfg.data);
	fd_latch = gpio_out(cfg.latch);
	return fd_clk < 0 || fd_data < 0 || fd_latch < 0 ? -1 : 0;
}

/*
 * One 10-bit word into the chip, as MX2208A_control() sends it. On a failed
 * write it gives up before raising the latch, so the chip keeps the word it
 * had.
 */
static int send_word(unsigned w)
{
	int i;

	if (put(fd_clk, 0) || put(fd_latch, 0))
		return -1;
	for (i = 0; i < 10; i++) {
		if (put(fd_data, w & 1))
			return -1;
		w >>= 1;
		if (put(fd_clk, 1) || put(fd_clk, 0))
			return -1;
	}
	return put(fd_latch, 1);
}

/* ---------------------------------------------------------- position */

/*
 * The position file is also the lock that serialises every run touching
 * the chip or the position, follow's IR-cut pulses included. It is opened
 * without following a link and must be a regular file of our own, so a
 * link or a stranger's file planted at the path is refused.
 */
static int pos_open(void)
{
	struct stat st;

	fd_pos = open(POSFILE, O_RDWR | O_CREAT | O_NOFOLLOW | O_CLOEXEC, 0644);
	if (fd_pos < 0) {
		fprintf(stderr, "mx2208a: %s: %s\n", POSFILE, strerror(errno));
		return -1;
	}
	if (fstat(fd_pos, &st) || !S_ISREG(st.st_mode) ||
	    st.st_uid != geteuid()) {
		fprintf(stderr, "mx2208a: %s: not a regular file of ours\n",
			POSFILE);
		close(fd_pos);
		fd_pos = -1;
		return -1;
	}
	return 0;
}

static int lock(int how)
{
	while (flock(fd_pos, how))
		if (errno != EINTR) {
			perror("mx2208a: lock");
			return -1;
		}
	return 0;
}

static void pos_load(void)
{
	char buf[128];
	ssize_t n = pread(fd_pos, buf, sizeof(buf) - 1, 0);

	memset(&pos, 0, sizeof(pos));
	if (n > 0) {
		buf[n] = 0;
		if (sscanf(buf, "%d %d %d %d", &pos.x, &pos.y, &pos.px,
			   &pos.py) != 4)
			memset(&pos, 0, sizeof(pos));
	}
	pos.px &= 7;
	pos.py &= 7;
}

static int pos_save(void)
{
	char buf[128];
	int n = snprintf(buf, sizeof(buf), "%d %d %d %d\n", pos.x, pos.y,
			 pos.px, pos.py);

	if (pwrite(fd_pos, buf, n, 0) != n || ftruncate(fd_pos, n)) {
		fprintf(stderr, "mx2208a: %s: %s\n", POSFILE, strerror(errno));
		return -1;
	}
	return 0;
}

/* Open and lock the position file and read it: how is LOCK_SH or LOCK_EX. */
static int begin(int how)
{
	if (pos_open() || lock(how))
		return -1;
	pos_load();
	return 0;
}

static void sleep_us(long us)
{
	struct timespec ts = { us / 1000000, (us % 1000000) * 1000 };

	while (nanosleep(&ts, &ts) && errno == EINTR && !stop)
		;
}

/* d clamped so that p + d stays within 0..max; max 0 is no limit. */
static long long clamp(int p, long long d, int max)
{
	if (max > 0) {
		if (p + d > max)
			d = max - p;
		if (p + d < 0)
			d = -p;
	}
	return d;
}

/*
 * Step both axes together, one half-step each per period, clamped to the
 * configured travel unless free is set (homing runs into the stops on
 * purpose). Only latched steps count towards the position, which is saved
 * either way. Returns 0 when the whole move was made, 1 when a signal cut
 * it short, -1 when a GPIO write failed.
 */
static int move(long long dx, long long dy, long step_us, int free)
{
	int rc = 0;

	if (!free) {
		dx = clamp(pos.x, dx, cfg.pan_max);
		dy = clamp(pos.y, dy, cfg.tilt_max);
	}
	while (dx || dy) {
		struct position next = pos;
		unsigned w = 0;
		int sx = 0, sy = 0;

		if (stop) {
			rc = 1;
			break;
		}
		/* only an axis that is moving has its coils on, as XmMotor
		 * releases the other (motor_off_x/y write its field 0) */
		if (dx) {
			sx = dx > 0 ? 1 : -1;
			next.px = (next.px + (cfg.pan_invert ? -sx : sx) + 8) & 7;
			next.x += sx;
			w |= HALFSTEP[next.px];
		}
		if (dy) {
			sy = dy > 0 ? 1 : -1;
			next.py = (next.py + (cfg.tilt_invert ? -sy : sy) + 8) & 7;
			next.y += sy;
			w |= HALFSTEP[next.py] << 4;
		}
		if (send_word(w)) {
			rc = -1;
			break;
		}
		pos = next;
		dx -= sx;
		dy -= sy;
		sleep_us(step_us);
	}
	if (send_word(0) && !rc)
		rc = -1;
	if (pos_save() && !rc)
		rc = -1;
	return rc;
}

/*
 * Past both stops from wherever the head is, then the middle. An axis
 * with no limit (max 0) is run back PAN_FALLBACK or TILT_FALLBACK
 * half-steps and centred at half that. The origin is set only once the
 * run into the stops has finished.
 */
static int home(long step_us)
{
	int pan = cfg.pan_max > 0 ? cfg.pan_max : PAN_FALLBACK;
	int tilt = cfg.tilt_max > 0 ? cfg.tilt_max : TILT_FALLBACK;
	int rc = move(-pan, -tilt, step_us, 1);

	if (rc) {
		fprintf(stderr, "mx2208a: homing %s, origin not set\n",
			rc > 0 ? "interrupted" : "failed");
		return 1;
	}
	pos.x = pos.y = 0;
	return move(pan / 2, tilt / 2, step_us, 0) ? 1 : 0;
}

static int ircut(int v)
{
	int rc = send_word((unsigned)v << 8);

	if (!rc)
		sleep_us(cfg.ircut_ms * 1000L);
	if (send_word(0))
		rc = -1;
	return rc ? 1 : 0;
}

/* ------------------------------------------------------------ follow */

static long now_ms(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec * 1000L + ts.tv_nsec / 1000000;
}

/*
 * night_enabled from majestic's /metrics on localhost: 1, 0, or -1 when it
 * cannot be had within METRICS_MS, so a stalled server costs one sample.
 */
#define METRICS_MS 3000
static int night_enabled(void)
{
	static const char req[] =
		"GET /metrics HTTP/1.0\r\nHost: localhost\r\n\r\n";
	struct sockaddr_in sa = { 0 };
	struct timeval tv = { 1, 0 };
	static char buf[16384];
	long deadline = now_ms() + METRICS_MS;
	size_t n = 0;
	ssize_t r;
	char *p = NULL;
	int s;

	sa.sin_family = AF_INET;
	sa.sin_port = htons(80);
	sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	s = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
	if (s < 0)
		return -1;
	/* each connect, write and read gives up after a second */
	setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
	setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
	if (connect(s, (struct sockaddr *)&sa, sizeof(sa)) ||
	    write(s, req, sizeof(req) - 1) != sizeof(req) - 1) {
		close(s);
		return -1;
	}
	buf[0] = 0;
	while (n < sizeof(buf) - 1 && !stop && now_ms() < deadline) {
		r = read(s, buf + n, sizeof(buf) - 1 - n);
		if (r <= 0)
			break;
		n += r;
		buf[n] = 0;
		/* done once the whole line is in */
		p = strstr(buf, "\nnight_enabled ");
		if (p && strchr(p + 1, '\n'))
			break;
		p = NULL;
	}
	close(s);
	if (!p)
		p = strstr(buf, "\nnight_enabled ");
	return p ? atoi(p + 15) != 0 : -1;
}

/* Each IR-cut pulse takes the lock, so it never interleaves with a move. */
static int follow_pulse(int v)
{
	int rc;

	if (lock(LOCK_EX))
		return 1;
	rc = ircut(v);
	lock(LOCK_UN);
	return rc;
}

static int follow(void)
{
	int last, v;

	if (pos_open() || lock(LOCK_EX))
		return 1;
	v = gpio_open();
	lock(LOCK_UN);
	if (v)
		return 1;
	follow_pulse(cfg.ircut_day);
	last = 0;
	while (!stop) {
		v = night_enabled();
		if (v >= 0 && v != last &&
		    !follow_pulse(v ? 3 - cfg.ircut_day : cfg.ircut_day))
			last = v;
		sleep_us(2000000);
	}
	return 0;
}

/* -------------------------------------------------------------- main */

static void usage(void)
{
	fprintf(stderr,
		"usage: mx2208a ircut day|night|off\n"
		"       mx2208a move PAN TILT [STEP_US]\n"
		"       mx2208a home | pos | off | follow\n"
		"       mx2208a -d l|r|u|d|s|h|g|t|b [-s 1-10] [-x N] [-y N] | -j | -i\n"
		"       gpio-motors PAN TILT DELAY_MS\n"
		"configuration: %s\n", CONF);
}

static void json(int with_max)
{
	printf("{\"status\":\"0\",\"xpos\":\"%d\",\"ypos\":\"%d\"", pos.x, pos.y);
	if (with_max)
		printf(",\"xmax\":\"%d\",\"ymax\":\"%d\"", cfg.pan_max,
		       cfg.tilt_max);
	printf("}");
}

/*
 * The repository's PTZ convention (xm-kmotor, zenointel-sd2n4g):
 * -d l/r/u/d move by -x/-y half-steps (default 100), s stops, h sets the
 * position to -x/-y, g moves both axes by -x/-y, t goes to -x/-y, b homes;
 * -s 1..10 is the speed;
 * -j and -i print the position as xm-kmotor does, for ptzclient.cgi.
 */
static int ptz_options(int argc, char **argv)
{
	int c, dir = 0, speed = 5, have_x = 0, have_y = 0, rc = 0;
	long x = 100, y = 100;
	long step_us;

	while ((c = getopt(argc, argv, "d:s:x:y:ji")) != -1) {
		switch (c) {
		case 'd':
			dir = optarg[0];
			break;
		case 's':
			speed = atoi(optarg);
			break;
		case 'x':
			x = num(optarg, -ARG_MAX_ABS, ARG_MAX_ABS);
			have_x = 1;
			break;
		case 'y':
			y = num(optarg, -ARG_MAX_ABS, ARG_MAX_ABS);
			have_y = 1;
			break;
		case 'j':
		case 'i':
			if (begin(LOCK_SH))
				return 1;
			json(c == 'i');
			return 0;
		default:
			usage();
			return 1;
		}
	}
	if (speed < 1)
		speed = 1;
	if (speed > 10)
		speed = 10;
	/* speed 5 is the configured period; 10 is twice as fast, 1 five
	 * times slower */
	step_us = cfg.step_us * 5L / speed;

	if (!strchr("lrudghtbs", dir ? dir : '?')) {
		usage();
		return 1;
	}
	if (begin(LOCK_EX))
		return 1;
	if (dir == 'h') {
		if (have_x)
			pos.x = x;
		if (have_y)
			pos.y = y;
		return pos_save() ? 1 : 0;
	}
	if (gpio_open())
		return 1;
	switch (dir) {
	case 'l':
		rc = move(-x, 0, step_us, 0);
		break;
	case 'r':
		rc = move(x, 0, step_us, 0);
		break;
	case 'u':
		rc = move(0, y, step_us, 0);
		break;
	case 'd':
		rc = move(0, -y, step_us, 0);
		break;
	case 'g':
		rc = move(have_x ? x : 0, have_y ? y : 0, step_us, 0);
		break;
	case 't':
		rc = move(have_x ? (long long)x - pos.x : 0,
			  have_y ? (long long)y - pos.y : 0, step_us, 0);
		break;
	case 'b':
		return home(step_us);
	case 's':
		rc = send_word(0);
		break;
	}
	return rc ? 1 : 0;
}

/* The WebUI's interface, through a gpio-motors link: PAN TILT DELAY_MS. */
static int gpio_motors(int argc, char **argv, const char *self)
{
	long ms;

	if (argc == 2 && !strcmp(argv[1], "status")) {
		printf("pan+  none\npan-  none\ntilt+ none\ntilt- none\n");
		return 0;
	}
	if (argc != 4) {
		fprintf(stderr, "Usage: %s <pan steps> <tilt steps> <delay (ms)>\n", self);
		return 1;
	}
	if (begin(LOCK_EX) || gpio_open())
		return 1;
	ms = num(argv[3], 0, ARG_MAX_ABS);
	return move(num(argv[1], -ARG_MAX_ABS, ARG_MAX_ABS),
		    num(argv[2], -ARG_MAX_ABS, ARG_MAX_ABS),
		    ms > 0 ? ms * 1000L : cfg.step_us, 0) ? 1 : 0;
}

int main(int argc, char **argv)
{
	const char *self = strrchr(argv[0], '/');
	const char *cmd = argc > 1 ? argv[1] : "";

	self = self ? self + 1 : argv[0];
	signal(SIGINT, on_stop);
	signal(SIGTERM, on_stop);
	signal(SIGHUP, on_stop);

	if (load_config())
		return 1;

	/* before the options: a negative PAN is not an option */
	if (!strcmp(self, "gpio-motors"))
		return gpio_motors(argc, argv, self);
	if (cmd[0] == '-')
		return ptz_options(argc, argv);
	if (!strcmp(cmd, "follow"))
		return follow();
	if (!strcmp(cmd, "pos")) {
		if (begin(LOCK_SH))
			return 1;
		printf("pan %d/%d tilt %d/%d\n", pos.x, cfg.pan_max, pos.y,
		       cfg.tilt_max);
		return 0;
	}
	if (!(!strcmp(cmd, "ircut") && argc == 3) &&
	    !(!strcmp(cmd, "move") && argc >= 4) &&
	    strcmp(cmd, "home") && strcmp(cmd, "off")) {
		usage();
		return 1;
	}
	if (begin(LOCK_EX) || gpio_open())
		return 1;

	if (!strcmp(cmd, "ircut")) {
		if (!strcmp(argv[2], "day"))
			return ircut(cfg.ircut_day);
		if (!strcmp(argv[2], "night"))
			return ircut(3 - cfg.ircut_day);
		return send_word(0) ? 1 : 0;
	}
	if (!strcmp(cmd, "move"))
		return move(num(argv[2], -ARG_MAX_ABS, ARG_MAX_ABS),
			    num(argv[3], -ARG_MAX_ABS, ARG_MAX_ABS),
			    argc > 4 ? num(argv[4], 0, ARG_MAX_ABS) :
				       cfg.step_us, 0) ? 1 : 0;
	if (!strcmp(cmd, "home"))
		return home(cfg.step_us);
	return send_word(0) ? 1 : 0;	/* off */
}
