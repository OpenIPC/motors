/* Stand-in for the chip and the lens, for test.sh. The lens starts at a place
 * the tool does not know and stops at 0; its real position is in ./phys. */
#ifndef FAKE_H
#define FAKE_H

#define ROOT "."

static uint16_t regs[64];
static long real_z, real_f;

static void hw_setup(void)
{
	FILE *fp = fopen("phys", "r");

	if (!fp || fscanf(fp, "%ld %ld", &real_z, &real_f) != 2)
		die("phys");
	fclose(fp);
	regs[0x20] = 0x5201;
	regs[0x25] = 0x0177;
}

static uint16_t chip_xfer(int addr, int read, uint16_t val)
{
	if (!read)
		regs[addr & 63] = val;
	return regs[addr & 63];
}

static long step(long pos, uint16_t word)
{
	long n = (word & 0xff) >> 3;

	pos += word & 0x100 ? -n : n;
	return pos < 0 ? 0 : pos;
}

static void vd_pulse(void)
{
	FILE *fp;

	real_z = step(real_z, regs[0x29]);
	real_f = step(real_f, regs[0x24]);
	if ((fp = fopen("phys", "w"))) {
		fprintf(fp, "%ld %ld\n", real_z, real_f);
		fclose(fp);
	}
}

static void chip_reset(void) { }
static void wait_us(long us) { if (getenv("LENS_SLOW")) usleep(us); }

#endif
