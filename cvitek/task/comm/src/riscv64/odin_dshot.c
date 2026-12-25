// SPDX-License-Identifier: Apache-2.0
/*
 * Odin bench test: DShot on four pins of GPIO port A, with the reply of
 * bidirectional DShot read back on the same pins.
 *
 * Linux controls it through a block of plain memory in the small core's
 * region (no mailbox driver needed): it writes the command fields with
 * devmem and reads the counters. The two cores do not share a cache, so
 * this side cleans and invalidates the block around every use; Linux maps
 * it uncached through /dev/mem.
 *
 * Test code, not the flight driver.
 */
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "arch_time.h"

extern void flush_dcache_range(uintptr_t start, size_t size);
extern void inv_dcache_range(uintptr_t start, size_t size);
extern void clean_dcache_range(uintptr_t start, size_t size);

#define CTL_ADDR	0x8ff00000UL
#define CTL_SIZE	4096
#define CTL_MAGIC	0x4f445348	/* "ODSH" */
#define MAX_EDGES	120

struct odin_dshot_ctl {
	/* First cache line: written by Linux only, never from here after
	 * start, so that cleaning the cache cannot undo a write of Linux. */
	uint32_t enable;	/* 0: pins left alone; 1: frames are sent */
	uint32_t rate;		/* 0 DShot600, 1 DShot300, 2 DShot150 */
	uint32_t bidir;		/* 1: inverted signal, reply read */
	uint32_t period_us;	/* frame period, at least 400 */
	uint32_t value[4];	/* 11-bit DShot value per motor */
	uint32_t telem;		/* telemetry request: bit 0 to 3 = motor 1 to 4 */
	uint32_t ttl;		/* frames left with these values; 0 sends value 0 */
	uint32_t seq;		/* Linux increments it after changing fields */
	uint32_t clear;		/* a new non-zero value clears the counters */
	uint32_t freeze;	/* non-zero: keep the last capture below as it is */
	uint32_t telem_every;	/* request on every Nth frame only; 0 = every frame */
	uint32_t resv[2];
	/* results, offset 0x40, written here only */
	uint32_t magic;
	uint32_t alive;		/* counts loop turns */
	uint32_t ttl_left;
	uint32_t frames;
	uint32_t busy_max;	/* longest time with interrupts off, timer counts */
	uint32_t late_max;	/* latest frame start against its period, counts */
	uint32_t loops;		/* turns of the capture loop in the last window */
	uint32_t ok[4];
	uint32_t bad_crc[4];
	uint32_t bad_gcr[4];
	uint32_t none[4];
	uint32_t last_raw[4];	/* 21 line bits as sampled */
	uint32_t last_val[4];	/* decoded 12-bit value */
	uint32_t last_period[4];/* period in us, 0 = stopped */
	uint32_t nedges;	/* edges seen in the last window */
	uint32_t edge_t0;	/* timer count at the end of the frame */
	uint32_t resv2[3];
	/* offset 0xd0: last capture, time since edge_t0 in bits 0-15 (counts),
	 * the four pin levels in bits 16-19 (motor 1 = bit 16) */
	uint32_t edge[MAX_EDGES];
};

#define GPIOA_DR	(*(volatile uint32_t *)0x03020000)
#define GPIOA_DDR	(*(volatile uint32_t *)0x03020004)
#define GPIOA_EXT	(*(volatile uint32_t *)0x03020050)

/* Header pins GP16, GP17, GP18, GP19 = motors 1 to 4. */
static const uint32_t motor_bit[4] = { 1u << 23, 1u << 24, 1u << 22, 1u << 25 };
#define MOTOR_MASK	((1u << 22) | (1u << 23) | (1u << 24) | (1u << 25))

#define CNT_PER_US	(configSYS_CLOCK_HZ / 1000000)

static struct odin_dshot_ctl *const ctl = (struct odin_dshot_ctl *)CTL_ADDR;
static struct odin_dshot_ctl cmd;		/* private copy of the command fields */
static unsigned long edge_time[MAX_EDGES];
static uint32_t edge_level[MAX_EDGES];

static uint32_t dshot_frame(uint32_t value, uint32_t telem, uint32_t bidir)
{
	uint32_t v = (value & 0x7ff) << 1 | (telem & 1);
	uint32_t crc = v ^ (v >> 4) ^ (v >> 8);

	if (bidir)
		crc = ~crc;
	return v << 4 | (crc & 0xf);
}

static uint32_t levels(uint32_t ext)
{
	uint32_t i, r = 0;

	for (i = 0; i < 4; i++)
		if (ext & motor_bit[i])
			r |= 1u << i;
	return r;
}

/* 5-bit code to nibble; 0xff marks a code that is never sent. */
static const uint8_t gcr[32] = {
	0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
	0xff, 9, 10, 11, 0xff, 13, 14, 15,
	0xff, 0xff, 2, 3, 0xff, 5, 6, 7,
	0xff, 0, 8, 1, 0xff, 4, 12, 0xff,
};

/* Decode the reply of one motor from the captured edges. bit_cnt is the
 * length of one reply bit in timer counts, times 16. */
static void decode(uint32_t m, uint32_t n, uint32_t bit_cnt16)
{
	uint32_t i, k, level = 1, raw = 0, nbits = 0, g, val = 0;
	unsigned long tprev = 0;
	int started = 0;

	/* Run lengths between the edges of this pin, each rounded to a whole
	 * number of reply bits, so the ESC's clock may be off by some percent. */
	for (i = 0; i < n && nbits < 21; i++) {
		uint32_t l = (edge_level[i] >> m) & 1;

		if (l == level)
			continue;
		if (!started) {			/* first fall: start of the reply */
			started = 1;
		} else {
			uint32_t run = (uint32_t)(edge_time[i] - tprev) * 16;
			uint32_t bits = (run + bit_cnt16 / 2) / bit_cnt16;

			for (k = 0; k < bits && nbits < 21; k++, nbits++)
				raw = raw << 1 | level;
		}
		level = l;
		tprev = edge_time[i];
	}
	if (!started) {
		ctl->none[m]++;
		return;
	}
	for (; nbits < 21; nbits++)		/* the line rests high after the reply */
		raw = raw << 1 | 1;
	ctl->last_raw[m] = raw;
	g = (raw ^ (raw >> 1)) & 0xfffff;
	for (k = 0; k < 4; k++) {
		uint8_t nib = gcr[(g >> (15 - 5 * k)) & 0x1f];

		if (nib == 0xff) {
			ctl->bad_gcr[m]++;
			return;
		}
		val = val << 4 | nib;
	}
	if (((val ^ (val >> 4) ^ (val >> 8) ^ (val >> 12)) & 0xf) != 0xf) {
		ctl->bad_crc[m]++;
		return;
	}
	val >>= 4;
	ctl->last_val[m] = val;
	ctl->last_period[m] = (val == 0xfff) ? 0 : (val & 0x1ff) << (val >> 9);
	ctl->ok[m]++;
}

static void send_frame(void)
{
	uint32_t f[4], i, m, n = 0, loops = 0;
	uint32_t bit_ns = 1667u << cmd.rate;
	uint32_t h0 = bit_ns * 3 / 8 / 40, h1 = bit_ns * 3 / 4 / 40;
	uint32_t idle, dr, busy;
	unsigned long t0, t_end = 0, t_start;
	uint32_t ask = !cmd.telem_every || (ctl->frames % cmd.telem_every) == 0;

	for (m = 0; m < 4; m++)
		f[m] = dshot_frame(cmd.ttl ? cmd.value[m] : 0,
				   ask ? (cmd.telem >> m) & 1 : 0, cmd.bidir);

	taskENTER_CRITICAL();
	t_start = GetSysTime();
	dr = GPIOA_DR & ~MOTOR_MASK;
	idle = cmd.bidir ? MOTOR_MASK : 0;
	GPIOA_DR = dr | idle;
	GPIOA_DDR |= MOTOR_MASK;
	t0 = GetSysTime() + 25;
	for (i = 0; i < 16; i++) {
		unsigned long tb = t0 + (unsigned long)i * bit_ns / 40;
		uint32_t ones = 0;

		for (m = 0; m < 4; m++)
			if (f[m] & (0x8000u >> i))
				ones |= motor_bit[m];
		while (GetSysTime() < tb)
			;
		GPIOA_DR = dr | (idle ^ MOTOR_MASK);		/* all active */
		while (GetSysTime() < tb + h0)
			;
		GPIOA_DR = dr | (idle ^ ones);			/* zeros end here */
		while (GetSysTime() < tb + h1)
			;
		GPIOA_DR = dr | idle;				/* ones end here */
	}
	if (cmd.bidir) {
		/* The reply starts about 30 us after the frame and runs at 5/4
		 * of the bit rate: 21 bits. */
		uint32_t rbit16 = bit_ns * 4 / 5 * 16 / 40;
		uint32_t prev;
		unsigned long t;

		t_end = t0 + 16ul * bit_ns / 40;
		while (GetSysTime() < t_end)
			;
		GPIOA_DDR &= ~MOTOR_MASK;
		prev = GPIOA_EXT & MOTOR_MASK;
		t0 = t_end + 50 * CNT_PER_US + 23ul * rbit16 / 16;
		while ((t = GetSysTime()) < t0) {
			uint32_t v = GPIOA_EXT & MOTOR_MASK;

			loops++;
			if (v != prev && n < MAX_EDGES) {
				edge_time[n] = t;
				edge_level[n] = levels(v);
				n++;
				prev = v;
			}
		}
		GPIOA_DDR |= MOTOR_MASK;
		busy = (uint32_t)(GetSysTime() - t_start);
		taskEXIT_CRITICAL();

		for (m = 0; m < 4; m++)
			decode(m, n, rbit16);
		ctl->loops = loops;
		if (!cmd.freeze) {
			ctl->nedges = n;
			ctl->edge_t0 = (uint32_t)t_end;
			for (i = 0; i < n; i++)
				ctl->edge[i] = ((uint32_t)(edge_time[i] - t_end) & 0xffff) | edge_level[i] << 16;
		}
	} else {
		busy = (uint32_t)(GetSysTime() - t_start);
		taskEXIT_CRITICAL();
	}
	if (busy > ctl->busy_max)
		ctl->busy_max = busy;
	ctl->frames++;
	if (cmd.ttl)
		cmd.ttl--;
}

static void odin_dshot_task(void *arg)
{
	uint32_t seq = 0, clear = 0, was_on = 0;
	unsigned long next = 0;

	(void)arg;
	memset(ctl, 0, CTL_SIZE);
	ctl->magic = CTL_MAGIC;
	ctl->period_us = 1000;
	ctl->rate = 1;
	flush_dcache_range(CTL_ADDR, CTL_SIZE);

	for (;;) {
		/* Results out, commands in. */
		ctl->alive++;
		ctl->ttl_left = cmd.ttl;
		clean_dcache_range(CTL_ADDR + 64, CTL_SIZE - 64);
		inv_dcache_range(CTL_ADDR, 64);
		if (ctl->seq != seq) {
			seq = ctl->seq;
			cmd.enable = ctl->enable;
			cmd.rate = ctl->rate > 2 ? 2 : ctl->rate;
			cmd.bidir = ctl->bidir & 1;
			cmd.period_us = ctl->period_us < 400 ? 400 : ctl->period_us;
			cmd.telem = ctl->telem & 0xf;
			cmd.telem_every = ctl->telem_every;
			cmd.ttl = ctl->ttl;
			cmd.freeze = ctl->freeze;
			memcpy(cmd.value, ctl->value, sizeof(cmd.value));
			if (ctl->clear != clear) {
				clear = ctl->clear;
				memset(&ctl->frames, 0, CTL_SIZE - offsetof(struct odin_dshot_ctl, frames));
			}
		}
		if (!cmd.enable) {
			if (was_on) {
				GPIOA_DDR &= ~MOTOR_MASK;
				was_on = 0;
			}
			vTaskDelay(2);
			next = 0;
			continue;
		}
		was_on = 1;
		if (!next)
			next = GetSysTime();
		while (GetSysTime() < next)
			;
		{
			uint32_t late = (uint32_t)(GetSysTime() - next);

			if (late > ctl->late_max)
				ctl->late_max = late;
		}
		next += (unsigned long)cmd.period_us * CNT_PER_US;
		send_frame();
	}
}

void odin_dshot_start(void)
{
	xTaskCreate(odin_dshot_task, "odin-dshot", 2048, NULL, 1, NULL);
}
