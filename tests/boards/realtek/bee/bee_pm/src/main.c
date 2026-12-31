/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/pm/policy.h>
#include <zephyr/sys/time_units.h>
#include <zephyr/sys_clock.h>
#include <zephyr/ztest.h>
#include <zephyr/devicetree.h>

#include <aon_reg.h>
#include <pck600_snapshot.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(bee_pm);

static struct k_timer periodic_timer;
static struct k_sem periodic_sem;

uint64_t last_cycle;
extern int exit_num;
static int last_exit_num;

/* The short periods straddle the threshold of the power state, see below */
static const uint32_t period_list_us[] = {20000, 10000, 9000, 8000, 7000, 6000, 5250, 5000,
					  4500,  4000,  3500, 3250, 3000, 2750, 2500};
#define PERIOD_CNT (ARRAY_SIZE(period_list_us))

#define EXPIRE_PER_PERIOD 10
#define TOTAL_EXPIRE_CNT  (PERIOD_CNT * EXPIRE_PER_PERIOD)

/*
 * DLPS (suspend-to-idle) entry threshold: the PM policy requires at least
 * (min_residency_us + exit_latency_us) of idle time before entering DLPS.
 * Values come from the power-states node in the SoC DTS.
 */
#define DLPS_MIN_RESIDENCY_US DT_PROP(DT_NODELABEL(suspend_to_idle), min_residency_us)
#define DLPS_EXIT_LATENCY_US  DT_PROP(DT_NODELABEL(suspend_to_idle), exit_latency_us)
#define DLPS_THRESHOLD_US     (DLPS_MIN_RESIDENCY_US + DLPS_EXIT_LATENCY_US)

/*
 * Acceptable timer accuracy: ±TIMER_TOLERANCE_TICKS.
 *
 * Each delta is measured from the main-thread k_cycle_get_64() call before
 * k_timer_start() to the ISR k_cycle_get_64() at expiry.  This measures the
 * end-to-end wake-up path, so allow one kernel tick for tick-boundary
 * quantisation instead of requiring only a couple of GRTC cycles.
 */
#define TIMER_TOLERANCE_TICKS 1
#define TIMER_TOLERANCE_CYCLES \
	DIV_ROUND_UP((uint64_t)TIMER_TOLERANCE_TICKS * CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC, \
		     CONFIG_SYS_CLOCK_TICKS_PER_SEC)

#define SNAPSHOT 0

struct timer_log_t {
	uint8_t expire_cnt;
	uint32_t period_us;
	uint64_t delta_cycle;
	int low_power_mode_count;
};
static struct timer_log_t log_buf[TOTAL_EXPIRE_CNT];
static int entered_dlps_times[PERIOD_CNT];

static uint8_t curr_period_idx;
static uint8_t expire_cnt_in_period;

static volatile uint16_t log_write_pos;
#if SNAPSHOT == 1
static const char *const names[] = {
	"I2S",        "ADC",        "UART3",      "UART2",      "UART1",      "UART0",
	"TMETER",     "TIMER1_CH8", "TIMER1_CH7", "TIMER1_CH6", "TIMER1_CH5", "TIMER1_CH4",
	"TIMER1_CH3", "TIMER1_CH2", "TIMER1_CH1", "TIMER1_CH0", "TIMER0_CH1", "TIMER0_CH0",
	"SPI3W",      "SPI2",       "SPI1",       "SPI0",       "KEYSCAN",    "IR",
	"I2C1",       "I2C0",       "GPIO",       "DMA",        "TIMER2_CH0", "CAN",
	"USB",        "RFC",        "PRO24G",     "PCC",        "MODEM",      "CAL80M",
	"CAL32K",     "CAL10M",     "BTMAC",      "BT_VEN",     "AUDIO",      "AACK",
	"AES",        "SHA256",     "CPU",        "SPIC0",      "RNG",        "VDREG"};

void dump_pck600_status(uint64_t mask)
{
	for (int i = 0; i < PCK600_SNAPSHOT_DEVICE_MAX; i++) {
		if (mask & (1ULL << i)) {
			printf("Module Active: %s (Bit %d)\n", names[i], i);
		}
	}
}
#endif

static void timer_period_fn(struct k_timer *t)
{
	/* DEBUG */
#if SNAPSHOT == 1
	uint64_t mask = pck600_snapshot_get_device_mask();

	printf("dump pck600 status start, mask: 0x%016llx\n", mask);
	dump_pck600_status(mask);
	printf("dump pck600 status end\n");
#endif

	uint64_t curr_cycle = k_cycle_get_64();

	uint16_t pos = log_write_pos;

	if (pos < TOTAL_EXPIRE_CNT) {
		log_buf[pos].expire_cnt = expire_cnt_in_period;
		log_buf[pos].period_us = period_list_us[curr_period_idx];
		log_buf[pos].delta_cycle = curr_cycle - last_cycle;
		log_buf[pos].low_power_mode_count = AON_REG_READ_BITFIELD(
			AON_REG_PCK600_AON_REG5X, VPON_LEAVE_FUNC_RET_MODE_CNT_VALUE);
		log_write_pos = pos + 1;
	}

	k_sem_give(&periodic_sem);
}

ZTEST(bee_pm, test_timer)
{
	TC_PRINT("Start bee_pm test, start cycle:%llu\n", k_cycle_get_64());

	curr_period_idx = 0;
	expire_cnt_in_period = 0;

	k_timer_init(&periodic_timer, timer_period_fn, NULL);

	/*
	 * Warmup: fire one throwaway expiration before the measured sequence.
	 *
	 * On cold boot the kernel's last_count (most recent tick boundary) can
	 * lag the live cycle counter by more than one tick.  When
	 * sys_clock_set_timeout() fires, it calls elapsed() which returns that
	 * surplus, and folds it into the first comparison value — effectively
	 * shortening the measured delta by up to CYC_PER_TICK cycles.
	 *
	 * After this warmup expiration sys_clock_announce() refreshes
	 * last_count to a recent tick, so the immediately following exp:1
	 * starts from the same baseline as exp:2+.  The warmup log entry is
	 * discarded by resetting log_write_pos.
	 */
	last_cycle = k_cycle_get_64();
	k_timer_start(&periodic_timer, K_USEC(period_list_us[0]), K_NO_WAIT);
	k_sem_take(&periodic_sem, K_FOREVER);
	log_write_pos = 0; /* discard warmup entry */

	for (curr_period_idx = 0; curr_period_idx < PERIOD_CNT; curr_period_idx++) {
		uint32_t next_us = period_list_us[curr_period_idx];

		last_exit_num = AON_REG_READ_BITFIELD(AON_REG_PCK600_AON_REG5X,
						      VPON_LEAVE_FUNC_RET_MODE_CNT_VALUE);

		for (expire_cnt_in_period = 1; expire_cnt_in_period <= EXPIRE_PER_PERIOD;
		     expire_cnt_in_period++) {
			last_cycle = k_cycle_get_64();
			k_timer_start(&periodic_timer, K_USEC(next_us), K_NO_WAIT);
			k_sem_take(&periodic_sem, K_FOREVER);
		}

		entered_dlps_times[curr_period_idx] =
			AON_REG_READ_BITFIELD(AON_REG_PCK600_AON_REG5X,
					      VPON_LEAVE_FUNC_RET_MODE_CNT_VALUE) -
			last_exit_num;
	}

	TC_PRINT("Test finished!\n");

	for (uint16_t i = 0; i < log_write_pos; i++) {
		const struct timer_log_t *l = &log_buf[i];

		TC_PRINT("Timer period:%u us, exp:%u, delta cycle:%llu, low_power_mode_count:%d\n",
			 l->period_us, l->expire_cnt, l->delta_cycle, l->low_power_mode_count);
	}

	for (uint16_t i = 0; i < PERIOD_CNT; i++) {
		TC_PRINT("Timer period:%u us, exp count: %d, DLPS entry count:%d\n",
			 period_list_us[i], EXPIRE_PER_PERIOD, entered_dlps_times[i]);
	}

	/*
	 * Pass criteria 1: timer accuracy within ±TIMER_TOLERANCE_TICKS.
	 *
	 * Each delta spans from the main-thread k_cycle_get_64() before
	 * k_timer_start() to the ISR k_cycle_get_64() at expiry.  This is an
	 * end-to-end wake-up latency measurement across normal and low-power
	 * operation, so allow one kernel tick for tick-boundary quantisation instead
	 * of requiring only a couple of GRTC cycles.
	 *
	 *   expected_cycles = period_us * CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC
	 *                     / 1000000
	 *
	 * We check:
	 *   |delta_cycle - expected_cycles| <= TIMER_TOLERANCE_CYCLES
	 */
	for (uint16_t i = 0; i < log_write_pos; i++) {
		const struct timer_log_t *l = &log_buf[i];

		uint64_t expected_cycles =
			(uint64_t)l->period_us * CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC / 1000000ULL;
		int64_t diff = (int64_t)l->delta_cycle - (int64_t)expected_cycles;

		zassert_true(diff >= -(int64_t)TIMER_TOLERANCE_CYCLES &&
			     diff <= (int64_t)TIMER_TOLERANCE_CYCLES,
			     "Timer period %u us exp %u: delta_cycle %llu, expected %llu, "
			     "diff %lld (tolerance ±%u tick / ±%llu cycles)",
			     l->period_us, l->expire_cnt, l->delta_cycle, expected_cycles, diff,
			     TIMER_TOLERANCE_TICKS, (unsigned long long)TIMER_TOLERANCE_CYCLES);
	}

	/*
	 * Pass criteria 2: DLPS entry count matches expectation.
	 *
	 * DLPS is only entered when the next timer wake-up is far enough away.
	 * The kernel adds one tick to a relative timeout started from a thread,
	 * so the idle time the PM policy sees is one tick longer than the period:
	 *   ticks(period_us) + 1 >= ticks(min_residency + exit_latency)
	 *
	 * When the period is long enough every expiration should be preceded by
	 * one DLPS entry, so expected_dlps == EXPIRE_PER_PERIOD.
	 * When the period is too short the CPU never enters DLPS, so expected == 0.
	 */
	TC_PRINT("DLPS threshold: %u us (min_residency:%u + exit_latency:%u)\n", DLPS_THRESHOLD_US,
		 DLPS_MIN_RESIDENCY_US, DLPS_EXIT_LATENCY_US);

	for (uint16_t i = 0; i < PERIOD_CNT; i++) {
		uint32_t idle_ticks = k_us_to_ticks_ceil32(period_list_us[i]) + 1U;
		int expected_dlps = (idle_ticks >= k_us_to_ticks_ceil32(DLPS_THRESHOLD_US))
					    ? EXPIRE_PER_PERIOD
					    : 0;

		zassert_equal(entered_dlps_times[i], expected_dlps,
			      "Timer period %u us: DLPS entry count %d, expected %d",
			      period_list_us[i], entered_dlps_times[i], expected_dlps);
	}
}

#define RANDOM_ITERATIONS   1000
#define RANDOM_MIN_TICKS    4   /* 1 ms */
#define RANDOM_MAX_TICKS    80  /* 20 ms */
#define RANDOM_MAX_START_US 500 /* two ticks, to start the timer anywhere in a tick */
#define CYC_PER_TICK        (CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC / CONFIG_SYS_CLOCK_TICKS_PER_SEC)
/*
 * How much the latency of the timer interrupt may vary, in cycles of 31 us. A
 * CPU that is not back from the low power state in time shows up here.
 */
#define LATENCY_SPREAD_MAX  4

static struct k_timer random_timer;
static uint64_t random_expiry_cycle;

static void random_timer_fn(struct k_timer *t)
{
	random_expiry_cycle = k_cycle_get_64();
	k_sem_give(&periodic_sem);
}

/* A fixed seed, so that a failing run can be repeated */
static uint32_t next_random(void)
{
	static uint32_t state = 0x2a5f1c97U;

	state ^= state << 13;
	state ^= state >> 17;
	state ^= state << 5;

	return state;
}

static uint32_t low_power_entry_count(void)
{
	return AON_REG_READ_BITFIELD(AON_REG_PCK600_AON_REG5X, VPON_LEAVE_FUNC_RET_MODE_CNT_VALUE);
}

ZTEST(bee_pm, test_random_period)
{
	const uint32_t threshold_ticks = k_us_to_ticks_ceil32(DLPS_THRESHOLD_US);
	int64_t late_min = INT64_MAX;
	int64_t late_max = INT64_MIN;
	uint32_t slept = 0;
	uint32_t expected_to_sleep = 0;
	uint32_t wrong_state = 0;

	k_timer_init(&random_timer, random_timer_fn, NULL);

	/* Refresh the tick bookkeeping of the timer driver, as in test_timer */
	k_timer_start(&random_timer, K_TICKS(RANDOM_MAX_TICKS), K_NO_WAIT);
	k_sem_take(&periodic_sem, K_FOREVER);

	for (int i = 0; i < RANDOM_ITERATIONS; i++) {
		uint32_t ticks = RANDOM_MIN_TICKS +
				 next_random() % (RANDOM_MAX_TICKS - RANDOM_MIN_TICKS + 1);
		/* The kernel adds one tick to a timeout started from a thread */
		uint32_t idle_ticks = ticks + 1U;

		k_busy_wait(next_random() % RANDOM_MAX_START_US);

		uint32_t count = low_power_entry_count();
		uint64_t start = k_cycle_get_64();

		k_timer_start(&random_timer, K_TICKS(ticks), K_NO_WAIT);

		uint64_t expiry_tick = k_timer_expires_ticks(&random_timer);

		k_sem_take(&periodic_sem, K_FOREVER);
		count = (low_power_entry_count() - count) &
			(AON_REG_PCK600_AON_REG5X_VPON_LEAVE_FUNC_RET_MODE_CNT_VALUE_Msk >>
			 AON_REG_PCK600_AON_REG5X_VPON_LEAVE_FUNC_RET_MODE_CNT_VALUE_Pos);

		zassert_true(random_expiry_cycle - start >= (uint64_t)ticks * CYC_PER_TICK,
			     "iteration %d: %u ticks expired early", i, ticks);

		/* A constant offset plus the latency of the timer interrupt */
		int64_t late = (int64_t)(random_expiry_cycle - expiry_tick * CYC_PER_TICK);

		late_min = MIN(late_min, late);
		late_max = MAX(late_max, late);

		slept += (count != 0U) ? 1U : 0U;

		/* At the threshold itself a tick edge before idle decides, skip it */
		if (idle_ticks != threshold_ticks) {
			bool expected = idle_ticks > threshold_ticks;

			expected_to_sleep += expected ? 1U : 0U;
			if (expected != (count != 0U)) {
				wrong_state++;
				TC_PRINT("iteration %d: %u ticks, low power entries %u\n", i, ticks,
					 count);
			}
		}
	}

	TC_PRINT("%d random periods: %u slept in low power (%u expected above the threshold), "
		 "latency spread %lld cycles\n",
		 RANDOM_ITERATIONS, slept, expected_to_sleep, late_max - late_min);

	zassert_equal(wrong_state, 0, "%u periods entered or skipped low power wrongly",
		      wrong_state);
	zassert_true(late_max - late_min <= LATENCY_SPREAD_MAX,
		     "timer latency varies by %lld cycles", late_max - late_min);
}

void teardown_fn(void *data)
{
	pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_IDLE, 0);
}

void before_fn(void *data)
{
	k_sem_init(&periodic_sem, 0, 1);
}

ZTEST_SUITE(bee_pm, NULL, NULL, before_fn, NULL, teardown_fn);
