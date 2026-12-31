/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/pm/pm.h>
#include <zephyr/pm/policy.h>
#include <zephyr/sys/time_units.h>
#include <soc.h>

#include <pck600.h>
#include <bitops.h>
#include <rtl_grtc.h>
#ifdef CONFIG_BT
#include <utils.h>
#endif

#include <zephyr/logging/log.h>
#define LOG_LEVEL CONFIG_SOC_LOG_LEVEL
LOG_MODULE_DECLARE(soc);

#ifdef CONFIG_BT
/* Opcodes for lowerstack platform syscall interface */
#define SYSCALL_OPCODE_SET_MAC_POWER_MODE  40

/* BT MAC power modes */
#define BT_POWER_DEEP_SLEEP  0
#define BT_POWER_ACTIVE      1
#endif /* CONFIG_BT */

/*
 * Wake the CPU with the schedule plan.
 *
 * The system timer comparator can wake the CPU by itself, but the CPU is only
 * then asked to power up the clocks and power domains it depends on, which
 * takes about 0.9 ms.
 *
 * The schedule plan (tree 0, the CM33) knows how long each component needs to
 * power on, from the PCSM delays that schedule_plan_set_policy_cb() fills in,
 * and starts each of them at the last moment so that all are ready at the
 * active time. The CPU is then woken through the pending AON_IRQn, with
 * interrupts still masked. This is how the Realtek power manager uses it, see
 * portPM_SET_TIMEOUT() and portPM_CLEAR_WK_STATUS() there.
 *
 * The active time is the value the kernel has just written to the system timer
 * comparator, in the same counter (GTC, 32 kHz). It is taken from the timer
 * driver: right after the write the register still reads back the previous
 * value, which may be either earlier or later than the new one.
 * exit-latency-us then only has to cover the software resume path, tens of us,
 * instead of the hardware wakeup.
 *
 * The functions come from the platform library, which has no public header
 * here. They are function pointers, patchable like the rest of the ROM API.
 */
#define SCH_PLN_TREE_0        0 /* SCH_PLN_TREE_0: the tree of the CM33 */
/* The check time has to precede the active time, so keep a gap */
#define SCH_PLN_MIN_REMAINING 2U /* GTC ticks */
/* Time after which a comparator value written before the arm can be read back */
#define SCH_PLN_LATCH_TIME    3U /* GTC ticks */

extern void (*schedule_plan_set_act_time)(int tree, uint32_t check_time, uint32_t act_time);
extern void (*schedule_plan_clear_act_time)(int tree);
extern uint32_t (*schedule_plan_get_counter)(void);
extern void (*wakeup_sys_on_sch_pln_intr_clear_pending)(void);

static bool sch_pln_armed;

/*
 * Statistics for the PM debug snapshot. Only kept when it is enabled, the
 * compiler drops them otherwise.
 */
static uint32_t sch_pln_arm_count;
static uint32_t sch_pln_skip_short_count; /* too close to the present */
static uint32_t sch_pln_skip_past_count;  /* in the past, or a whole turn ahead */
static uint32_t sch_pln_wake_count;       /* AON_IRQn was pending after WFI */

/* Plans armed with a time other than the one the comparator ends up with */
static uint32_t sch_pln_stale_count;
static uint32_t sch_pln_arm_time;

/* How late the CPU is running again compared with the time the plan was armed for */
static uint32_t sch_pln_act_time;
static uint32_t sch_pln_wake_now;
static bool sch_pln_wake_pending;
static uint32_t sch_pln_late_n;
static int32_t sch_pln_late_min = INT32_MAX;
static int32_t sch_pln_late_max = INT32_MIN;
static int64_t sch_pln_late_sum;

static inline void sch_pln_arm(void)
{
	uint32_t now = schedule_plan_get_counter();
	uint32_t wake = bee_grtc_timer_get_compare();
	uint32_t remaining = wake - now;

	/*
	 * With no timeout the kernel programs the comparator a whole turn ahead: do
	 * not hand that to the schedule plan, it would call it expired and wake the
	 * CPU at once.
	 */
	if (remaining >= BIT(31)) {
		sch_pln_skip_past_count++;
		return;
	}
	if (remaining < SCH_PLN_MIN_REMAINING) {
		sch_pln_skip_short_count++;
		return;
	}

	/* The check time has to be in the past, and before the active time */
	schedule_plan_set_act_time(SCH_PLN_TREE_0, now - 1U, wake);
	sch_pln_armed = true;

	sch_pln_act_time = wake;
	sch_pln_arm_time = now;
	sch_pln_arm_count++;
}

/*
 * First thing after WFI, before anything that takes time: when is the CPU
 * running again, and has the schedule plan fired.
 */
static inline void sch_pln_note_wake(void)
{
	if (IS_ENABLED(CONFIG_PM_DEBUG_SNAPSHOT) && sch_pln_armed) {
		sch_pln_wake_now = schedule_plan_get_counter();
		sch_pln_wake_pending = NVIC_GetPendingIRQ(AON_IRQn) != 0;
	}
}

static inline void sch_pln_update_stats(void)
{
	/* In GTC ticks of about 31 us: positive when the CPU is later than the active time */
	int32_t late = (int32_t)(sch_pln_wake_now - sch_pln_act_time);

	sch_pln_late_n++;
	sch_pln_late_sum += late;
	sch_pln_late_min = MIN(sch_pln_late_min, late);
	sch_pln_late_max = MAX(sch_pln_late_max, late);

	if (sch_pln_wake_pending) {
		sch_pln_wake_count++;
	}

	/*
	 * The register has latched by now, unless the sleep was very short, and
	 * nothing has programmed it since: interrupts are still masked.
	 */
	if (sch_pln_wake_now - sch_pln_arm_time >= SCH_PLN_LATCH_TIME &&
	    GRTC_GetCompValue(GRTC_COMP0) != sch_pln_act_time) {
		sch_pln_stale_count++;
	}
}

/* Same order as the Realtek power manager: end the schedule, then drop the wakeup */
static inline void sch_pln_disarm(void)
{
	if (!sch_pln_armed) {
		return;
	}
	sch_pln_armed = false;

	if (IS_ENABLED(CONFIG_PM_DEBUG_SNAPSHOT)) {
		sch_pln_update_stats();
	}

	schedule_plan_clear_act_time(SCH_PLN_TREE_0);
	wakeup_sys_on_sch_pln_intr_clear_pending();
}

#ifdef CONFIG_SOC_RTL87X2J_BT_PM_BRIDGE
/*
 * Lowerstack -> Zephyr PM bridge.
 *
 * Lowerstack registers "check" callbacks with the Realtek power manager:
 *   - dsm_manager_platform_check_cb:  int (*)(uint32_t *wakeup_time_diff)
 *   - hci_uart_pm_check:              BOOLEAN (*)(void)
 * Both return 0 (PM_CHECK_FAIL) to veto deep sleep and 1 (PM_CHECK_PASS)
 * otherwise. The DSM one also writes the time until lowerstack next needs the
 * CPU into *wakeup_time_diff and leaves it at 0xffffffff when there is none.
 *
 * Calling the hci_uart one with a spare argument is harmless (AAPCS).
 *
 * Here those registrations are caught and the callbacks are polled from
 * pm_policy_next_custom_ticks(), which pm_system_suspend() asks for every time
 * the CPU goes idle:
 *   veto            -> 0 ticks, below min-residency so no state is picked
 *   diff            -> ticks, which also bounds the wakeup
 *   nothing pending -> -1 (no limit)
 */
#define BT_PM_STAGE_CHECK   0           /* PLATFORM_PM_CHECK */
#define BT_PM_CHECK_PASS    1           /* PM_CHECK_PASS */
#define BT_PM_NO_WAKEUP     0xffffffffU /* PM_INVALID_WAKEUP_TIME_DIFF */
#define BT_PM_MAX_CHECK_CBS 4

typedef int (*bt_pm_check_cb_t)(uint32_t *wakeup_time_diff);

/* Provided by librtl87x2j_platform, a ROM-patchable function pointer */
extern void (*platform_pm_register_callback_func)(void *cb_func, int stage);

static bt_pm_check_cb_t bt_pm_check_cbs[BT_PM_MAX_CHECK_CBS];
static int bt_pm_check_cb_num;

/* Statistics, reported by the PM snapshot timer */
static uint32_t bt_pm_poll_count;
static uint32_t bt_pm_veto_count;
static uint32_t bt_pm_diff_count;
static uint32_t bt_pm_last_diff;
/* Who vetoed, to tell dsm_manager's check from hci_uart's */
static uint32_t bt_pm_veto_by_cb[BT_PM_MAX_CHECK_CBS];

static void bt_pm_register(void *cb_func, int stage)
{
	if (stage != BT_PM_STAGE_CHECK) {
		/*
		 * There is no Realtek power manager running under Zephyr, so a
		 * callback registered for any other stage is never invoked.
		 */
		LOG_WRN("lowerstack PM callback %p for stage %d is dropped: "
			"only the check stage is supported under Zephyr PM",
			cb_func, stage);
		return;
	}

	unsigned int key = irq_lock();
	int idx = -1;

	if (bt_pm_check_cb_num < BT_PM_MAX_CHECK_CBS) {
		idx = bt_pm_check_cb_num;
		bt_pm_check_cbs[bt_pm_check_cb_num++] = (bt_pm_check_cb_t)cb_func;
	}
	irq_unlock(key);

	if (idx < 0) {
		LOG_ERR("too many lowerstack PM check callbacks, %p dropped", cb_func);
		return;
	}
	LOG_INF("lowerstack PM check callback #%d %p taken over by Zephyr PM", idx, cb_func);
}

void rtl87x2j_bt_pm_bridge_init(void)
{
	LOG_INF("BT PM bridge: platform_pm_register_callback_func %p -> %p",
		(void *)platform_pm_register_callback_func, (void *)bt_pm_register);
	platform_pm_register_callback_func = bt_pm_register;
}

int64_t pm_policy_next_custom_ticks(void)
{
	uint32_t min_diff = BT_PM_NO_WAKEUP;

	bt_pm_poll_count++;

	for (int i = 0; i < bt_pm_check_cb_num; i++) {
		uint32_t diff = BT_PM_NO_WAKEUP;

		if (bt_pm_check_cbs[i](&diff) != BT_PM_CHECK_PASS) {
			bt_pm_veto_count++;
			bt_pm_veto_by_cb[i]++;
			/* Idle path, IRQs locked: LOG_DBG is compiled out by default */
			LOG_DBG("PM check veto by #%d %p", i, (void *)bt_pm_check_cbs[i]);
			return 0;
		}
		if (diff < min_diff) {
			min_diff = diff;
		}
	}

	if (min_diff == BT_PM_NO_WAKEUP) {
		LOG_DBG("PM check pass, no wakeup needed");
		return -1;
	}

	bt_pm_diff_count++;
	bt_pm_last_diff = min_diff;
	LOG_DBG("PM check pass, lowerstack needs the CPU in %u clk", min_diff);

	/*
	 * diff is in 32 kHz clocks, the rate of the GRTC cycles. Floor, so that
	 * the CPU wakes early rather than late.
	 */
	return MIN((int64_t)k_cyc_to_ticks_floor64(min_diff), (int64_t)INT32_MAX - 1);
}
#endif /* CONFIG_SOC_RTL87X2J_BT_PM_BRIDGE */

#ifdef CONFIG_PM_DEBUG_SNAPSHOT
#ifdef CONFIG_PM_DEBUG_SNAPSHOT_ACTIVE_IPS
#include <pck600_snapshot.h>

static const char *const pm_snapshot_ip_names[] = {
	"I2S",        "ADC",        "UART3",      "UART2",      "UART1",      "UART0",
	"TMETER",     "TIMER1_CH8", "TIMER1_CH7", "TIMER1_CH6", "TIMER1_CH5", "TIMER1_CH4",
	"TIMER1_CH3", "TIMER1_CH2", "TIMER1_CH1", "TIMER1_CH0", "TIMER0_CH1", "TIMER0_CH0",
	"SPI3W",      "SPI2",       "SPI1",       "SPI0",       "KEYSCAN",    "IR",
	"I2C1",       "I2C0",       "GPIO",       "DMA",        "TIMER2_CH0", "CAN",
	"USB",        "RFC",        "PRO24G",     "PCC",        "MODEM",      "CAL80M",
	"CAL32K",     "CAL10M",     "BTMAC",      "BT_VEN",     "AUDIO",      "AACK",
	"AES",        "SHA256",     "CPU",        "SPIC0",      "RNG",        "VDREG",
};
#endif /* CONFIG_PM_DEBUG_SNAPSHOT_ACTIVE_IPS */

static uint32_t pm_wfi_count;

#ifdef CONFIG_PM_DEBUG_SNAPSHOT_ACTIVE_IPS
static void pm_snapshot_log_active_ips(void)
{
	int key = irq_lock();
	uint64_t mask = pck600_snapshot_get_device_mask();

	for (int i = 0; i < PCK600_SNAPSHOT_DEVICE_MAX; i++) {
		if (mask & ((uint64_t)1 << i)) {
			PCK600_SNAPSHOT_DEVICE_T dev = (PCK600_SNAPSHOT_DEVICE_T)i;
			PCK600_SNAPSHOT_STATUS_T status = pck600_snapshot_get_device_status(dev);

			LOG_INF("active IP: %s (bit %d) qactive=%d",
				pm_snapshot_ip_names[i], i, status);
		}
	}

	pck600_snapshot_clear_all_device_status();
	irq_unlock(key);
}
#endif /* CONFIG_PM_DEBUG_SNAPSHOT_ACTIVE_IPS */

static void pm_snapshot_report_handler(struct k_work *work)
{
	bool lp_overflow = false;
	uint32_t lp_count = pck600_system_get_wakeup_count(&lp_overflow);

	LOG_INF("PM snapshot: wfi=%u  lp_enter=%u%s",
		pm_wfi_count, lp_count, lp_overflow ? " (overflow)" : "");

	/* Before the list of active IPs, which can overflow the log buffer */
	LOG_INF("SCH_PLN: armed=%u stale=%u skipped: short=%u past_or_none=%u; "
		"AON_IRQn pending at WFI return=%u",
		sch_pln_arm_count, sch_pln_stale_count, sch_pln_skip_short_count,
		sch_pln_skip_past_count, sch_pln_wake_count);
	if (sch_pln_late_n != 0U) {
		LOG_INF("SCH_PLN: CPU running minus act time, GTC ticks (31 us): "
			"min=%d avg=%d max=%d over %u wakeups",
			sch_pln_late_min, (int32_t)(sch_pln_late_sum / (int64_t)sch_pln_late_n),
			sch_pln_late_max, sch_pln_late_n);
	}

#ifdef CONFIG_SOC_RTL87X2J_BT_PM_BRIDGE
	LOG_INF("BT PM bridge: cbs=%d poll=%u veto=%u diff=%u last_diff=%u clk", bt_pm_check_cb_num,
		bt_pm_poll_count, bt_pm_veto_count, bt_pm_diff_count, bt_pm_last_diff);
	for (int i = 0; i < bt_pm_check_cb_num; i++) {
		LOG_INF("  check cb #%d %p: veto=%u", i, (void *)bt_pm_check_cbs[i],
			bt_pm_veto_by_cb[i]);
	}
#endif

#ifdef CONFIG_PM_DEBUG_SNAPSHOT_ACTIVE_IPS
	pm_snapshot_log_active_ips();
#endif
}

static K_WORK_DEFINE(pm_snapshot_work, pm_snapshot_report_handler);

static void pm_snapshot_timer_handler(struct k_timer *timer)
{
	k_work_submit(&pm_snapshot_work);
}

static K_TIMER_DEFINE(pm_snapshot_timer, pm_snapshot_timer_handler, NULL);

#endif /* CONFIG_PM_DEBUG_SNAPSHOT */

#ifdef CONFIG_PM_DEBUG_WFI_RETURN_HOOK
/*
 * Called as soon as the CPU is out of WFI, before pm_state_exit_post_ops().
 * Interrupts are masked and CPACR is still cleared: keep it short, no FPU.
 */
__weak void rtl87x2j_pm_wfi_return_hook(void)
{
}
#endif

static inline void pm_prepare_power_gating(void)
{
	sch_pln_arm();
	SCB->CPACR &= ~(0xFU << 20);
	CoreDebug->DEMCR &= ~CoreDebug_DEMCR_TRCENA_Msk;
	SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
	__WFI();
	/*
	 * SLEEPDEEP is meant for this WFI only, so clear it right away:
	 * arch_cpu_idle() leaves SCR alone and its WFI would otherwise request
	 * the low power state too.
	 */
	SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
	sch_pln_note_wake();
#ifdef CONFIG_PM_DEBUG_WFI_RETURN_HOOK
	rtl87x2j_pm_wfi_return_hook();
#endif
	/* Before interrupts are enabled again, or AON_IRQn would be taken */
	sch_pln_disarm();
}

static inline void pm_power_on_sequence(void)
{
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	SCB->CPACR |= ((3U << (10U * 2U)) | (3U << (11U * 2U)));
	SCnSCB->CPPWR &= ~(BIT20 | BIT22);
}

void pm_state_set(enum pm_state state, uint8_t substate_id)
{
	ARG_UNUSED(substate_id);

	__disable_irq();
	irq_unlock(0);

	switch (state) {
	case PM_STATE_SUSPEND_TO_IDLE:
		pm_prepare_power_gating();
		break;
	default:
		LOG_DBG("Unsupported power state %u", state);
		return;
	}
}

void pm_state_exit_post_ops(enum pm_state state, uint8_t substate_id)
{
	ARG_UNUSED(substate_id);

	switch (state) {
	case PM_STATE_SUSPEND_TO_IDLE:
#ifdef CONFIG_PM_DEBUG_SNAPSHOT
		pm_wfi_count++;
#endif
		pm_power_on_sequence();
		break;
	default:
		break;
	}
	/*
	 * Timing requirements (do not change the order of the following three steps):
	 * 1) Unlock the scheduler first, then enable interrupts.
	 *    Reason: The BT MAC module is extremely latency-sensitive. When handling
	 *    connection events, the lower stack task must be scheduled immediately
	 *    after the BT MAC ISR exits. If we do not unlock the scheduler before
	 *    enabling interrupts, the interrupt may fire, but thread switching cannot
	 *    happen immediately after the ISR, which can cause the connection event to fail.
	 */
	k_sched_unlock();
	/* 2) Re-enable global interrupts (clear ARM PRIMASK). */
	__enable_irq();
	/*
	 * 3) Lock the scheduler again to match the behavior in pm_system_suspend().
	 *    This keeps the critical section on the resume path consistent and helps
	 *    avoid unexpected preemption.
	 */
	k_sched_lock();
}

static int rtl87x2j_system_pm_init(void)
{
	pck600_system_set_dynamic_power_policy(POWER_POLICY_SYSTEM_ON_LOW_POWER);

#ifdef CONFIG_BT
	lowerstack_SystemCall_in_platform(SYSCALL_OPCODE_SET_MAC_POWER_MODE,
					  BT_POWER_DEEP_SLEEP, 0, 0);
#endif

#ifdef CONFIG_PM_DEBUG_SNAPSHOT
	k_timer_start(&pm_snapshot_timer, K_MSEC(8000), K_MSEC(8000));
#endif

	return 0;
}
SYS_INIT(rtl87x2j_system_pm_init, APPLICATION, 0);
