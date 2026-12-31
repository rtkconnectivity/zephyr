/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>

#include <zephyr/kernel.h>
#include <zephyr/pm/pm.h>

#define TIMER_PERIOD K_MSEC(CONFIG_APP_TIMER_PERIOD_MS)

#ifdef CONFIG_APP_PM_MARKS
#include <zephyr/drivers/gpio.h>

static const struct gpio_dt_spec mark_resume = GPIO_DT_SPEC_GET(DT_NODELABEL(mark_resume), gpios);
static const struct gpio_dt_spec mark_event = GPIO_DT_SPEC_GET(DT_NODELABEL(mark_event), gpios);
static const struct gpio_dt_spec mark_wfi = GPIO_DT_SPEC_GET(DT_NODELABEL(mark_wfi), gpios);

/*
 * One pulse per event: high, held for CONFIG_APP_PM_MARK_WIDTH_US, then low.
 * The rising edge is the time stamp. The width must span a few sample periods
 * of the logic port (10 us at 100 kHz), or the pulse is lost.
 */
static inline void mark_pulse(const struct gpio_dt_spec *mark)
{
	gpio_pin_set_dt(mark, 1);
	k_busy_wait(CONFIG_APP_PM_MARK_WIDTH_US);
	gpio_pin_set_dt(mark, 0);
}

/* Runs from pm_system_resume() right after pm_state_exit_post_ops() */
static void pm_resume_mark(enum pm_state state)
{
	ARG_UNUSED(state);

	mark_pulse(&mark_resume);
}

/*
 * Called by the SoC power code as soon as the CPU is out of WFI, with
 * interrupts masked. It overrides the weak default. Its pulse delays the
 * resume mark by the pulse width, so subtract that from the P0_2 to P0_0 gap.
 */
void rtl87x2j_pm_wfi_return_hook(void)
{
	mark_pulse(&mark_wfi);
}

static struct pm_notifier pm_mark_notifier = {
	.state_exit = pm_resume_mark,
};

static int marks_init(void)
{
	int ret;

	if (!gpio_is_ready_dt(&mark_resume) || !gpio_is_ready_dt(&mark_event)) {
		printf("mark GPIO not ready\n");
		return -ENODEV;
	}

	ret = gpio_pin_configure_dt(&mark_resume, GPIO_OUTPUT_INACTIVE);
	if (ret < 0) {
		printf("mark_resume (P0_0) configure failed: %d\n", ret);
		return ret;
	}
	ret = gpio_pin_configure_dt(&mark_event, GPIO_OUTPUT_INACTIVE);
	if (ret < 0) {
		printf("mark_event (P0_1) configure failed: %d\n", ret);
		return ret;
	}

	ret = gpio_pin_configure_dt(&mark_wfi, GPIO_OUTPUT_INACTIVE);
	if (ret < 0) {
		printf("mark_wfi (P0_2) configure failed: %d\n", ret);
		return ret;
	}

	pm_notifier_register(&pm_mark_notifier);
	printf("marks, %d us pulses: P0_2 out of WFI, P0_0 resume done, P0_1 timer expiry\n",
	       CONFIG_APP_PM_MARK_WIDTH_US);

	return 0;
}
#else
#define mark_pulse(mark)
static inline int marks_init(void)
{
	return 0;
}
#endif /* CONFIG_APP_PM_MARKS */

static void timer_expiry(struct k_timer *timer)
{
	ARG_UNUSED(timer);

#ifdef CONFIG_APP_PM_MARKS
	mark_pulse(&mark_event);
#endif

#ifdef CONFIG_APP_PRINT_EACH_TICK
	printf("tick %u ms\n", k_uptime_get_32());
#endif
}

static K_TIMER_DEFINE(pm_timer, timer_expiry, NULL);

int main(void)
{
	printf("%s: %d ms periodic timer started, idle from now on\n", CONFIG_BOARD_TARGET,
	       CONFIG_APP_TIMER_PERIOD_MS);

	marks_init();

	k_timer_start(&pm_timer, TIMER_PERIOD, TIMER_PERIOD);

	/* main() returning ends the thread and leaves the system idle */
	return 0;
}
