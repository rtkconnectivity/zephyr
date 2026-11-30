/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef _TIMESTAMP_H_
#define _TIMESTAMP_H_

#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/time_units.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Get the system timestamp in microseconds.
 *
 * The 32-bit value wraps around every 2^32 us (about 71.6 minutes); callers
 * must compare two readings with unsigned subtraction.  The resolution is
 * that of the SoC cycle counter (about 31 us on rtl87x2j).
 *
 * @return System timestamp value in us.
 */
static inline uint32_t timestamp_get_us(void)
{
	return (uint32_t)k_cyc_to_us_floor64(k_cycle_get_64());
}

/**
 * @brief Get the system timestamp in milliseconds.
 *
 * @return System timestamp value in ms.
 */
static inline uint32_t timestamp_get_ms(void)
{
	return (uint32_t)(k_cycle_get_64() / 32U);
}

#ifdef __cplusplus
}
#endif

#endif /* _TIMESTAMP_H_ */
