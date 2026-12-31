/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_SOC_ARM_REALTEK_RTL87X2J_SOC_H
#define ZEPHYR_SOC_ARM_REALTEK_RTL87X2J_SOC_H

#include <zephyr/sys/util.h>

#ifndef _ASMLANGUAGE

#include <cpu_setting.h>
#include <stdint.h>

/**
 * @brief The comparator value of the system timer, as last programmed.
 *
 * Implemented by realtek_grtc_timer.c. Unlike reading the register, this is
 * the new value right after the timer has been programmed.
 *
 * @return Comparator value in GTC cycles (32 kHz), lower 32 bits.
 */
uint32_t bee_grtc_timer_get_compare(void);

#endif  /* !_ASMLANGUAGE */

#endif  /* ZEPHYR_SOC_ARM_REALTEK_RTL87X2J_SOC_H */
