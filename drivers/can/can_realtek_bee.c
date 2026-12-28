/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT realtek_bee_can

#include <soc.h>
#include <errno.h>
#include <stdbool.h>
#include <string.h>

#include <zephyr/drivers/can/transceiver.h>
#include <zephyr/drivers/clock_control/bee_clock_control.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/sys/util.h>
#include <zephyr/kernel.h>
#include <zephyr/drivers/can.h>
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>

#include <rtl_can.h>

LOG_MODULE_REGISTER(can_bee, CONFIG_CAN_LOG_LEVEL);

#define CAN_SRC_CLOCK_HZ 40000000U

/* Message buffers of one controller, shared between TX and RX */
#define CAN_BEE_MSG_BUF_NUM 16

/*
 * The CAN HAL API differs across Bee SoC series:
 * - RTL87X2G: legacy single-instance API (no CAN_TypeDef* arg).
 * - RTL87X2J: multi-instance API (CAN_TypeDef*CANx as first arg).
 * These BEE_CAN_* macros unify the two so the driver body is written once.
 */
#if defined(CONFIG_SOC_SERIES_RTL87X2G)

#define BEE_CAN_CMD(can, state)				CAN_Cmd(state)
#define BEE_CAN_INIT(can, init)				CAN_Init(init)
#define BEE_CAN_STRUCT_INIT(init)			CAN_StructInit(init)
#define BEE_CAN_INT_CONFIG(can, flags, state)		CAN_INTConfig(flags, state)
#define BEE_CAN_GET_INT_STATUS(can, flag)		CAN_GetINTStatus(flag)
#define BEE_CAN_CLEAR_INT_PENDING_BIT(can, flag)	CAN_ClearINTPendingBit(flag)
#define BEE_CAN_GET_BUS_STATE(can)			CAN_GetBusState()
#define BEE_CAN_GET_RAM_STATE(can)			CAN_GetRamState()
#define BEE_CAN_GET_ERR_STATUS(can, flag)		CAN_GetErrorStatus(flag)
#define BEE_CAN_CLEAR_ERR_STATUS(can, flag)		CAN_CLearErrorStatus(flag)
#define BEE_CAN_GET_ERR_PASSIVE_STATUS(can)		CAN_GetErrorPassiveStatus()
#define BEE_CAN_GET_ERR_WARNING_STATUS(can)		CAN_GetErrorWarningStatus()
#define BEE_CAN_SET_TEST_MODE(can, mode)		CAN_SetTestMode(mode)
#define BEE_CAN_AUTO_RE_TX_CMD(can, state)		CAN_AutoReTxCmd(state)
#define BEE_CAN_SET_TIMING(can, timing)			CAN_SetTiming(timing)
#define BEE_CAN_SET_MSG_BUF_TX_MODE(can, ...)		CAN_SetMsgBufTxMode(__VA_ARGS__)
#define BEE_CAN_SET_MSG_BUF_RX_MODE(can, ...)		CAN_SetMsgBufRxMode(__VA_ARGS__)
#define BEE_CAN_GET_MSG_BUF_INFO(can, ...)		CAN_GetMsgBufInfo(__VA_ARGS__)
#define BEE_CAN_GET_RAM_DATA(can, ...)			CAN_GetRamData(__VA_ARGS__)
#define BEE_CAN_MB_TX_INT_CONFIG(can, ...)		CAN_MBTxINTConfig(__VA_ARGS__)
#define BEE_CAN_MB_RX_INT_CONFIG(can, ...)		CAN_MBRxINTConfig(__VA_ARGS__)
#define BEE_CAN_GET_MB_TX_DONE_FLAG(can, ...)		CAN_GetMBnTxDoneFlag(__VA_ARGS__)
#define BEE_CAN_CLEAR_MB_TX_DONE_FLAG(can, ...)		CAN_ClearMBnTxDoneFlag(__VA_ARGS__)
#define BEE_CAN_GET_MB_TX_ERR_FLAG(can, ...)		CAN_GetMBnTxErrorFlag(__VA_ARGS__)
#define BEE_CAN_CLEAR_MB_TX_ERR_FLAG(can, ...)		CAN_ClearMBnTxErrorFlag(__VA_ARGS__)
#define BEE_CAN_CLEAR_MB_RX_DONE_FLAG(can, ...)		CAN_ClearMBnRxDoneFlag(__VA_ARGS__)
#define BEE_CAN_GET_MB_TX_REQ_FLAG(can, ...)		CAN_GetMBnStatusTxReqFlag(__VA_ARGS__)
#define BEE_CAN_GET_MB_TX_FINISH_FLAG(can, ...)		CAN_GetMBnStatusTxFinishFlag(__VA_ARGS__)
#define BEE_CAN_GET_MB_RX_VALID_FLAG(can, ...)		CAN_GetMBnStatusRxValidFlag(__VA_ARGS__)

#elif defined(CONFIG_SOC_SERIES_RTL87X2J)
#define BEE_CAN_CMD(can, state)				CAN_Cmd(can, state)
#define BEE_CAN_INIT(can, init)				CAN_Init(can, init)
#define BEE_CAN_STRUCT_INIT(init)			CAN_StructInit(init)
#define BEE_CAN_INT_CONFIG(can, flags, state)		CAN_INTConfig(can, flags, state)
#define BEE_CAN_GET_INT_STATUS(can, flag)		CAN_GetINTStatus(can, flag)
#define BEE_CAN_CLEAR_INT_PENDING_BIT(can, flag)	CAN_ClearINTPendingBit(can, flag)
#define BEE_CAN_GET_BUS_STATE(can)			CAN_GetBusState(can)
#define BEE_CAN_GET_RAM_STATE(can)			CAN_GetRamState(can)
#define BEE_CAN_GET_ERR_STATUS(can, flag)		CAN_GetErrorStatus(can, flag)
#define BEE_CAN_CLEAR_ERR_STATUS(can, flag)		CAN_CLearErrorStatus(can, flag)
#define BEE_CAN_GET_ERR_PASSIVE_STATUS(can)		CAN_GetErrorPassiveStatus(can)
#define BEE_CAN_GET_ERR_WARNING_STATUS(can)		CAN_GetErrorWarningStatus(can)
#define BEE_CAN_SET_TEST_MODE(can, mode)		CAN_SetTestMode(can, mode)
#define BEE_CAN_AUTO_RE_TX_CMD(can, state)		CAN_AutoReTxCmd(can, state)
#define BEE_CAN_SET_TIMING(can, timing)			CAN_SetTiming(can, timing)
#define BEE_CAN_SET_MSG_BUF_TX_MODE(can, ...)		CAN_SetMsgBufTxMode(can, __VA_ARGS__)
#define BEE_CAN_SET_MSG_BUF_RX_MODE(can, ...)		CAN_SetMsgBufRxMode(can, __VA_ARGS__)
#define BEE_CAN_GET_MSG_BUF_INFO(can, ...)		CAN_GetMsgBufInfo(can, __VA_ARGS__)
#define BEE_CAN_GET_RAM_DATA(can, ...)			CAN_GetRamData(can, __VA_ARGS__)
#define BEE_CAN_MB_TX_INT_CONFIG(can, ...)		CAN_MBTxINTConfig(can, __VA_ARGS__)
#define BEE_CAN_MB_RX_INT_CONFIG(can, ...)		CAN_MBRxINTConfig(can, __VA_ARGS__)
#define BEE_CAN_GET_MB_TX_DONE_FLAG(can, ...)		CAN_GetMBnTxDoneFlag(can, __VA_ARGS__)
#define BEE_CAN_CLEAR_MB_TX_DONE_FLAG(can, ...)		CAN_ClearMBnTxDoneFlag(can, __VA_ARGS__)
#define BEE_CAN_GET_MB_TX_ERR_FLAG(can, ...)		CAN_GetMBnTxErrorFlag(can, __VA_ARGS__)
#define BEE_CAN_CLEAR_MB_TX_ERR_FLAG(can, ...)		CAN_ClearMBnTxErrorFlag(can, __VA_ARGS__)
#define BEE_CAN_CLEAR_MB_RX_DONE_FLAG(can, ...)		CAN_ClearMBnRxDoneFlag(can, __VA_ARGS__)
#define BEE_CAN_GET_MB_TX_REQ_FLAG(can, ...)		CAN_GetMBnStatusTxReqFlag(can, __VA_ARGS__)
#define BEE_CAN_GET_MB_TX_FINISH_FLAG(can, ...)                                                    \
	CAN_GetMBnStatusTxFinishFlag(can, __VA_ARGS__)
#define BEE_CAN_GET_MB_RX_VALID_FLAG(can, ...)                                                     \
	CAN_GetMBnStatusRxValidFlag(can, __VA_ARGS__)

#endif

/* Interval of polling for the end of an automatic bus-off recovery */
#define CAN_BEE_RECOVERY_POLL K_MSEC(10)

/*
 * The CAN HAL lacks a few accessors the driver needs. The register layout is
 * identical across Bee SoC series, so they are implemented here directly.
 */
#define CAN_CTL_BUS_ON_REQ		BIT(1)
#define CAN_ERR_CNT_STS_TEC_MASK	GENMASK(8, 0)
#define CAN_ERR_CNT_STS_REC_MASK	GENMASK(24, 16)
#define CAN_ERR_CNT_STS_BUS_OFF		BIT(29)
#define CAN_RAM_CMD_ACC_NUM_MASK	GENMASK(7, 0)
#define CAN_RAM_CMD_START		BIT(31)

/*
 * On entering bus-off the controller sets the bus-off flag and clears the
 * error-passive flag about 30 us before bus_on_state drops, so check both.
 */
static inline bool can_bee_is_bus_off(CAN_TypeDef *can)
{
	return (can->CAN_ERR_CNT_STS & CAN_ERR_CNT_STS_BUS_OFF) != 0U ||
	       BEE_CAN_GET_BUS_STATE(can) != CAN_BUS_STATE_ON;
}

/*
 * The controller clears bus_on_req on bus-off and stays bus-off until it is
 * set again, which CAN_Cmd(ENABLE) does. That starts the recovery: once the
 * controller has seen 128 occurrences of 11 recessive bits it resets both
 * error counters and rejoins the bus, and bus_on_state turns on.
 */
static inline bool can_bee_bus_on_requested(CAN_TypeDef *can)
{
	return (can->CAN_CTL & CAN_CTL_BUS_ON_REQ) != 0U;
}

static inline uint8_t can_bee_get_tx_err_cnt(CAN_TypeDef *can)
{
	return MIN(FIELD_GET(CAN_ERR_CNT_STS_TEC_MASK, can->CAN_ERR_CNT_STS), UINT8_MAX);
}

static inline uint8_t can_bee_get_rx_err_cnt(CAN_TypeDef *can)
{
	return MIN(FIELD_GET(CAN_ERR_CNT_STS_REC_MASK, can->CAN_ERR_CNT_STS), UINT8_MAX);
}

struct can_bee_mb_tx_data {
	uint8_t idx;
	bool is_busy;
	int status;
	can_tx_callback_t tx_callback;
	void *user_data;
#if defined(CONFIG_SOC_SERIES_RTL87X2G)
	/* Queued in software */
	bool is_pending;
	struct can_frame frame;
#endif
};

struct can_bee_mb_rx_data {
	uint8_t idx;
	bool is_busy;
	can_rx_callback_t rx_callback;
	void *user_data;
	CANRxFrame_TypeDef rx_frame_type;
};

struct can_bee_data {
	struct can_driver_data common;
	const struct device *dev;
	struct k_mutex inst_mutex;
	struct k_sem tx_int_sem;
	struct k_work_delayable recovery_work;
	CAN_InitTypeDef init_struct;
	enum can_state state;
};

struct can_bee_config {
	const struct can_driver_config common;
	const struct pinctrl_dev_config *pcfg;
	CAN_TypeDef *can;
	struct can_bee_mb_tx_data *tx_mb_list;
	struct can_bee_mb_rx_data *rx_mb_list;
	uint8_t tx_msg_buf_num;
	uint8_t rx_msg_buf_num;
	uint8_t rx_timestamp_prescaler;
	uint16_t clkid;
	void (*irq_config_func)(void);
};

static void can_bee_wait_ram_state(CAN_TypeDef *can)
{
	WAIT_FOR(BEE_CAN_GET_RAM_STATE(can) == CAN_RAM_STATE_IDLE, 100000,
		 k_busy_wait(1));
}

static void can_bee_disable_msg_buf(CAN_TypeDef *can, uint8_t msg_buf_id)
{
	/* Start a RAM access with can_ram_buffer_en cleared to release the buffer */
	can->CAN_RAM_CMD = CAN_RAM_CMD_START | FIELD_PREP(CAN_RAM_CMD_ACC_NUM_MASK, msg_buf_id);
	can_bee_wait_ram_state(can);
}

static int can_bee_check_bus_on(CAN_TypeDef *can, uint32_t timeout)
{
	return WAIT_FOR(BEE_CAN_GET_BUS_STATE(can) == CAN_BUS_STATE_ON, timeout,
			k_busy_wait(1))
		       ? 0
		       : -EAGAIN;
}

static void can_bee_tx_complete_with_status(const struct device *dev, int mb_list_idx, int status)
{
	const struct can_bee_config *cfg = dev->config;
	struct can_bee_data *data = dev->data;
	struct can_bee_mb_tx_data *mb = &cfg->tx_mb_list[mb_list_idx];
	can_tx_callback_t callback;
	void *user_data;

	if (!mb->is_busy) {
		return;
	}

	callback = mb->tx_callback;
	user_data = mb->user_data;

	mb->status = status;
	mb->is_busy = false;
#if defined(CONFIG_SOC_SERIES_RTL87X2G)
	mb->is_pending = false;
#endif
	mb->tx_callback = NULL;
	mb->user_data = NULL;

	k_sem_give(&data->tx_int_sem);

	if (callback != NULL) {
		callback(dev, status, user_data);
	}
}

/*
 * A TX request survives bus-off, so the controller would resend the frame once
 * back on the bus. Release every TX buffer and fail the frames still queued.
 * Called with the CAN interrupts disabled, or from the ISR.
 */
static void can_bee_tx_abort_all(const struct device *dev, int status)
{
	const struct can_bee_config *cfg = dev->config;

	for (uint8_t i = 0; i < cfg->tx_msg_buf_num; i++) {
		can_bee_disable_msg_buf(cfg->can, cfg->tx_mb_list[i].idx);
		can_bee_tx_complete_with_status(dev, i, status);
	}
}

static void can_bee_rx_complete(const struct device *dev, int mb_list_idx)
{
	const struct can_bee_config *cfg = dev->config;
	struct can_bee_mb_rx_data *mb = &cfg->rx_mb_list[mb_list_idx];
	CANMsgBufInfo_TypeDef mb_info;
	__maybe_unused CAN_TypeDef *can = cfg->can;
	struct can_frame frame = {0};
	can_rx_callback_t callback;
	void *user_data;

	callback = mb->rx_callback;
	user_data = mb->user_data;

	if (!mb->is_busy || callback == NULL) {
		return;
	}

	BEE_CAN_GET_MSG_BUF_INFO(can, mb->idx, &mb_info);
	BEE_CAN_GET_RAM_DATA(can, mb_info.data_length, frame.data);

	frame.dlc = mb_info.data_length;
	frame.flags =
		(mb_info.rtr_bit ? CAN_FRAME_RTR : 0U) | (mb_info.ide_bit ? CAN_FRAME_IDE : 0U);
	if (mb_info.ide_bit != 0U) {
		frame.id = (mb_info.standard_frame_id << CAN_STD_FRAME_ID_POS) |
			   mb_info.extend_frame_id;
	} else {
		frame.id = mb_info.standard_frame_id;
	}

#if CONFIG_CAN_RX_TIMESTAMP
	frame.timestamp = mb_info.rx_timestamp;
#endif

	callback(dev, &frame, user_data);
}

static int can_bee_get_capabilities(const struct device *dev, can_mode_t *cap)
{
	const struct can_bee_config *cfg = dev->config;

	*cap = CAN_MODE_NORMAL | CAN_MODE_LOOPBACK | CAN_MODE_LISTENONLY | CAN_MODE_ONE_SHOT;

	/* Bus-off recovery needs the pads, an instance without pinctrl can't leave bus-off */
	if (IS_ENABLED(CONFIG_CAN_MANUAL_RECOVERY_MODE) && cfg->pcfg != NULL) {
		*cap |= CAN_MODE_MANUAL_RECOVERY;
	}

	return 0;
}

static int can_bee_get_state(const struct device *dev, enum can_state *state,
			     struct can_bus_err_cnt *err_cnt)
{
	const struct can_bee_config *cfg = dev->config;
	struct can_bee_data *data = dev->data;
	__maybe_unused CAN_TypeDef *can = cfg->can;

	if (state != NULL) {
		if (!data->common.started) {
			*state = CAN_STATE_STOPPED;
		} else if (can_bee_is_bus_off(can)) {
			*state = CAN_STATE_BUS_OFF;
		} else if (BEE_CAN_GET_ERR_PASSIVE_STATUS(can)) {
			*state = CAN_STATE_ERROR_PASSIVE;
		} else if (BEE_CAN_GET_ERR_WARNING_STATUS(can)) {
			*state = CAN_STATE_ERROR_WARNING;
		} else {
			*state = CAN_STATE_ERROR_ACTIVE;
		}
	}

	if (err_cnt != NULL) {
		err_cnt->tx_err_cnt = can_bee_get_tx_err_cnt(can);
		err_cnt->rx_err_cnt = can_bee_get_rx_err_cnt(can);
	}

	return 0;
}

static void can_bee_update_state(const struct device *dev)
{
	struct can_bee_data *data = dev->data;
	struct can_bus_err_cnt err_cnt;
	enum can_state state;
	can_state_change_callback_t cb;
	void *user_data;
	unsigned int key;

	/*
	 * Both threads and the ISR report state changes, so read, compare and
	 * report in one go to keep a change from being reported twice or out of order
	 */
	key = irq_lock();

	can_bee_get_state(dev, &state, &err_cnt);

	if (state == data->state) {
		goto unlock;
	}

	data->state = state;

	cb = data->common.state_change_cb;
	user_data = data->common.state_change_cb_user_data;

	if (cb != NULL) {
		cb(dev, state, err_cnt, user_data);
	}

unlock:
	irq_unlock(key);
}

static void can_bee_apply_rx_filters_locked(const struct device *dev)
{
	const struct can_bee_config *cfg = dev->config;
	__maybe_unused CAN_TypeDef *can = cfg->can;

	for (uint8_t i = 0; i < cfg->rx_msg_buf_num; i++) {
		if (!cfg->rx_mb_list[i].is_busy) {
			continue;
		}

		BEE_CAN_SET_MSG_BUF_RX_MODE(can, &cfg->rx_mb_list[i].rx_frame_type);
		can_bee_wait_ram_state(can);

		BEE_CAN_MB_RX_INT_CONFIG(can, cfg->rx_mb_list[i].rx_frame_type.msg_buf_id, ENABLE);
	}
}

static int can_bee_start(const struct device *dev)
{
	const struct can_bee_config *cfg = dev->config;
	struct can_bee_data *data = dev->data;
	int ret = 0;

	__maybe_unused CAN_TypeDef *can = cfg->can;

	k_mutex_lock(&data->inst_mutex, K_FOREVER);

	if (data->common.started) {
		ret = -EALREADY;
		goto unlock;
	}

	if (cfg->common.phy != NULL) {
		ret = can_transceiver_enable(cfg->common.phy, true);
		if (ret != 0) {
			LOG_ERR("Failed to enable CAN transceiver (err %d)", ret);
			goto unlock;
		}
	}

	BEE_CAN_INIT(can, &data->init_struct);

	BEE_CAN_CMD(can, ENABLE);

	ret = can_bee_check_bus_on(can, 100000);
	if (ret < 0) {
		LOG_ERR("CAN bus off");
		ret = -EIO;
		goto disable_ctrl;
	}

	can_bee_apply_rx_filters_locked(dev);

	BEE_CAN_INT_CONFIG(can,
			   (CAN_BUS_OFF_INT | CAN_ERROR_INT | CAN_RX_INT | CAN_TX_INT), ENABLE);

	CAN_STATS_RESET(dev);

	data->common.started = true;

	goto unlock;

disable_ctrl:
	BEE_CAN_CMD(can, DISABLE);

	if (cfg->common.phy != NULL) {
		(void)can_transceiver_disable(cfg->common.phy);
	}

unlock:
	k_mutex_unlock(&data->inst_mutex);

	can_bee_update_state(dev);

	return ret;
}

static int can_bee_stop(const struct device *dev)
{
	const struct can_bee_config *cfg = dev->config;
	struct can_bee_data *data = dev->data;
	int ret = 0;

	__maybe_unused CAN_TypeDef *can = cfg->can;

	k_mutex_lock(&data->inst_mutex, K_FOREVER);

	if (!data->common.started) {
		ret = -EALREADY;
		goto unlock;
	}

	BEE_CAN_INT_CONFIG(can,
			   (CAN_BUS_OFF_INT | CAN_ERROR_INT | CAN_RX_INT | CAN_TX_INT), DISABLE);

	/* A handler already running sees the controller stopped and bails out */
	(void)k_work_cancel_delayable(&data->recovery_work);

	for (uint8_t i = 0; i < cfg->rx_msg_buf_num; i++) {
		if (!cfg->rx_mb_list[i].is_busy) {
			continue;
		}

		can_bee_disable_msg_buf(can, cfg->rx_mb_list[i].idx);

		BEE_CAN_MB_RX_INT_CONFIG(can, cfg->rx_mb_list[i].idx, DISABLE);
	}

	can_bee_tx_abort_all(dev, -ENETDOWN);

	BEE_CAN_CMD(can, DISABLE);

	if (cfg->common.phy != NULL) {
		ret = can_transceiver_disable(cfg->common.phy);
		if (ret != 0) {
			LOG_ERR("Failed to disable CAN transceiver (err %d)", ret);
			goto unlock;
		}
	}

	data->common.started = false;

unlock:
	k_mutex_unlock(&data->inst_mutex);

	can_bee_update_state(dev);

	return ret;
}

static int can_bee_set_mode(const struct device *dev, can_mode_t mode)
{
	const struct can_bee_config *cfg = dev->config;
	struct can_bee_data *data = dev->data;
	__maybe_unused CAN_TypeDef *can = cfg->can;
	can_mode_t supported;
	CAN_InitTypeDef *init_struct = &data->init_struct;
	int ret = 0;

	LOG_DBG("[%s] dev %s mode 0x%x", __func__, dev->name, mode);

	(void)can_bee_get_capabilities(dev, &supported);

	if ((mode & ~supported) != 0U) {
		LOG_ERR("Unsupported mode: 0x%08x", mode);
		return -ENOTSUP;
	}

	k_mutex_lock(&data->inst_mutex, K_FOREVER);

	if (data->common.started) {
		ret = -EBUSY;
		goto unlock;
	}

	if ((mode & CAN_MODE_LOOPBACK) != 0U) {
		init_struct->CAN_TestModeSel = CAN_TEST_MODE_INT_LOOPBACK;
	} else if ((mode & CAN_MODE_LISTENONLY) != 0U) {
		init_struct->CAN_TestModeSel = CAN_TEST_MODE_SILENCE;
	} else {
		init_struct->CAN_TestModeSel = CAN_TEST_MODE_NONE;
	}

	BEE_CAN_SET_TEST_MODE(can, init_struct->CAN_TestModeSel);

	init_struct->CAN_AutoReTxEn = ((mode & CAN_MODE_ONE_SHOT) == 0U);
	BEE_CAN_AUTO_RE_TX_CMD(can, init_struct->CAN_AutoReTxEn);

	data->common.mode = mode;

unlock:
	k_mutex_unlock(&data->inst_mutex);

	return ret;
}

static int can_bee_set_timing(const struct device *dev, const struct can_timing *timing)
{
	const struct can_bee_config *cfg = dev->config;
	struct can_bee_data *data = dev->data;
	__maybe_unused CAN_TypeDef *can = cfg->can;
	CAN_InitTypeDef *init_struct = &data->init_struct;
	int ret = 0;

	k_mutex_lock(&data->inst_mutex, K_FOREVER);

	if (data->common.started) {
		ret = -EBUSY;
		goto unlock;
	}

	init_struct->CAN_BitTiming.b.can_brp = timing->prescaler - 1U;
	init_struct->CAN_BitTiming.b.can_sjw = timing->sjw;
	init_struct->CAN_BitTiming.b.can_tseg1 = timing->phase_seg1 - 1U;
	init_struct->CAN_BitTiming.b.can_tseg2 = timing->phase_seg2 - 1U;

	BEE_CAN_SET_TIMING(can, &init_struct->CAN_BitTiming);

unlock:
	k_mutex_unlock(&data->inst_mutex);

	return ret;
}

#ifdef CONFIG_CAN_MANUAL_RECOVERY_MODE
static int can_bee_recover(const struct device *dev, k_timeout_t timeout)
{
	const struct can_bee_config *cfg = dev->config;
	struct can_bee_data *data = dev->data;
	__maybe_unused CAN_TypeDef *can = cfg->can;
	k_timepoint_t end = sys_timepoint_calc(timeout);
	int ret = 0;

	if (cfg->pcfg == NULL) {
		return -ENOSYS;
	}

	k_mutex_lock(&data->inst_mutex, K_FOREVER);

	if (!data->common.started) {
		ret = -ENETDOWN;
		goto unlock;
	}

	if ((data->common.mode & CAN_MODE_MANUAL_RECOVERY) == 0U) {
		ret = -ENOTSUP;
		goto unlock;
	}

	if (!can_bee_is_bus_off(can)) {
		goto unlock;
	}

	BEE_CAN_INT_CONFIG(can,
			   (CAN_BUS_OFF_INT | CAN_ERROR_INT | CAN_RX_INT | CAN_TX_INT), DISABLE);

	/*
	 * Release the TX buffers in case the bus-off interrupt is still pending.
	 * Don't toggle can_en to recover: disabling the controller clears both
	 * error counters and it then rejoins at once, skipping the recovery
	 * sequence the CAN protocol requires.
	 */
	can_bee_tx_abort_all(dev, -ENETUNREACH);
	BEE_CAN_CMD(can, ENABLE);

	while (can_bee_is_bus_off(can)) {
		if (sys_timepoint_expired(end)) {
			ret = -EAGAIN;
			break;
		}

		k_msleep(1);
	}

	/*
	 * The bus-off flag clears when the recovery sequence completes, about
	 * 300 us before bus_on_state turns on, so let a recovery that has just
	 * completed finish. Otherwise clear bus_on_req, which aborts the
	 * recovery: the controller stays bus-off and the next call starts the
	 * recovery sequence over.
	 */
	if (ret == -EAGAIN) {
		if ((can->CAN_ERR_CNT_STS & CAN_ERR_CNT_STS_BUS_OFF) == 0U &&
		    WAIT_FOR(!can_bee_is_bus_off(can), 1000, k_busy_wait(1))) {
			ret = 0;
		} else {
			can->CAN_CTL &= ~CAN_CTL_BUS_ON_REQ;
		}
	}

	/*
	 * Report error-active before a new bus-off can fire, or the ISR would see
	 * the stale bus-off state and drop the callback for that new bus-off
	 */
	can_bee_update_state(dev);

	BEE_CAN_INT_CONFIG(can,
			   (CAN_BUS_OFF_INT | CAN_ERROR_INT | CAN_RX_INT | CAN_TX_INT), ENABLE);

unlock:
	k_mutex_unlock(&data->inst_mutex);

	can_bee_update_state(dev);

	return ret;
}
#endif /* CONFIG_CAN_MANUAL_RECOVERY_MODE */

static int can_bee_request_message_buffer_locked(const struct device *dev, bool is_tx)
{
	const struct can_bee_config *cfg = dev->config;
	uint8_t mb_num;
	uint8_t i;

	if (is_tx) {
		mb_num = cfg->tx_msg_buf_num;
		for (i = 0; i < mb_num; i++) {
			if (!cfg->tx_mb_list[i].is_busy) {
				return i;
			}
		}
	} else {
		mb_num = cfg->rx_msg_buf_num;
		for (i = 0; i < mb_num; i++) {
			if (!cfg->rx_mb_list[i].is_busy) {
				return i;
			}
		}
	}

	return -EAGAIN;
}

/* Called with IRQs locked or from the ISR */
static int can_bee_tx_write(const struct device *dev, uint8_t msg_buf_id,
			    const struct can_frame *frame)
{
	const struct can_bee_config *cfg = dev->config;
	__maybe_unused CAN_TypeDef *can = cfg->can;
	CANTxFrame_TypeDef tx_frame_type;
	CANError_TypeDef tx_error;

	if ((frame->flags & CAN_FRAME_IDE) != 0U) {
		tx_frame_type.frame_type =
			(frame->flags & CAN_FRAME_RTR) ? CAN_EXT_REMOTE_FRAME : CAN_EXT_DATA_FRAME;
		tx_frame_type.standard_frame_id =
			(frame->id >> CAN_STD_FRAME_ID_POS) & CAN_STAND_FRAME_ID_MAX_VALUE;
		tx_frame_type.extend_frame_id = frame->id & CAN_EXTEND_FRAME_ID_MAX_VALUE;
	} else {
		tx_frame_type.frame_type =
			(frame->flags & CAN_FRAME_RTR) ? CAN_STD_REMOTE_FRAME : CAN_STD_DATA_FRAME;
		tx_frame_type.standard_frame_id = frame->id & CAN_STAND_FRAME_ID_MAX_VALUE;
		tx_frame_type.extend_frame_id = 0;
	}

	tx_frame_type.msg_buf_id = msg_buf_id;
	tx_frame_type.auto_reply_bit = DISABLE;

	tx_error = BEE_CAN_SET_MSG_BUF_TX_MODE(can, &tx_frame_type, frame->data, frame->dlc);
	can_bee_wait_ram_state(can);

	if (tx_error != CAN_NO_ERR) {
		return -EIO;
	}

	BEE_CAN_MB_TX_INT_CONFIG(can, msg_buf_id, ENABLE);

	return 0;
}

#if defined(CONFIG_SOC_SERIES_RTL87X2G)
/*
 * RTL87X2G: a buffer RAM access near the end of a transmission can leave the
 * TX request set and resend the frame, so only one TX buffer is in hardware.
 */
static bool can_bee_tx_in_progress(const struct can_bee_config *cfg)
{
	for (uint8_t i = 0; i < cfg->tx_msg_buf_num; i++) {
		if (cfg->tx_mb_list[i].is_busy && !cfg->tx_mb_list[i].is_pending) {
			return true;
		}
	}

	return false;
}

/* Called from the ISR */
static void can_bee_tx_write_next(const struct device *dev)
{
	const struct can_bee_config *cfg = dev->config;

	if (can_bee_tx_in_progress(cfg)) {
		return;
	}

	/* Lowest buffer first */
	for (uint8_t i = 0; i < cfg->tx_msg_buf_num; i++) {
		struct can_bee_mb_tx_data *mb = &cfg->tx_mb_list[i];

		if (!mb->is_pending) {
			continue;
		}

		mb->is_pending = false;

		if (can_bee_tx_write(dev, mb->idx, &mb->frame) == 0) {
			return;
		}

		can_bee_tx_complete_with_status(dev, i, -EIO);
	}
}
#endif /* CONFIG_SOC_SERIES_RTL87X2G */

static int can_bee_send(const struct device *dev, const struct can_frame *frame,
			k_timeout_t timeout, can_tx_callback_t callback, void *user_data)
{
	const struct can_bee_config *cfg = dev->config;
	struct can_bee_data *data = dev->data;
	__maybe_unused CAN_TypeDef *can = cfg->can;
	struct can_bee_mb_tx_data *mb;
	bool queued = false;
	unsigned int key;
	int mb_list_idx;
	int ret = 0;

	LOG_DBG("sending %d bytes %s frame on %s: %s id: 0x%x", frame->dlc,
		(frame->flags & CAN_FRAME_RTR) ? "remote" : "data", dev->name,
		(frame->flags & CAN_FRAME_IDE) ? "extended" : "standard", frame->id);

	if ((frame->flags & CAN_FRAME_IDE) != 0U) {
		if ((frame->id & ~CAN_EXT_ID_MASK) != 0U) {
			return -EINVAL;
		}
	} else if ((frame->id & ~CAN_STD_ID_MASK) != 0U) {
		return -EINVAL;
	}

	if (frame->dlc > CAN_MAX_DLC) {
		LOG_ERR("DLC (%d) exceeds maximum (%d)", frame->dlc, CAN_MAX_DLC);
		return -EINVAL;
	}

	if ((frame->flags & ~(CAN_FRAME_IDE | CAN_FRAME_RTR)) != 0U) {
		LOG_ERR("Unsupported CAN frame flags (0x%x)", frame->flags);
		return -ENOTSUP;
	}

	if (k_sem_take(&data->tx_int_sem, timeout) != 0) {
		LOG_DBG("Failed to acquire TX mailbox semaphore");
		return -EAGAIN;
	}

	k_mutex_lock(&data->inst_mutex, K_FOREVER);

	if (!data->common.started) {
		LOG_ERR("CAN controller is not started");
		ret = -ENETDOWN;
		goto fail;
	}

	mb_list_idx = can_bee_request_message_buffer_locked(dev, true);
	if (mb_list_idx < 0) {
		LOG_ERR("There is no free CAN TX message buffer");
		ret = -EAGAIN;
		goto fail;
	}

	mb = &cfg->tx_mb_list[mb_list_idx];

	/*
	 * The bus-off ISR releases every TX buffer, so check for bus-off and
	 * queue the frame with the ISR held off: a frame is then either refused
	 * or failed by the ISR, never left queued in bus-off. This also keeps
	 * the ISR from using the RAM access registers halfway through.
	 */
	key = irq_lock();

	if (can_bee_is_bus_off(can)) {
		irq_unlock(key);
		LOG_ERR("CAN bus off");
		ret = -ENETUNREACH;
		goto fail;
	}

#if defined(CONFIG_SOC_SERIES_RTL87X2G)
	/* Written later by the ISR */
	queued = can_bee_tx_in_progress(cfg);
	mb->is_pending = queued;
	if (queued) {
		mb->frame = *frame;
	}
#endif

	if (!queued && can_bee_tx_write(dev, mb->idx, frame) != 0) {
		irq_unlock(key);
		LOG_ERR("Failed to configure CAN TX mailbox");
		ret = -EIO;
		goto fail;
	}

	mb->tx_callback = callback;
	mb->user_data = user_data;
	mb->status = 0;
	mb->is_busy = true;

	irq_unlock(key);

	k_mutex_unlock(&data->inst_mutex);

	return 0;

fail:

	k_mutex_unlock(&data->inst_mutex);
	k_sem_give(&data->tx_int_sem);

	return ret;
}

static int can_bee_add_rx_filter(const struct device *dev, can_rx_callback_t callback,
				 void *user_data, const struct can_filter *filter)
{
	const struct can_bee_config *cfg = dev->config;
	struct can_bee_data *data = dev->data;
	__maybe_unused CAN_TypeDef *can = cfg->can;
	CANRxFrame_TypeDef rx_frame_type = {0};
	CANError_TypeDef rx_error;
	unsigned int key;
	int mb_list_idx;

	LOG_DBG("[%s] filter->id=0x%x, filter->flags=0x%x, filter->mask=0x%x", __func__, filter->id,
		filter->flags, filter->mask);

	if (callback == NULL) {
		return -EINVAL;
	}

	if ((filter->flags & ~CAN_FILTER_IDE) != 0U) {
		LOG_ERR("Unsupported CAN filter flags 0x%02x", filter->flags);
		return -ENOTSUP;
	}

	if ((filter->flags & CAN_FILTER_IDE) != 0U) {
		if ((filter->id & ~CAN_EXT_ID_MASK) != 0U ||
		    (filter->mask & ~CAN_EXT_ID_MASK) != 0U) {
			return -EINVAL;
		}
	} else {
		if ((filter->id & ~CAN_STD_ID_MASK) != 0U ||
		    (filter->mask & ~CAN_STD_ID_MASK) != 0U) {
			return -EINVAL;
		}
	}

	k_mutex_lock(&data->inst_mutex, K_FOREVER);

	mb_list_idx = can_bee_request_message_buffer_locked(dev, false);
	if (mb_list_idx < 0) {
		LOG_ERR("There is no free CAN RX filter");
		mb_list_idx = -ENOSPC;
		goto unlock;
	}

	rx_frame_type.msg_buf_id = cfg->rx_mb_list[mb_list_idx].idx;
/*
 * The CAN RX filter mask polarity differs between SoCs:
 * - RTL87X2J: mask bit = 1 means "match", 0 means "don't care".
 * - RTL87X2G: mask bit = 0 means "match", 1 means "don't care" (inverted).
 */
#if defined(CONFIG_SOC_SERIES_RTL87X2J)
	rx_frame_type.frame_ide_mask = 1;
	rx_frame_type.frame_rtr_mask = !(IS_ENABLED(CONFIG_CAN_ACCEPT_RTR));
#elif defined(CONFIG_SOC_SERIES_RTL87X2G)
	rx_frame_type.frame_ide_mask = 0;
	rx_frame_type.frame_rtr_mask = IS_ENABLED(CONFIG_CAN_ACCEPT_RTR);
#endif
	rx_frame_type.frame_ide_bit = (filter->flags & CAN_FILTER_IDE) ? 1 : 0;
	rx_frame_type.frame_rtr_bit = 0;

	if (rx_frame_type.frame_ide_bit != 0U) {
		rx_frame_type.standard_frame_id =
			(filter->id >> CAN_STD_FRAME_ID_POS) & CAN_STAND_FRAME_ID_MAX_VALUE;
		rx_frame_type.extend_frame_id = filter->id & CAN_EXTEND_FRAME_ID_MAX_VALUE;
#if defined(CONFIG_SOC_SERIES_RTL87X2J)
		rx_frame_type.frame_id_mask = filter->mask & CAN_FRAME_ID_MASK_MAX_VALUE;
#elif defined(CONFIG_SOC_SERIES_RTL87X2G)
		rx_frame_type.frame_id_mask = ~(filter->mask & CAN_FRAME_ID_MASK_MAX_VALUE);
#endif
	} else {
		rx_frame_type.standard_frame_id = filter->id & CAN_STAND_FRAME_ID_MAX_VALUE;
		rx_frame_type.extend_frame_id = 0;
#if defined(CONFIG_SOC_SERIES_RTL87X2J)
		rx_frame_type.frame_id_mask =
			(filter->mask & CAN_STAND_FRAME_ID_MAX_VALUE) << CAN_STD_FRAME_ID_POS;
#elif defined(CONFIG_SOC_SERIES_RTL87X2G)
		rx_frame_type.frame_id_mask =
			~((filter->mask & CAN_STAND_FRAME_ID_MAX_VALUE) << CAN_STD_FRAME_ID_POS);
#endif
	}

	rx_frame_type.rx_dma_en = false;
	rx_frame_type.auto_reply_bit = false;
	rx_frame_type.rx_msg_buf_enable = true;

	if (data->common.started) {
		/* The ISR uses the RAM access registers too */
		key = irq_lock();
		rx_error = BEE_CAN_SET_MSG_BUF_RX_MODE(can, &rx_frame_type);
		can_bee_wait_ram_state(can);
		irq_unlock(key);

		if (rx_error != CAN_NO_ERR) {
			mb_list_idx = -EIO;
			goto unlock;
		}

		BEE_CAN_MB_RX_INT_CONFIG(can, rx_frame_type.msg_buf_id, ENABLE);
	}

	cfg->rx_mb_list[mb_list_idx].rx_frame_type = rx_frame_type;
	cfg->rx_mb_list[mb_list_idx].rx_callback = callback;
	cfg->rx_mb_list[mb_list_idx].user_data = user_data;
	cfg->rx_mb_list[mb_list_idx].is_busy = true;

unlock:
	k_mutex_unlock(&data->inst_mutex);

	return mb_list_idx;
}

static void can_bee_remove_rx_filter(const struct device *dev, int mb_list_idx)
{
	const struct can_bee_config *cfg = dev->config;
	struct can_bee_data *data = dev->data;
	__maybe_unused CAN_TypeDef *can = cfg->can;
	unsigned int key;

	if (mb_list_idx < 0 || mb_list_idx >= cfg->rx_msg_buf_num) {
		return;
	}

	k_mutex_lock(&data->inst_mutex, K_FOREVER);

	if (!cfg->rx_mb_list[mb_list_idx].is_busy) {
		goto unlock;
	}

	/* Release it before disabling so the RX ISR skips it */
	key = irq_lock();
	cfg->rx_mb_list[mb_list_idx].rx_callback = NULL;
	cfg->rx_mb_list[mb_list_idx].user_data = NULL;
	cfg->rx_mb_list[mb_list_idx].is_busy = false;
	irq_unlock(key);

	if (data->common.started) {
		key = irq_lock();
		can_bee_disable_msg_buf(can, cfg->rx_mb_list[mb_list_idx].idx);
		irq_unlock(key);

		BEE_CAN_MB_RX_INT_CONFIG(can, cfg->rx_mb_list[mb_list_idx].idx, DISABLE);
	}

	memset(&cfg->rx_mb_list[mb_list_idx].rx_frame_type, 0,
	       sizeof(cfg->rx_mb_list[mb_list_idx].rx_frame_type));

unlock:
	k_mutex_unlock(&data->inst_mutex);
}

static void can_bee_set_state_change_callback(const struct device *dev,
					      can_state_change_callback_t cb, void *user_data)
{
	struct can_bee_data *data = dev->data;
	unsigned int key = irq_lock();

	data->common.state_change_cb = cb;
	data->common.state_change_cb_user_data = user_data;
	irq_unlock(key);
}

static int can_bee_get_core_clock(const struct device *dev, uint32_t *rate)
{
	ARG_UNUSED(dev);

	*rate = CAN_SRC_CLOCK_HZ;

	return 0;
}

static int can_bee_get_max_filters(const struct device *dev, bool ide)
{
	const struct can_bee_config *cfg = dev->config;

	ARG_UNUSED(ide);

	return cfg->rx_msg_buf_num;
}

#ifdef CONFIG_CAN_STATS
static inline void can_bee_handle_error_stats(const struct device *dev)
{
	const struct can_bee_config *cfg = dev->config;
	__maybe_unused CAN_TypeDef *can = cfg->can;

	if (BEE_CAN_GET_ERR_STATUS(can, CAN_ERROR_ACK)) {
		BEE_CAN_CLEAR_ERR_STATUS(can, CAN_ERROR_ACK);
		CAN_STATS_ACK_ERROR_INC(dev);
	}

	if (BEE_CAN_GET_ERR_STATUS(can, CAN_ERROR_STUFF)) {
		BEE_CAN_CLEAR_ERR_STATUS(can, CAN_ERROR_STUFF);
		CAN_STATS_STUFF_ERROR_INC(dev);
	}

	if (BEE_CAN_GET_ERR_STATUS(can, CAN_ERROR_CRC)) {
		BEE_CAN_CLEAR_ERR_STATUS(can, CAN_ERROR_CRC);
		CAN_STATS_CRC_ERROR_INC(dev);
	}

	if (BEE_CAN_GET_ERR_STATUS(can, CAN_ERROR_FORM)) {
		BEE_CAN_CLEAR_ERR_STATUS(can, CAN_ERROR_FORM);
		CAN_STATS_FORM_ERROR_INC(dev);
	}

	if (BEE_CAN_GET_ERR_STATUS(can, CAN_ERROR_BIT1)) {
		BEE_CAN_CLEAR_ERR_STATUS(can, CAN_ERROR_BIT1);
		CAN_STATS_BIT1_ERROR_INC(dev);
	}

	if (BEE_CAN_GET_ERR_STATUS(can, CAN_ERROR_BIT0)) {
		BEE_CAN_CLEAR_ERR_STATUS(can, CAN_ERROR_BIT0);
		CAN_STATS_BIT0_ERROR_INC(dev);
	}
}
#endif /* CONFIG_CAN_STATS */

static inline void can_bee_handle_bus_off(const struct device *dev)
{
	const struct can_bee_config *cfg = dev->config;
	struct can_bee_data *data = dev->data;
	__maybe_unused CAN_TypeDef *can = cfg->can;

	BEE_CAN_CLEAR_INT_PENDING_BIT(can, CAN_BUS_OFF_INT_FLAG);

	can_bee_tx_abort_all(dev, -ENETUNREACH);

	/* In manual recovery mode can_recover() starts the recovery instead */
	if ((data->common.mode & CAN_MODE_MANUAL_RECOVERY) != 0U) {
		return;
	}

	/*
	 * bus_on_req is cleared shortly after the bus-off flag is set, so wait
	 * for that or setting it again would be lost. Rejoining the bus raises
	 * no interrupt, so the recovery work polls for it.
	 */
	(void)WAIT_FOR(!can_bee_bus_on_requested(can), 1000, k_busy_wait(1));
	BEE_CAN_CMD(can, ENABLE);

	k_work_reschedule(&data->recovery_work, CAN_BEE_RECOVERY_POLL);
}

static inline void can_bee_handle_tx_error(const struct device *dev)
{
	const struct can_bee_config *cfg = dev->config;
	struct can_bee_data *data = dev->data;
	__maybe_unused CAN_TypeDef *can = cfg->can;

	if (BEE_CAN_GET_ERR_STATUS(can, CAN_ERROR_TX)) {
		BEE_CAN_CLEAR_ERR_STATUS(can, CAN_ERROR_TX);

		for (uint8_t mb_list_idx = 0; mb_list_idx < cfg->tx_msg_buf_num; mb_list_idx++) {
			if (!BEE_CAN_GET_MB_TX_ERR_FLAG(can, cfg->tx_mb_list[mb_list_idx].idx)) {
				continue;
			}

			BEE_CAN_CLEAR_MB_TX_ERR_FLAG(can, cfg->tx_mb_list[mb_list_idx].idx);

			/*
			 * With automatic retransmission the controller keeps resending
			 * the frame until it is sent or the node goes bus-off, so only
			 * one-shot mode ends the transmission here.
			 */
			if ((data->common.mode & CAN_MODE_ONE_SHOT) != 0U) {
				cfg->tx_mb_list[mb_list_idx].status = -EIO;
				can_bee_tx_complete_with_status(
					dev, mb_list_idx, cfg->tx_mb_list[mb_list_idx].status);
			}
		}
	}
}

static inline void can_bee_handle_error(const struct device *dev)
{
	const struct can_bee_config *cfg = dev->config;
	__maybe_unused CAN_TypeDef *can = cfg->can;

	BEE_CAN_CLEAR_INT_PENDING_BIT(can, CAN_ERROR_INT_FLAG);

	if (BEE_CAN_GET_ERR_STATUS(can, CAN_ERROR_RX)) {
		BEE_CAN_CLEAR_ERR_STATUS(can, CAN_ERROR_RX);
	}

	can_bee_handle_tx_error(dev);

#ifdef CONFIG_CAN_STATS
	can_bee_handle_error_stats(dev);
#endif /* CONFIG_CAN_STATS */
}

static inline void can_bee_handle_rx(const struct device *dev)
{
	const struct can_bee_config *cfg = dev->config;
	__maybe_unused CAN_TypeDef *can = cfg->can;

	BEE_CAN_CLEAR_INT_PENDING_BIT(can, CAN_RX_INT_FLAG);

	for (uint8_t mb_list_idx = 0; mb_list_idx < cfg->rx_msg_buf_num; mb_list_idx++) {
		/* RX done can be missed, check the valid flag */
		if (BEE_CAN_GET_MB_RX_VALID_FLAG(can, cfg->rx_mb_list[mb_list_idx].idx) == SET) {
			BEE_CAN_CLEAR_MB_RX_DONE_FLAG(can, cfg->rx_mb_list[mb_list_idx].idx);
			can_bee_rx_complete(dev, mb_list_idx);
		}
	}
}

/* The buffer status keeps the TX finished state until the buffer is written again */
static bool can_bee_tx_finished(CAN_TypeDef *can, const struct can_bee_mb_tx_data *mb)
{
#if defined(CONFIG_SOC_SERIES_RTL87X2G)
	/* Not written yet, the status is from the previous frame */
	if (mb->is_pending) {
		return false;
	}
#endif

	return mb->is_busy && BEE_CAN_GET_MB_TX_REQ_FLAG(can, mb->idx) == RESET &&
	       BEE_CAN_GET_MB_TX_FINISH_FLAG(can, mb->idx) == SET;
}

static inline void can_bee_handle_tx(const struct device *dev)
{
	const struct can_bee_config *cfg = dev->config;
	__maybe_unused CAN_TypeDef *can = cfg->can;

	BEE_CAN_CLEAR_INT_PENDING_BIT(can, CAN_TX_INT_FLAG);

	for (uint8_t mb_list_idx = 0; mb_list_idx < cfg->tx_msg_buf_num; mb_list_idx++) {
		/* TX done can be missed, check the buffer status too */
		if (BEE_CAN_GET_MB_TX_DONE_FLAG(can, cfg->tx_mb_list[mb_list_idx].idx) ||
		    can_bee_tx_finished(can, &cfg->tx_mb_list[mb_list_idx])) {
			BEE_CAN_CLEAR_MB_TX_DONE_FLAG(can, cfg->tx_mb_list[mb_list_idx].idx);
#if defined(CONFIG_SOC_SERIES_RTL87X2G)
			/* Release a TX request left set */
			if (CAN_GetMBnStatusTxReqFlag(cfg->tx_mb_list[mb_list_idx].idx) == SET) {
				can_bee_disable_msg_buf(can, cfg->tx_mb_list[mb_list_idx].idx);
			}
#endif
			can_bee_tx_complete_with_status(dev, mb_list_idx,
							cfg->tx_mb_list[mb_list_idx].status);
		}
	}
}

static inline void can_bee_isr(const struct device *dev)
{
	const struct can_bee_config *cfg = dev->config;
	__maybe_unused CAN_TypeDef *can = cfg->can;

	if (BEE_CAN_GET_INT_STATUS(can, CAN_BUS_OFF_INT_FLAG)) {
		can_bee_handle_bus_off(dev);
	}

	if (BEE_CAN_GET_INT_STATUS(can, CAN_ERROR_INT_FLAG)) {
		can_bee_handle_error(dev);
	}

	if (BEE_CAN_GET_INT_STATUS(can, CAN_RX_INT_FLAG)) {
		can_bee_handle_rx(dev);
	}

	if (BEE_CAN_GET_INT_STATUS(can, CAN_TX_INT_FLAG)) {
		can_bee_handle_tx(dev);
	}

#if defined(CONFIG_SOC_SERIES_RTL87X2G)
	/* Write the next queued frame */
	can_bee_tx_write_next(dev);
#endif

	can_bee_update_state(dev);
}

/*
 * Waits for the automatic recovery started by the bus-off interrupt to
 * complete and reports error-active then, as rejoining the bus raises no
 * interrupt.
 */
static void can_bee_recovery_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct can_bee_data *data = CONTAINER_OF(dwork, struct can_bee_data, recovery_work);
	const struct device *dev = data->dev;
	const struct can_bee_config *cfg = dev->config;
	__maybe_unused CAN_TypeDef *can = cfg->can;
	unsigned int key;

	/* Don't block the system work queue on an API call in progress */
	if (k_mutex_lock(&data->inst_mutex, K_NO_WAIT) != 0) {
		k_work_schedule(dwork, CAN_BEE_RECOVERY_POLL);
		return;
	}

	/*
	 * Being canceled while waiting for the mutex reschedules the work, so
	 * the controller may have been stopped or even restarted in another mode
	 */
	if (!data->common.started || (data->common.mode & CAN_MODE_MANUAL_RECOVERY) != 0U) {
		goto unlock;
	}

	if (can_bee_is_bus_off(can)) {
		/*
		 * The bus-off interrupt failed to request bus-on, so do it here,
		 * unless the interrupt is pending for another bus-off
		 */
		key = irq_lock();
		if (!can_bee_bus_on_requested(can) &&
		    !BEE_CAN_GET_INT_STATUS(can, CAN_BUS_OFF_INT_FLAG)) {
			BEE_CAN_CMD(can, ENABLE);
		}
		irq_unlock(key);

		k_work_schedule(dwork, CAN_BEE_RECOVERY_POLL);
	}

unlock:
	k_mutex_unlock(&data->inst_mutex);

	can_bee_update_state(dev);
}

static int can_bee_init(const struct device *dev)
{
	const struct can_bee_config *cfg = dev->config;
	struct can_bee_data *data = dev->data;
	__maybe_unused CAN_TypeDef *can = cfg->can;
	struct can_timing timing = {0};
	CAN_InitTypeDef *init_struct = &data->init_struct;
	int ret;

	data->dev = dev;
	k_mutex_init(&data->inst_mutex);
	k_sem_init(&data->tx_int_sem, cfg->tx_msg_buf_num, cfg->tx_msg_buf_num);
	k_work_init_delayable(&data->recovery_work, can_bee_recovery_handler);

	for (uint8_t i = 0; i < cfg->tx_msg_buf_num; i++) {
		cfg->tx_mb_list[i].idx = i;
	}

	for (uint8_t i = 0; i < cfg->rx_msg_buf_num; i++) {
		cfg->rx_mb_list[i].idx = i + cfg->tx_msg_buf_num;
	}

	data->common.mode = CAN_MODE_NORMAL;
	data->state = CAN_STATE_STOPPED;

	if (cfg->common.phy != NULL && !device_is_ready(cfg->common.phy)) {
		LOG_ERR("CAN transceiver not ready");
		return -ENODEV;
	}

	/* Internal loopback needs no pads */
	if (cfg->pcfg != NULL) {
		ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
		if (ret < 0) {
			return ret;
		}
	}

	clock_control_on(BEE_CLOCK_CONTROLLER, (clock_control_subsys_t)&cfg->clkid);

	ret = can_calc_timing(dev, &timing, cfg->common.bitrate, cfg->common.sample_point);
	if (ret == -EINVAL) {
		LOG_ERR("Can't find timing for given parameters");
		return -EIO;
	}

	LOG_DBG("Presc: %d, SJW: %d, TS1: %d, TS2: %d", timing.prescaler, timing.sjw,
		timing.phase_seg1, timing.phase_seg2);

	BEE_CAN_STRUCT_INIT(init_struct);
	init_struct->CAN_AutoReTxEn = ENABLE;
	init_struct->CAN_ErrorWarnThd = 128;

#if CONFIG_CAN_RX_TIMESTAMP
	init_struct->CAN_TimeStamp.b.can_time_stamp_en = ENABLE;
	init_struct->CAN_TimeStamp.b.can_time_stamp_div = cfg->rx_timestamp_prescaler - 1U;
#endif /* CONFIG_CAN_RX_TIMESTAMP */

	init_struct->CAN_BitTiming.b.can_brp = timing.prescaler - 1U;
	init_struct->CAN_BitTiming.b.can_sjw = timing.sjw;
	init_struct->CAN_BitTiming.b.can_tseg1 = timing.phase_seg1 - 1U;
	init_struct->CAN_BitTiming.b.can_tseg2 = timing.phase_seg2 - 1U;

	BEE_CAN_INIT(can, init_struct);

#if defined(CONFIG_REALTEK_BEE_HAS_PCK600)
	CAN_ClockAutoModeCmd(can, ENABLE);
#endif

	cfg->irq_config_func();

	return 0;
}

static DEVICE_API(can, can_bee_driver_api) = {
	.get_capabilities = can_bee_get_capabilities,
	.start = can_bee_start,
	.stop = can_bee_stop,
	.set_mode = can_bee_set_mode,
	.set_timing = can_bee_set_timing,
	.send = can_bee_send,
	.add_rx_filter = can_bee_add_rx_filter,
	.remove_rx_filter = can_bee_remove_rx_filter,
	.get_state = can_bee_get_state,
#ifdef CONFIG_CAN_MANUAL_RECOVERY_MODE
	.recover = can_bee_recover,
#endif /* CONFIG_CAN_MANUAL_RECOVERY_MODE */
	.set_state_change_callback = can_bee_set_state_change_callback,
	.get_core_clock = can_bee_get_core_clock,
	.get_max_filters = can_bee_get_max_filters,
	/* clang-format off */
	.timing_min = {
			.sjw = 0x1,
			.prop_seg = 0x00,
			.phase_seg1 = 0x01,
			.phase_seg2 = 0x01,
			.prescaler = 0x01,
		},
	.timing_max = {
			.sjw = 0x08,
			.prop_seg = 0x00,
			.phase_seg1 = 0x100,
			.phase_seg2 = 0x100,
			.prescaler = 0x100,
		},
	/* clang-format on */
};

#define CAN_BEE_IRQ_INST(index)                                                                    \
	static void config_can_##index##_irq(void)                                                 \
	{                                                                                          \
		IRQ_CONNECT(DT_INST_IRQN(index), DT_INST_IRQ(index, priority), can_bee_isr,        \
			    DEVICE_DT_INST_GET(index), 0);                                         \
		irq_enable(DT_INST_IRQN(index));                                                   \
	}

#define CAN_BEE_MSG_BUF_INST(index)                                                                \
	BUILD_ASSERT(DT_INST_PROP(index, tx_msg_buf_num) >= 1,                                     \
		     "tx-msg-buf-num must be at least 1");                                         \
	BUILD_ASSERT(DT_INST_PROP(index, tx_msg_buf_num) + DT_INST_PROP(index, rx_msg_buf_num) <=  \
			     CAN_BEE_MSG_BUF_NUM,                                                  \
		     "tx-msg-buf-num + rx-msg-buf-num must not exceed 16");                        \
	static struct can_bee_mb_tx_data                                                           \
		can_bee_tx_mb_list_##index[DT_INST_PROP(index, tx_msg_buf_num)];                   \
	static struct can_bee_mb_rx_data                                                           \
		can_bee_rx_mb_list_##index[DT_INST_PROP(index, rx_msg_buf_num)];

#define CAN_BEE_CONFIG_INST(index)                                                                 \
	IF_ENABLED(DT_INST_PINCTRL_HAS_IDX(index, 0), (PINCTRL_DT_INST_DEFINE(index);))            \
	static const struct can_bee_config can_bee_cfg_##index = {                                 \
		.common = CAN_DT_DRIVER_CONFIG_INST_GET(                                           \
			index, 0, DT_INST_CAN_TRANSCEIVER_MAX_BITRATE(index, 1000000)),            \
		.can = (CAN_TypeDef *)DT_INST_REG_ADDR(index),                                     \
		.tx_mb_list = can_bee_tx_mb_list_##index,                                          \
		.rx_mb_list = can_bee_rx_mb_list_##index,                                          \
		.tx_msg_buf_num = DT_INST_PROP(index, tx_msg_buf_num),                             \
		.rx_msg_buf_num = DT_INST_PROP(index, rx_msg_buf_num),                             \
		.clkid = DT_INST_CLOCKS_CELL(index, id),                                           \
		.pcfg = COND_CODE_1(DT_INST_PINCTRL_HAS_IDX(index, 0),                             \
				    (PINCTRL_DT_INST_DEV_CONFIG_GET(index)), (NULL)),              \
		.irq_config_func = config_can_##index##_irq,                                       \
		.rx_timestamp_prescaler = DT_INST_PROP_OR(index, rx_timestamp_prescaler, 1),       \
	};

#define CAN_BEE_DATA_INST(index) static struct can_bee_data can_bee_dev_data_##index;

#define CAN_BEE_DEFINE_INST(index)                                                                 \
	CAN_DEVICE_DT_INST_DEFINE(index, can_bee_init, NULL, &can_bee_dev_data_##index,            \
				  &can_bee_cfg_##index, POST_KERNEL, CONFIG_CAN_INIT_PRIORITY,     \
				  &can_bee_driver_api);

#define BEE_CAN_DEFINE_INSTANCE(index)                                                             \
	CAN_BEE_IRQ_INST(index)                                                                    \
	CAN_BEE_MSG_BUF_INST(index)                                                                \
	CAN_BEE_CONFIG_INST(index)                                                                 \
	CAN_BEE_DATA_INST(index)                                                                   \
	CAN_BEE_DEFINE_INST(index)

DT_INST_FOREACH_STATUS_OKAY(BEE_CAN_DEFINE_INSTANCE)
