/*
 * Copyright (c) 2026, Realtek Semiconductor Corporation
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT realtek_bee_spi

#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/pinctrl.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/bee_clock_control.h>
#ifdef CONFIG_SPI_BEE_DMA
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/dma/dma_bee.h>
#endif
#include <zephyr/irq.h>
#include <zephyr/logging/log.h>
#include <zephyr/kernel.h>

LOG_MODULE_REGISTER(spi_bee, CONFIG_SPI_LOG_LEVEL);

#include "spi_context.h"

#if defined(CONFIG_SOC_SERIES_RTL87X2G)
#include <rtl_spi.h>
#include <rtl_rcc.h>
#elif defined(CONFIG_SOC_SERIES_RTL8752H)
#include <rtl876x_spi.h>
#include <rtl876x_rcc.h>
#elif defined(CONFIG_SOC_SERIES_RTL87X2J)
#include <rtl_spi.h>
#include <rtl_rcc.h>
#else
#error "Unsupported Realtek Bee SoC series"
#endif

#define SPI_DATASIZE_TO_BYTE(size) ((size) <= 16 ? ((((size) - 1) >> 3) + 1) : 4)
#define SPI_SRC_CLOCK_HZ           40000000U

#ifdef CONFIG_SPI_SLAVE
#define SPI_SLAVE_ENABLED 1
#else
#define SPI_SLAVE_ENABLED 0
#endif
BUILD_ASSERT(!(DT_NODE_HAS_STATUS(DT_NODELABEL(spi0_slave), okay) && !SPI_SLAVE_ENABLED),
	     "Error: CONFIG_SPI_SLAVE should be set 'y' if spi0_slave node is enabled");
BUILD_ASSERT(
	DT_NODE_HAS_STATUS(DT_NODELABEL(spi0), okay) +
			DT_NODE_HAS_STATUS(DT_NODELABEL(spi0_slave), okay) <=
		1,
	"Error: Both 'spi0' and 'spi0_slave' nodes are enabled. Only one can be used at a time.");

#if defined(CONFIG_SOC_SERIES_RTL87X2G)
#define BEE_SPI_RXDMAEN    SPI_RxDmaEn
#define BEE_SPI_TXDMAEN    SPI_TxDmaEn
#define BEE_SPI_CPOL_HIGH  SPI_CPOL_High
#define BEE_SPI_CPOL_LOW   SPI_CPOL_Low
#define BEE_SPI_CPHA_2EDGE SPI_CPHA_2Edge
#define BEE_SPI_CPHA_1EDGE SPI_CPHA_1Edge
#define BEE_SPI_DIR_FULL   SPI_Direction_FullDuplex
#define BEE_SPI_DIR_TX     SPI_Direction_TxOnly
#define BEE_SPI_DIR_RX     SPI_Direction_RxOnly
#elif defined(CONFIG_SOC_SERIES_RTL8752H)
#define BEE_SPI_RXDMAEN    SPI_RxDmaEn
#define BEE_SPI_TXDMAEN    SPI_TxDmaEn
#define BEE_SPI_CPOL_HIGH  SPI_CPOL_High
#define BEE_SPI_CPOL_LOW   SPI_CPOL_Low
#define BEE_SPI_CPHA_2EDGE SPI_CPHA_2Edge
#define BEE_SPI_CPHA_1EDGE SPI_CPHA_1Edge
#define BEE_SPI_DIR_FULL   SPI_Direction_FullDuplex
#define BEE_SPI_DIR_TX     SPI_Direction_TxOnly
#define BEE_SPI_DIR_RX     SPI_Direction_RxOnly
#elif defined(CONFIG_SOC_SERIES_RTL87X2J)
#define BEE_SPI_RXDMAEN    SPI_RxDMAEn
#define BEE_SPI_TXDMAEN    SPI_TxDMAEn
#define BEE_SPI_CPOL_HIGH  SPI_CPOL_HIGH
#define BEE_SPI_CPOL_LOW   SPI_CPOL_LOW
#define BEE_SPI_CPHA_2EDGE SPI_CPHA_2EDGE
#define BEE_SPI_CPHA_1EDGE SPI_CPHA_1EDGE
#define BEE_SPI_DIR_FULL   SPI_DIRECTION_FULLDUPLEX
#define BEE_SPI_DIR_TX     SPI_DIRECTION_TXONLY
#define BEE_SPI_DIR_RX     SPI_DIRECTION_RXONLY

#define SPI_RX_FIFO_ADDR(spi) ((uint32_t)(&(spi->SPI_DR[0])))
#define SPI_TX_FIFO_ADDR(spi) ((uint32_t)(&(spi->SPI_DR[0])))
#endif

#ifdef CONFIG_SPI_BEE_DMA

K_MEM_SLAB_DEFINE(spi_dma_slab, CONFIG_SPI_BEE_DMA_BUF_SIZE, CONFIG_SPI_BEE_DMA_BUF_COUNT, 4);

struct spi_dma_stream {
	struct dma_config dma_cfg;
	struct dma_block_config blk_cfg;
	const struct device *dma_dev;
	void *dma_tmp_buf;
	uint32_t dma_channel;
	uint8_t src_addr_increment;
	uint8_t dst_addr_increment;
};
#endif

struct spi_bee_data {
	struct spi_context ctx;
	uint32_t datasize;
	/* Direction of the transfer in progress */
	uint32_t direction;
	/* Frames of the transfer not written to the TX FIFO yet */
	size_t tx_frames_left;
	/* Frames of the transfer not read from the RX FIFO yet */
	size_t rx_frames_left;
	bool initialized;
#ifdef CONFIG_SPI_BEE_DMA
	struct spi_dma_stream dma_rx;
	struct spi_dma_stream dma_tx;
#endif
};

struct spi_bee_config {
	const struct pinctrl_dev_config *pcfg;
	uint32_t reg;
	uint16_t clkid;
	bool is_slave;
#ifdef CONFIG_SPI_BEE_INTERRUPT
	void (*irq_configure)(bool enable);
#endif
};

static uint32_t spi_bee_tx_fifo_size(const struct spi_bee_config *cfg)
{
#if defined(CONFIG_SOC_SERIES_RTL87X2G) || defined(CONFIG_SOC_SERIES_RTL87X2J)
	return cfg->is_slave ? SPI0_SLAVE_TX_FIFO_SIZE : SPI_TX_FIFO_SIZE;
#elif defined(CONFIG_SOC_SERIES_RTL8752H)
	return (SPI_TypeDef *)cfg->reg == SPI1 ? 16 : 64;
#endif
}

static bool spi_bee_tx_fifo_not_full(const struct spi_bee_config *cfg)
{
	return SPI_GetTxFIFOLen((SPI_TypeDef *)cfg->reg) < spi_bee_tx_fifo_size(cfg);
}

static uint32_t spi_bee_rx_fifo_size(const struct spi_bee_config *cfg)
{
#if defined(CONFIG_SOC_SERIES_RTL87X2G) || defined(CONFIG_SOC_SERIES_RTL87X2J)
	return cfg->is_slave ? SPI0_SLAVE_RX_FIFO_SIZE : SPI_RX_FIFO_SIZE;
#elif defined(CONFIG_SOC_SERIES_RTL8752H)
	return (SPI_TypeDef *)cfg->reg == SPI1 ? 16 : 64;
#endif
}

static bool spi_bee_rx_fifo_empty(const struct spi_bee_config *cfg)
{
	return SPI_GetRxFIFOLen((SPI_TypeDef *)cfg->reg) == 0;
}

#ifdef CONFIG_SPI_BEE_INTERRUPT
static uint32_t spi_bee_irq_mask(uint32_t direction)
{
	switch (direction) {
	case BEE_SPI_DIR_TX:
		return SPI_INT_TXE;
	case BEE_SPI_DIR_RX:
		return SPI_INT_RXF;
	default:
		return SPI_INT_TXE | SPI_INT_RXF;
	}
}
#endif

static void spi_bee_hw_set_direction(SPI_TypeDef *spi, uint32_t direction)
{
#if defined(CONFIG_SOC_SERIES_RTL8752H)
	spi->CTRLR0 = (spi->CTRLR0 & ~(0x3UL << 8)) | (direction << 8);
#else
	SPI_M_CTRL0_TypeDef ctrl0 = {.d32 = spi->SPI_M_S_CTRL0};

	ctrl0.b.tmod = direction;
	spi->SPI_M_S_CTRL0 = ctrl0.d32;
#endif
}

static void spi_bee_hw_set_rx_frames(SPI_TypeDef *spi, size_t frames)
{
#if defined(CONFIG_SOC_SERIES_RTL8752H)
	spi->CTRLR1 = (uint32_t)(frames - 1);
#else
	SPI_M_CTRL1_TypeDef ctrl1 = {.d32 = spi->SPI_M_CTRL1};

	ctrl1.b.ndf = (uint16_t)(frames - 1);
	spi->SPI_M_CTRL1 = ctrl1.d32;
#endif
}

static void spi_bee_hw_set_tx_threshold(SPI_TypeDef *spi, uint32_t level)
{
#if defined(CONFIG_SOC_SERIES_RTL8752H)
	spi->TXFTLR = level;
#else
	SPI_TXFTLR_TypeDef txf = {.d32 = spi->SPI_TXFTLR};

	txf.b.tft = level;
	spi->SPI_TXFTLR = txf.d32;
#endif
}

/*
 * Program the controller for the direction implied by the buffers of the
 * transfer. A slave always stays in full duplex: it is clocked by the master
 * and detects the end of a transfer from the received frames. The controller
 * is left disabled, the caller enables it once DMA and interrupts are armed.
 */
static int spi_bee_prepare_direction(const struct device *dev, uint32_t direction,
				     size_t rx_frames)
{
	const struct spi_bee_config *config = dev->config;
	SPI_TypeDef *spi = (SPI_TypeDef *)config->reg;

	if (config->is_slave) {
		return 0;
	}

	if (direction == BEE_SPI_DIR_RX && rx_frames == 0) {
		return -EINVAL;
	}

	SPI_Cmd(spi, DISABLE);
	spi_bee_hw_set_direction(spi, direction);

	if (direction == BEE_SPI_DIR_RX) {
		spi_bee_hw_set_rx_frames(spi, rx_frames);
	} else {
		/*
		 * Restore the refill threshold lowered by a previous TX-only
		 * transfer to wake up on an empty FIFO.
		 */
		spi_bee_hw_set_tx_threshold(spi, spi_bee_tx_fifo_size(config) / 2);
	}

	return 0;
}

/*
 * Enable the controller. In RX-only mode the controller only starts generating
 * clocks after a write to the TX FIFO, the frame is discarded.
 */
static void spi_bee_enable(const struct device *dev)
{
	const struct spi_bee_config *config = dev->config;
	struct spi_bee_data *data = dev->data;
	SPI_TypeDef *spi = (SPI_TypeDef *)config->reg;

	SPI_Cmd(spi, ENABLE);

	if (!config->is_slave && data->direction == BEE_SPI_DIR_RX) {
		SPI_SendData(spi, 0);
	}
}

static bool spi_bee_context_ongoing(const struct device *dev)
{
	struct spi_bee_data *data = dev->data;

	return spi_context_tx_on(&data->ctx) || spi_context_rx_on(&data->ctx);
}

static bool spi_bee_hw_ongoing(const struct device *dev)
{
	const struct spi_bee_config *config = dev->config;

	return !SPI_GetFlagState((SPI_TypeDef *)config->reg, SPI_FLAG_TFE) ||
	       SPI_GetFlagState((SPI_TypeDef *)config->reg, SPI_FLAG_BUSY);
}

static bool spi_bee_transfer_ongoing(const struct device *dev)
{
	const struct spi_bee_config *config = dev->config;
	struct spi_bee_data *data = dev->data;

	/*
	 * A slave is done once every frame is received, the frames clocked
	 * while its TX FIFO underflowed leave the FIFO never empty.
	 */
	if (config->is_slave) {
		return data->rx_frames_left != 0;
	}

	/*
	 * In RX-only mode the controller generates the clocks on its own and
	 * the transfer is over once all requested frames have been read.
	 */
	if (data->direction == BEE_SPI_DIR_RX) {
		return data->rx_frames_left != 0;
	}

	return spi_bee_context_ongoing(dev) || spi_bee_hw_ongoing(dev);
}

static int spi_bee_get_err(const struct spi_bee_config *cfg)
{
	SPI_TypeDef *spi = (SPI_TypeDef *)cfg->reg;

	if (SPI_GetFlagState(spi, SPI_FLAG_DCOL)) {
		LOG_ERR("spi%p Data Collision Error status detected", spi);

		return -EIO;
	}

	return 0;
}

static inline void spi_bee_tx(struct spi_bee_data *data, SPI_TypeDef *spi, int dfs)
{
	uint32_t tx_frame = 0;
	uint32_t datalen = data->datasize;

	if (datalen <= 8) {
		tx_frame = data->ctx.tx_buf ? UNALIGNED_GET((const uint8_t *)data->ctx.tx_buf) : 0;
	} else if (datalen <= 16) {
		tx_frame = data->ctx.tx_buf ? UNALIGNED_GET((const uint16_t *)data->ctx.tx_buf) : 0;
	} else {
		tx_frame = data->ctx.tx_buf ? UNALIGNED_GET((const uint32_t *)data->ctx.tx_buf) : 0;
	}

	SPI_SendData(spi, tx_frame);
	spi_context_update_tx(&data->ctx, dfs, 1);
}

static inline void spi_bee_rx(struct spi_bee_data *data, SPI_TypeDef *spi, int dfs)
{
	uint32_t rx_frame = SPI_ReceiveData(spi);
	uint32_t datalen = data->datasize;

	if (spi_context_rx_buf_on(&data->ctx)) {
		if (datalen <= 8) {
			UNALIGNED_PUT((uint8_t)rx_frame, (uint8_t *)data->ctx.rx_buf);
		} else if (datalen <= 16) {
			UNALIGNED_PUT((uint16_t)rx_frame, (uint16_t *)data->ctx.rx_buf);
		} else {
			UNALIGNED_PUT((uint32_t)rx_frame, (uint32_t *)data->ctx.rx_buf);
		}
	}

	spi_context_update_rx(&data->ctx, dfs, MIN(data->ctx.rx_len, 1));
	data->rx_frames_left--;
}

static int spi_bee_frame_exchange(const struct device *dev)
{
	struct spi_bee_data *data = dev->data;
	const struct spi_bee_config *dev_config = dev->config;
	SPI_TypeDef *spi = (SPI_TypeDef *)dev_config->reg;
	struct spi_context *ctx = &data->ctx;
	int dfs = SPI_DATASIZE_TO_BYTE(data->datasize);

	while (data->rx_frames_left && !spi_bee_rx_fifo_empty(dev_config)) {
		spi_bee_rx(data, spi, dfs);
	}

	/*
	 * Keep the frames written but not read yet within the RX FIFO depth so
	 * that it cannot overflow however late the next read is. Count the
	 * frames instead of comparing with the FIFO levels, the frame in the
	 * shift register is in neither FIFO.
	 */
	while (data->tx_frames_left && spi_bee_tx_fifo_not_full(dev_config) &&
	       (data->direction == BEE_SPI_DIR_TX ||
		data->rx_frames_left < data->tx_frames_left + spi_bee_rx_fifo_size(dev_config))) {
		if (ctx->tx_len) {
			spi_bee_tx(data, spi, dfs);
		} else {
			SPI_SendData(spi, 0);
		}
		data->tx_frames_left--;
	}

	if (!data->tx_frames_left) {
		if (data->direction == BEE_SPI_DIR_TX) {
			/*
			 * No RX interrupt will come to signal the end of the
			 * transfer, so keep waking up until the FIFO is empty
			 * and the last frame has been shifted out.
			 */
			spi_bee_hw_set_tx_threshold(spi, 0);
		} else {
			SPI_INTConfig(spi, SPI_INT_TXE, DISABLE);
		}
	}

	return spi_bee_get_err(dev_config);
}

#ifdef CONFIG_SPI_BEE_INTERRUPT
static void spi_bee_complete(const struct device *dev, int status)
{
	struct spi_bee_data *dev_data = dev->data;
	const struct spi_bee_config *dev_config = dev->config;
	SPI_TypeDef *spi = (SPI_TypeDef *)dev_config->reg;

	SPI_INTConfig(spi, SPI_INT_TXE | SPI_INT_RXF, DISABLE);

#ifdef CONFIG_SPI_BEE_DMA
	if (dev_data->dma_tx.dma_dev) {
		dma_stop(dev_data->dma_tx.dma_dev, dev_data->dma_tx.dma_channel);
		if (dev_data->dma_tx.dma_tmp_buf) {
			k_mem_slab_free(&spi_dma_slab, dev_data->dma_tx.dma_tmp_buf);
			dev_data->dma_tx.dma_tmp_buf = NULL;
		}
	}

	if (dev_data->dma_rx.dma_dev) {
		dma_stop(dev_data->dma_rx.dma_dev, dev_data->dma_rx.dma_channel);
		if (dev_data->dma_rx.dma_tmp_buf) {
			k_mem_slab_free(&spi_dma_slab, dev_data->dma_rx.dma_tmp_buf);
			dev_data->dma_rx.dma_tmp_buf = NULL;
		}
	}
#endif
	spi_context_complete(&dev_data->ctx, dev, status);

	if (!dev_config->is_slave) {
		spi_context_cs_control(&dev_data->ctx, false);
	}

	SPI_Cmd(spi, DISABLE);

	spi_context_release(&dev_data->ctx, status);
}

static void spi_bee_isr(const struct device *dev)
{
	const struct spi_bee_config *cfg = dev->config;
	int err = 0;

	/*
	 * A request raised while the ISR runs leaves the interrupt pending
	 * after the FIFO has been serviced or the transfer completed. Ignore
	 * it, an idle controller would be taken as the end of the transfer
	 * and complete it a second time.
	 */
	if (!SPI_GetINTStatus((SPI_TypeDef *)cfg->reg, SPI_INT_TXE | SPI_INT_RXF)) {
		return;
	}

	err = spi_bee_get_err(cfg);
	if (err) {
		spi_bee_complete(dev, err);
		return;
	}

	if (spi_bee_transfer_ongoing(dev)) {
		err = spi_bee_frame_exchange(dev);
	}

	if (err || !spi_bee_transfer_ongoing(dev)) {
		spi_bee_complete(dev, err);
	}
}

#endif /* CONFIG_SPI_BEE_INTERRUPT */

#ifdef CONFIG_SPI_BEE_DMA
static int spi_bee_dma_buf_alloc(struct spi_bee_data *data, size_t chunk_len)
{
	int ret;

	if (data->dma_tx.dma_tmp_buf) {
		k_mem_slab_free(&spi_dma_slab, data->dma_tx.dma_tmp_buf);
		data->dma_tx.dma_tmp_buf = NULL;
	}
	if (data->dma_rx.dma_tmp_buf) {
		k_mem_slab_free(&spi_dma_slab, data->dma_rx.dma_tmp_buf);
		data->dma_rx.dma_tmp_buf = NULL;
	}

	if (!(uintptr_t)data->ctx.rx_buf && data->direction != BEE_SPI_DIR_TX) {
		ret = k_mem_slab_alloc(&spi_dma_slab, &data->dma_rx.dma_tmp_buf, K_NO_WAIT);
		if (ret < 0) {
			LOG_ERR("spi rx dma slab alloc fail");
			return -ENOMEM;
		}
		memset(data->dma_rx.dma_tmp_buf, 0, chunk_len);
	}

	if (!(uintptr_t)data->ctx.tx_buf && data->direction != BEE_SPI_DIR_RX) {
		ret = k_mem_slab_alloc(&spi_dma_slab, &data->dma_tx.dma_tmp_buf, K_NO_WAIT);
		if (ret < 0) {
			LOG_ERR("spi tx dma slab alloc fail");
			if (data->dma_rx.dma_tmp_buf) {
				k_mem_slab_free(&spi_dma_slab, data->dma_rx.dma_tmp_buf);
				data->dma_rx.dma_tmp_buf = NULL;
			}
			return -ENOMEM;
		}
		memset(data->dma_tx.dma_tmp_buf, 0, chunk_len);
	}
	return 0;
}

/*
 * The slave cannot stop the clock of the master between two buffers, so the
 * whole transfer is done with one DMA block through bounce buffers: TX is
 * gathered before the start, RX is scattered back when it completes.
 */
static int spi_bee_start_dma_slave(const struct device *dev)
{
	const struct spi_bee_config *cfg = dev->config;
	struct spi_bee_data *data = dev->data;
	struct spi_context *ctx = &data->ctx;
	const size_t len = MAX(spi_context_total_tx_len(ctx), spi_context_total_rx_len(ctx));
	uint8_t *tx;
	int ret;

	if (len == 0) {
		spi_bee_complete(dev, 0);
		return 0;
	}

	if (len > CONFIG_SPI_BEE_DMA_BUF_SIZE) {
		LOG_ERR("DMA transfer length %d exceeds slab size %d", len,
			CONFIG_SPI_BEE_DMA_BUF_SIZE);
		return -EINVAL;
	}

	ret = k_mem_slab_alloc(&spi_dma_slab, &data->dma_rx.dma_tmp_buf, K_NO_WAIT);
	if (ret < 0) {
		LOG_ERR("spi rx dma slab alloc fail");
		return -ENOMEM;
	}

	ret = k_mem_slab_alloc(&spi_dma_slab, &data->dma_tx.dma_tmp_buf, K_NO_WAIT);
	if (ret < 0) {
		LOG_ERR("spi tx dma slab alloc fail");
		k_mem_slab_free(&spi_dma_slab, data->dma_rx.dma_tmp_buf);
		data->dma_rx.dma_tmp_buf = NULL;
		return -ENOMEM;
	}

	tx = data->dma_tx.dma_tmp_buf;
	memset(tx, 0, len);
	for (size_t i = 0; i < ctx->tx_count; i++) {
		if (ctx->current_tx[i].buf != NULL) {
			memcpy(tx, ctx->current_tx[i].buf, ctx->current_tx[i].len);
		}
		tx += ctx->current_tx[i].len;
	}

	data->dma_rx.blk_cfg.dest_address = (uint32_t)(uintptr_t)data->dma_rx.dma_tmp_buf;
	data->dma_rx.blk_cfg.block_size = len;
	data->dma_tx.blk_cfg.source_address = (uint32_t)(uintptr_t)data->dma_tx.dma_tmp_buf;
	data->dma_tx.blk_cfg.block_size = len;

	SPI_Cmd((SPI_TypeDef *)cfg->reg, DISABLE);
	SPI_Cmd((SPI_TypeDef *)cfg->reg, ENABLE);

	ret = dma_config(data->dma_rx.dma_dev, data->dma_rx.dma_channel, &data->dma_rx.dma_cfg);
	if (ret == 0) {
		ret = dma_start(data->dma_rx.dma_dev, data->dma_rx.dma_channel);
	}
	if (ret == 0) {
		ret = dma_config(data->dma_tx.dma_dev, data->dma_tx.dma_channel,
				 &data->dma_tx.dma_cfg);
	}
	if (ret == 0) {
		ret = dma_start(data->dma_tx.dma_dev, data->dma_tx.dma_channel);
	}

	if (ret < 0) {
		dma_stop(data->dma_rx.dma_dev, data->dma_rx.dma_channel);
		dma_stop(data->dma_tx.dma_dev, data->dma_tx.dma_channel);
		k_mem_slab_free(&spi_dma_slab, data->dma_rx.dma_tmp_buf);
		data->dma_rx.dma_tmp_buf = NULL;
		k_mem_slab_free(&spi_dma_slab, data->dma_tx.dma_tmp_buf);
		data->dma_tx.dma_tmp_buf = NULL;
	}

	return ret;
}

static void spi_bee_dma_slave_done(const struct device *dev)
{
	struct spi_bee_data *data = dev->data;
	struct spi_context *ctx = &data->ctx;
	int dfs = SPI_DATASIZE_TO_BYTE(data->datasize);
	const uint8_t *rx = data->dma_rx.dma_tmp_buf;

	while (spi_context_rx_on(ctx)) {
		size_t frames = ctx->rx_len;

		if (ctx->rx_buf != NULL) {
			memcpy(ctx->rx_buf, rx, frames * dfs);
		}
		rx += frames * dfs;
		spi_context_update_rx(ctx, dfs, frames);
	}

	while (spi_context_tx_on(ctx)) {
		spi_context_update_tx(ctx, dfs, ctx->tx_len);
	}

	spi_bee_complete(dev, 0);
}

static int spi_bee_start_dma_transceive(const struct device *dev)
{
	const struct spi_bee_config *cfg = dev->config;
	struct spi_bee_data *data = dev->data;
	SPI_TypeDef *spi = (SPI_TypeDef *)cfg->reg;
	struct dma_status status;
	int ret = 0;
	uint8_t dma_datasize = SPI_DATASIZE_TO_BYTE(data->datasize);
	const size_t chunk_frames = spi_context_max_continuous_chunk(&data->ctx);
	const size_t chunk_len = chunk_frames * dma_datasize;
	const bool rx_only = (data->direction == BEE_SPI_DIR_RX);
	const bool tx_only = (data->direction == BEE_SPI_DIR_TX);
	const bool full = (data->direction == BEE_SPI_DIR_FULL);

	if (cfg->is_slave) {
		return spi_bee_start_dma_slave(dev);
	}

	if (chunk_len == 0) {
		spi_bee_complete(dev, 0);
		return 0;
	}

	if (chunk_len > CONFIG_SPI_BEE_DMA_BUF_SIZE) {
		LOG_ERR("DMA chunk length %d exceeds slab size %d", chunk_len,
			CONFIG_SPI_BEE_DMA_BUF_SIZE);
		return -EINVAL;
	}

	ret = spi_bee_dma_buf_alloc(data, chunk_len);
	if (ret < 0) {
		return ret;
	}

	if (rx_only) {
		/* The controller clocks exactly one chunk per run. */
		SPI_Cmd(spi, DISABLE);
		spi_bee_hw_set_rx_frames(spi, chunk_frames);
	}

	/*
	 * RX is armed before the controller is enabled, RX-only starts clocking
	 * as soon as it is enabled. TX is armed after, the controller clears data
	 * written to the TX FIFO while it is disabled.
	 */
	if (rx_only || full) {
		dma_get_status(data->dma_rx.dma_dev, data->dma_rx.dma_channel, &status);
		if (!status.busy) {
			data->dma_rx.blk_cfg.dest_address =
				data->ctx.rx_buf ? (uint32_t)(uintptr_t)data->ctx.rx_buf
						 : (uint32_t)(uintptr_t)data->dma_rx.dma_tmp_buf;
			data->dma_rx.blk_cfg.block_size = chunk_len;
			ret = dma_config(data->dma_rx.dma_dev, data->dma_rx.dma_channel,
					 &data->dma_rx.dma_cfg);
			if (ret < 0) {
				goto error;
			}
			ret = dma_start(data->dma_rx.dma_dev, data->dma_rx.dma_channel);
			if (ret < 0) {
				goto error;
			}
		}
	}

	spi_bee_enable(dev);

	if (tx_only || full) {
		data->dma_tx.blk_cfg.source_address =
			data->ctx.tx_buf ? (uint32_t)(uintptr_t)data->ctx.tx_buf
					 : (uint32_t)(uintptr_t)data->dma_tx.dma_tmp_buf;
		data->dma_tx.blk_cfg.block_size = chunk_len;

		dma_stop(data->dma_tx.dma_dev, data->dma_tx.dma_channel);
		ret = dma_config(data->dma_tx.dma_dev, data->dma_tx.dma_channel,
				 &data->dma_tx.dma_cfg);
		if (ret < 0) {
			goto error;
		}
		ret = dma_start(data->dma_tx.dma_dev, data->dma_tx.dma_channel);
		if (ret < 0) {
			goto error;
		}
	}

error:
	if (ret < 0) {
		if (rx_only || full) {
			dma_stop(data->dma_rx.dma_dev, data->dma_rx.dma_channel);
		}
		if (tx_only || full) {
			dma_stop(data->dma_tx.dma_dev, data->dma_tx.dma_channel);
		}

		if (data->dma_rx.dma_tmp_buf) {
			k_mem_slab_free(&spi_dma_slab, data->dma_rx.dma_tmp_buf);
			data->dma_rx.dma_tmp_buf = NULL;
		}

		if (data->dma_tx.dma_tmp_buf) {
			k_mem_slab_free(&spi_dma_slab, data->dma_tx.dma_tmp_buf);
			data->dma_tx.dma_tmp_buf = NULL;
		}
	}
	return ret;
}

void spi_bee_dma_rx_cb(const struct device *dev, void *user_data, uint32_t channel, int status)
{
	const struct device *dma_dev = (const struct device *)dev;
	const struct device *spi_dev = (const struct device *)user_data;
	struct spi_bee_data *data = spi_dev->data;
	const size_t chunk_len = spi_context_max_continuous_chunk(&data->ctx);
	uint32_t datalen = data->datasize;
	int dfs = SPI_DATASIZE_TO_BYTE(datalen);
	int err = 0;

	if (status < 0) {
		LOG_ERR("dma:%p ch:%d callback gets error: %d", dma_dev, channel, status);
		spi_bee_complete(spi_dev, status);
		return;
	}

	if (((const struct spi_bee_config *)spi_dev->config)->is_slave) {
		spi_bee_dma_slave_done(spi_dev);
		return;
	}

	spi_context_update_tx(&data->ctx, dfs, MIN(data->ctx.tx_len, chunk_len));
	spi_context_update_rx(&data->ctx, dfs, MIN(data->ctx.rx_len, chunk_len));
	if (!spi_bee_context_ongoing(spi_dev)) {
		/* All data is processed, complete the process */
		spi_bee_complete(spi_dev, 0);
		return;
	}

	err = spi_bee_start_dma_transceive(spi_dev);
	if (err) {
		spi_bee_complete(spi_dev, err);
	}
}

void spi_bee_dma_tx_cb(const struct device *dev, void *user_data, uint32_t channel, int status)
{
	const struct device *dma_dev = (const struct device *)dev;
	const struct device *spi_dev = (const struct device *)user_data;
	const struct spi_bee_config *cfg = spi_dev->config;
	struct spi_bee_data *data = spi_dev->data;
	SPI_TypeDef *spi = (SPI_TypeDef *)cfg->reg;
	const size_t chunk_len = spi_context_max_continuous_chunk(&data->ctx);
	int dfs = SPI_DATASIZE_TO_BYTE(data->datasize);
	int err;

	/* Transfers that receive are completed in the RX callback. */
	if (cfg->is_slave || data->direction != BEE_SPI_DIR_TX) {
		return;
	}

	if (status < 0) {
		LOG_ERR("dma:%p ch:%d callback gets error: %d", dma_dev, channel, status);
		spi_bee_complete(spi_dev, status);
		return;
	}

	spi_context_update_tx(&data->ctx, dfs, chunk_len);

	if (spi_context_tx_on(&data->ctx)) {
		err = spi_bee_start_dma_transceive(spi_dev);
		if (err) {
			spi_bee_complete(spi_dev, err);
		}
		return;
	}

	/*
	 * The last frames are still in the TX FIFO. Hand over to the interrupt
	 * path, which completes once the FIFO is empty and the last frame has
	 * been shifted out.
	 */
	data->tx_frames_left = 0;
	spi_bee_hw_set_tx_threshold(spi, 0);
	SPI_INTConfig(spi, SPI_INT_TXE, ENABLE);
}

#endif /* CONFIG_SPI_BEE_DMA */

static int spi_bee_configure(const struct device *dev, const struct spi_config *spi_cfg)
{
	struct spi_bee_data *data = dev->data;
	const struct spi_bee_config *config = dev->config;
	SPI_TypeDef *spi = (SPI_TypeDef *)config->reg;
	struct spi_context *ctx = &data->ctx;
	SPI_InitTypeDef spi_init_struct;
#ifdef CONFIG_SPI_BEE_DMA
	int dma_datasize;
#endif
	if (data->initialized && spi_context_configured(ctx, spi_cfg)) {
		/* Already configured. No need to do it again. */
		return 0;
	}

#if defined(CONFIG_SOC_SERIES_RTL87X2J)
	if (SPI_WORD_SIZE_GET(spi_cfg->operation) > 16) {
		LOG_ERR("Data size: %d is not supported on %s",
			SPI_WORD_SIZE_GET(spi_cfg->operation), dev->name);
		return -ENOTSUP;
	}
#endif

	if (SPI_OP_MODE_GET(spi_cfg->operation) == SPI_OP_MODE_MASTER && config->is_slave) {
		LOG_ERR("Master mode is not supported on %s", dev->name);
		return -EINVAL;
	}

	if (SPI_OP_MODE_GET(spi_cfg->operation) == SPI_OP_MODE_SLAVE && !config->is_slave) {
		LOG_ERR("Slave mode is not supported on %s", dev->name);
		return -EINVAL;
	}

	if (spi_cfg->operation & SPI_MODE_LOOP) {
		LOG_ERR("Loopback mode is not supported");
		return -EINVAL;
	}

	if (spi_cfg->operation & SPI_TRANSFER_LSB) {
		LOG_ERR("LSB mode is not supported");
		return -EINVAL;
	}

	if (IS_ENABLED(CONFIG_SPI_EXTENDED_MODES) &&
	    (spi_cfg->operation & SPI_LINES_MASK) != SPI_LINES_SINGLE) {
		LOG_ERR("Only single line mode is supported");
		return -EINVAL;
	}

	if (data->initialized) {
		SPI_Cmd(spi, DISABLE);
		data->initialized = false;
	}

	SPI_StructInit(&spi_init_struct);
	if (!config->is_slave) {
		spi_init_struct.SPI_BaudRatePrescaler = SPI_SRC_CLOCK_HZ / spi_cfg->frequency;
	}
#if defined(CONFIG_SOC_SERIES_RTL8752H)
	else {
		spi_init_struct.SPI_Mode = SPI_Mode_Slave;
	}
#elif defined(CONFIG_SOC_SERIES_RTL87X2J)
	else {
		spi_init_struct.SPI_Mode = SPI_MODE_SLAVE;
	}
#endif

	spi_init_struct.SPI_DataSize = SPI_WORD_SIZE_GET(spi_cfg->operation) - 1;
	spi_init_struct.SPI_CPOL =
		spi_cfg->operation & SPI_MODE_CPOL ? BEE_SPI_CPOL_HIGH : BEE_SPI_CPOL_LOW;
	spi_init_struct.SPI_CPHA =
		spi_cfg->operation & SPI_MODE_CPHA ? BEE_SPI_CPHA_2EDGE : BEE_SPI_CPHA_1EDGE;
	/*
	 * Refill at half the TX FIFO, a slave runs dry if it waits for the FIFO
	 * to be empty as the master keeps clocking during the interrupt latency.
	 */
	spi_init_struct.SPI_TxThresholdLevel = spi_bee_tx_fifo_size(config) / 2;
	spi_init_struct.SPI_RxThresholdLevel = 0;
#ifdef CONFIG_SPI_BEE_DMA
	dma_datasize = SPI_DATASIZE_TO_BYTE(SPI_WORD_SIZE_GET(spi_cfg->operation));
	if (data->dma_rx.dma_dev != NULL) {
		spi_init_struct.BEE_SPI_RXDMAEN = ENABLE;
		spi_init_struct.SPI_RxWaterlevel = data->dma_rx.dma_cfg.source_burst_length;
		data->dma_rx.dma_cfg.source_data_size = dma_datasize;
		data->dma_rx.dma_cfg.dest_data_size = dma_datasize;
	}

	if (data->dma_tx.dma_dev != NULL) {
		spi_init_struct.BEE_SPI_TXDMAEN = ENABLE;
#if defined(CONFIG_SOC_SERIES_RTL87X2G) || defined(CONFIG_SOC_SERIES_RTL87X2J)
		spi_init_struct.SPI_TxWaterlevel =
			(config->is_slave ? SPI0_SLAVE_TX_FIFO_SIZE : SPI_TX_FIFO_SIZE) -
			data->dma_tx.dma_cfg.dest_burst_length;
#elif defined(CONFIG_SOC_SERIES_RTL8752H)
		if ((SPI_TypeDef *)config->reg == SPI1) {
			spi_init_struct.SPI_TxWaterlevel =
				16 - data->dma_tx.dma_cfg.dest_burst_length;
		} else {
			spi_init_struct.SPI_TxWaterlevel =
				64 - data->dma_tx.dma_cfg.dest_burst_length;
		}
#endif
		data->dma_tx.dma_cfg.source_data_size = dma_datasize;
		data->dma_tx.dma_cfg.dest_data_size = dma_datasize;
	}
#endif
	SPI_Init(spi, &spi_init_struct);

	data->datasize = SPI_WORD_SIZE_GET(spi_cfg->operation);
	data->initialized = true;

	ctx->config = spi_cfg;

	return 0;
}

#ifdef CONFIG_SPI_BEE_INTERRUPT
/* Kick off a transfer that completes from the DMA callbacks or the ISR. */
static int spi_bee_start_transfer(const struct device *dev, bool use_dma)
{
	struct spi_bee_data *data = dev->data;
	const struct spi_bee_config *config = dev->config;
	SPI_TypeDef *spi = (SPI_TypeDef *)config->reg;

#if defined(CONFIG_SPI_BEE_DMA)
	if (use_dma) {
		return spi_bee_start_dma_transceive(dev);
	}
#else
	ARG_UNUSED(use_dma);
#endif /* CONFIG_SPI_BEE_DMA */

	SPI_INTConfig(spi, spi_bee_irq_mask(data->direction), ENABLE);
	spi_bee_enable(dev);

	return 0;
}
#endif /* CONFIG_SPI_BEE_INTERRUPT */

static int spi_bee_transceive_impl(const struct device *dev, const struct spi_config *spi_cfg,
				   const struct spi_buf_set *tx_bufs,
				   const struct spi_buf_set *rx_bufs, bool asynchronous,
				   spi_callback_t cb, void *userdata)
{
	struct spi_bee_data *data = dev->data;
	const struct spi_bee_config *config = dev->config;
	SPI_TypeDef *spi = (SPI_TypeDef *)config->reg;
	uint8_t dfs;
	size_t frames;
	bool use_dma = false;
	int ret;

	spi_context_lock(&data->ctx, asynchronous, cb, userdata, spi_cfg);
	ret = spi_bee_configure(dev, spi_cfg);
	if (ret < 0) {
		spi_context_release(&data->ctx, ret);
		return ret;
	}

	/* spi_bee_configure() sets datasize. */
	dfs = SPI_DATASIZE_TO_BYTE(data->datasize);
	spi_context_buffers_setup(&data->ctx, tx_bufs, rx_bufs, dfs);

	frames = MAX(spi_context_total_tx_len(&data->ctx),
		     spi_context_total_rx_len(&data->ctx)) / dfs;

	if (frames == 0) {
		data->direction = BEE_SPI_DIR_FULL;
	} else if (spi_context_total_tx_len(&data->ctx) == 0) {
		data->direction = BEE_SPI_DIR_RX;
	} else if (spi_context_total_rx_len(&data->ctx) == 0) {
		data->direction = BEE_SPI_DIR_TX;
	} else {
		data->direction = BEE_SPI_DIR_FULL;
	}

	if (config->is_slave) {
		/*
		 * A slave is clocked by the master and detects the end of a
		 * transfer from the received frames, so it stays full duplex.
		 */
		data->direction = BEE_SPI_DIR_FULL;
	}

#if defined(CONFIG_SPI_BEE_DMA)
	/*
	 * A single DMA channel is enough for a master transfer in that
	 * direction, the other cases fall back to interrupts.
	 */
	switch (data->direction) {
	case BEE_SPI_DIR_TX:
		use_dma = data->dma_tx.dma_dev != NULL;
		break;
	case BEE_SPI_DIR_RX:
		use_dma = data->dma_rx.dma_dev != NULL;
		break;
	default:
		use_dma = data->dma_rx.dma_dev && data->dma_tx.dma_dev;
		break;
	}
#endif

	if (data->direction == BEE_SPI_DIR_RX && !use_dma && frames > 65536) {
		LOG_ERR("RX-only transfer of %zu frames exceeds the controller limit", frames);
		spi_context_release(&data->ctx, -EINVAL);
		return -EINVAL;
	}

	data->tx_frames_left = data->direction == BEE_SPI_DIR_RX ? 0 : frames;
	data->rx_frames_left = data->direction == BEE_SPI_DIR_TX ? 0 : frames;

	if (!config->is_slave) {
		spi_context_cs_control(&data->ctx, true);
	}

	ret = spi_bee_prepare_direction(dev, data->direction, use_dma ? 1 : frames);
	if (ret < 0) {
		if (!config->is_slave) {
			spi_context_cs_control(&data->ctx, false);
		}
		spi_context_release(&data->ctx, ret);
		return ret;
	}

#ifndef CONFIG_SPI_BEE_INTERRUPT
	spi_bee_enable(dev);

	do {
		ret = spi_bee_frame_exchange(dev);
		if (ret < 0) {
			break;
		}
	} while (spi_bee_transfer_ongoing(dev));

	if (!config->is_slave) {
		spi_context_cs_control(&data->ctx, false);
	}

	SPI_Cmd(spi, DISABLE);

#ifdef CONFIG_SPI_ASYNC
	if (asynchronous) {
		/* The transfer is already done, report it through the callback */
		spi_context_complete(&data->ctx, dev, ret);
	}
#endif

	spi_context_release(&data->ctx, ret);
	return asynchronous ? 0 : ret;
#else
	ret = spi_bee_start_transfer(dev, use_dma);
	if (ret < 0) {
		if (!config->is_slave) {
			spi_context_cs_control(&data->ctx, false);
		}
		SPI_Cmd(spi, DISABLE);
		spi_context_release(&data->ctx, ret);
		return ret;
	}

	return asynchronous ? 0 : spi_context_wait_for_completion(&data->ctx);
#endif /* CONFIG_SPI_BEE_INTERRUPT */
}

static int spi_bee_transceive(const struct device *dev, const struct spi_config *spi_cfg,
			      const struct spi_buf_set *tx_bufs, const struct spi_buf_set *rx_bufs)
{
	return spi_bee_transceive_impl(dev, spi_cfg, tx_bufs, rx_bufs, false, NULL, NULL);
}

#ifdef CONFIG_SPI_ASYNC
static int spi_bee_transceive_async(const struct device *dev, const struct spi_config *spi_cfg,
				    const struct spi_buf_set *tx_bufs,
				    const struct spi_buf_set *rx_bufs, spi_callback_t cb,
				    void *userdata)
{
	return spi_bee_transceive_impl(dev, spi_cfg, tx_bufs, rx_bufs, true, cb, userdata);
}
#endif

static int spi_bee_release(const struct device *dev, const struct spi_config *config)
{
	struct spi_bee_data *data = dev->data;

	ARG_UNUSED(config);

	spi_context_unlock_unconditionally(&data->ctx);

	return 0;
}

#ifdef CONFIG_SPI_BEE_DMA
static int spi_bee_dma_init(const struct device *dev, bool is_rx)
{
	struct spi_bee_data *data = dev->data;
	const struct spi_bee_config *config = dev->config;
	SPI_TypeDef *spi = (SPI_TypeDef *)config->reg;
	struct spi_dma_stream *stream = is_rx ? &data->dma_rx : &data->dma_tx;
	uint32_t ch_filter = BIT(stream->dma_channel);
	int ret;

	if (!device_is_ready(stream->dma_dev)) {
		return -ENODEV;
	}

	/*
	 * Claim the devicetree-assigned channel through the DMA controller's
	 * allocation bitmap so that dma_request_channel() (e.g. a memory-to-memory
	 * user on the same controller) can never hand it out again. Using a
	 * BIT(channel) filter forces exactly the DT channel and fails loudly if it
	 * is already taken.
	 */
	ret = dma_request_channel(stream->dma_dev, &ch_filter);
	if (ret < 0) {
		LOG_ERR("SPI %s DMA channel %u already in use", is_rx ? "RX" : "TX",
			stream->dma_channel);
		return ret;
	}

	memset(&stream->blk_cfg, 0, sizeof(stream->blk_cfg));

	/* The memory side is set up for each transfer. */
	if (is_rx) {
		stream->blk_cfg.source_address = SPI_RX_FIFO_ADDR(spi);
	} else {
		stream->blk_cfg.dest_address = SPI_TX_FIFO_ADDR(spi);
	}
	stream->blk_cfg.source_addr_adj = stream->src_addr_increment;
	stream->blk_cfg.dest_addr_adj = stream->dst_addr_increment;

	stream->dma_cfg.head_block = &stream->blk_cfg;
	stream->dma_cfg.user_data = (void *)(uintptr_t)dev;

	return dma_config(stream->dma_dev, stream->dma_channel, &stream->dma_cfg);
}
#endif

static int spi_bee_init(const struct device *dev)
{
	struct spi_bee_data *data = dev->data;
	const struct spi_bee_config *cfg = dev->config;
	int ret;

	ret = pinctrl_apply_state(cfg->pcfg, PINCTRL_STATE_DEFAULT);
	if (ret) {
		LOG_ERR("Failed to apply pinctrl state");
		return ret;
	}

	(void)clock_control_on(BEE_CLOCK_CONTROLLER, (clock_control_subsys_t)&cfg->clkid);

#if defined(CONFIG_REALTEK_BEE_HAS_PCK600)
	/* Configure as default mode, or SPI slave will keep the SPI qactive on. */
	SPI_InitTypeDef spi_init_struct;
	SPI_TypeDef *spi = (SPI_TypeDef *)cfg->reg;

	SPI_StructInit(&spi_init_struct);
	SPI_Init(spi, &spi_init_struct);
#endif

#ifdef CONFIG_SPI_BEE_DMA
	if (data->dma_rx.dma_dev != NULL) {
		ret = spi_bee_dma_init(dev, true);
		if (ret < 0) {
			LOG_ERR("rx dma not ready");
		}
	}

	if (data->dma_tx.dma_dev != NULL) {
		ret = spi_bee_dma_init(dev, false);
		if (ret < 0) {
			LOG_ERR("tx dma not ready");
		}
	}

#endif

	ret = spi_context_cs_configure_all(&data->ctx);
	if (ret < 0) {
		return ret;
	}

#ifdef CONFIG_SPI_BEE_INTERRUPT
	cfg->irq_configure(true);
#endif

	spi_context_unlock_unconditionally(&data->ctx);

	return 0;
}

#ifdef CONFIG_DEVICE_DEINIT_SUPPORT
static int spi_bee_deinit(const struct device *dev)
{
	struct spi_bee_data *data = dev->data;
	const struct spi_bee_config *cfg = dev->config;

#ifdef CONFIG_MULTITHREADING
	/* Held until spi_bee_init() unlocks it again */
	if (k_sem_take(&data->ctx.lock, K_NO_WAIT) < 0) {
		return -EBUSY;
	}
#endif

#ifdef CONFIG_SPI_BEE_INTERRUPT
	cfg->irq_configure(false);
#endif

	SPI_Cmd((SPI_TypeDef *)cfg->reg, DISABLE);
	data->initialized = false;

#ifdef CONFIG_SPI_BEE_DMA
	/* spi_bee_dma_init() claims the channels again */
	if (data->dma_rx.dma_dev != NULL) {
		dma_stop(data->dma_rx.dma_dev, data->dma_rx.dma_channel);
		dma_release_channel(data->dma_rx.dma_dev, data->dma_rx.dma_channel);
	}

	if (data->dma_tx.dma_dev != NULL) {
		dma_stop(data->dma_tx.dma_dev, data->dma_tx.dma_channel);
		dma_release_channel(data->dma_tx.dma_dev, data->dma_tx.dma_channel);
	}
#endif

	(void)clock_control_off(BEE_CLOCK_CONTROLLER, (clock_control_subsys_t)&cfg->clkid);

	return pinctrl_bee_release(cfg->pcfg);
}
#endif /* CONFIG_DEVICE_DEINIT_SUPPORT */

static DEVICE_API(spi, spi_bee_driver_api) = {
	.transceive = spi_bee_transceive,
#ifdef CONFIG_SPI_ASYNC
	.transceive_async = spi_bee_transceive_async,
#endif
	.release = spi_bee_release,
};

#define SPI_DMA_CHANNEL_INIT(index, dir)                                                           \
	.dma_dev = DEVICE_DT_GET(BEE_DMA_CTLR(index, dir)),                                        \
	.dma_channel = DT_INST_DMAS_CELL_BY_NAME(index, dir, channel),                             \
	.dma_cfg =                                                                                 \
		{                                                                                  \
			.dma_slot = DT_INST_DMAS_CELL_BY_NAME(index, dir, slot),                   \
			.channel_direction =                                                       \
				BEE_DMA_CONFIG_DIRECTION(BEE_DMA_CHANNEL_CONFIG(index, dir)),      \
			.channel_priority =                                                        \
				BEE_DMA_CONFIG_PRIORITY(BEE_DMA_CHANNEL_CONFIG(index, dir)),       \
			.source_data_size = BEE_DMA_CONFIG_SOURCE_DATA_SIZE(                       \
				BEE_DMA_CHANNEL_CONFIG(index, dir)),                               \
			.dest_data_size = BEE_DMA_CONFIG_DESTINATION_DATA_SIZE(                    \
				BEE_DMA_CHANNEL_CONFIG(index, dir)),                               \
			.source_burst_length =                                                     \
				BEE_DMA_CONFIG_SOURCE_MSIZE(BEE_DMA_CHANNEL_CONFIG(index, dir)),   \
			.dest_burst_length = BEE_DMA_CONFIG_DESTINATION_MSIZE(                     \
				BEE_DMA_CHANNEL_CONFIG(index, dir)),                               \
			.block_count = 1,                                                          \
			.dma_callback = spi_bee_dma_##dir##_cb,                                    \
	},                                                                                         \
	.src_addr_increment = BEE_DMA_CONFIG_SOURCE_ADDR_INC(BEE_DMA_CHANNEL_CONFIG(index, dir)),  \
	.dst_addr_increment =                                                                      \
		BEE_DMA_CONFIG_DESTINATION_ADDR_INC(BEE_DMA_CHANNEL_CONFIG(index, dir)),

#if defined(CONFIG_SPI_BEE_DMA)
#define SPI_DMA_CHANNEL(index, dir)                                                                \
	.dma_##dir = {COND_CODE_1(DT_INST_DMAS_HAS_NAME(index, dir),                               \
				  (SPI_DMA_CHANNEL_INIT(index, dir)), ())},
#else
#define SPI_DMA_CHANNEL(index, dir)
#endif

#define SPI_BEE_IRQ_CONFIGURE(index)                                                               \
	static void spi_bee_irq_config_##index(bool enable)                                        \
	{                                                                                          \
		if (!enable) {                                                                     \
			irq_disable(DT_INST_IRQN(index));                                          \
			return;                                                                    \
		}                                                                                  \
		IRQ_CONNECT(DT_INST_IRQN(index), DT_INST_IRQ(index, priority), spi_bee_isr,        \
			    DEVICE_DT_INST_GET(index), 0);                                         \
		irq_enable(DT_INST_IRQN(index));                                                   \
	}

#define BEE_SPI_INIT(index)                                                                        \
	PINCTRL_DT_INST_DEFINE(index);                                                             \
	IF_ENABLED(CONFIG_SPI_BEE_INTERRUPT,                                                       \
		   (SPI_BEE_IRQ_CONFIGURE(index)));                       \
	static struct spi_bee_data spi_bee_data_##index = {                                        \
		SPI_CONTEXT_INIT_LOCK(spi_bee_data_##index, ctx),                                  \
		SPI_CONTEXT_INIT_SYNC(spi_bee_data_##index, ctx),                                  \
		SPI_CONTEXT_CS_GPIOS_INITIALIZE(DT_DRV_INST(index), ctx).initialized = false,      \
		SPI_DMA_CHANNEL(index, rx) SPI_DMA_CHANNEL(index, tx)};                            \
	static const struct spi_bee_config spi_bee_config_##index = {                              \
		.reg = DT_INST_REG_ADDR(index),                                                    \
		.clkid = DT_INST_CLOCKS_CELL(index, id),                                           \
		.pcfg = PINCTRL_DT_INST_DEV_CONFIG_GET(index),                                     \
		.is_slave = DT_INST_PROP_OR(index, is_slave, false),                               \
		IF_ENABLED(CONFIG_SPI_BEE_INTERRUPT,                                               \
			   (.irq_configure = spi_bee_irq_config_##index))}; \
	DEVICE_DT_INST_DEINIT_DEFINE(index, &spi_bee_init, &spi_bee_deinit, NULL,                  \
				     &spi_bee_data_##index, &spi_bee_config_##index, POST_KERNEL,  \
				     CONFIG_SPI_INIT_PRIORITY, &spi_bee_driver_api);

DT_INST_FOREACH_STATUS_OKAY(BEE_SPI_INIT)
