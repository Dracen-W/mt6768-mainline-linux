// SPDX-License-Identifier: GPL-2.0-only
/*
 * FocalTech FT8719 SPI Touchscreen Driver
 *
 * Based on the FocalTech FT8719P Android vendor driver (V3.1 20190807):
 * Copyright (c) 2012-2019, FocalTech Systems, Ltd.
 * Copyright (C) 2021 XiaoMi, Inc.
 * Copyright (C) 2026 Dracen W <dracen1111@gmail.com>
 */

#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/completion.h>
#include <linux/container_of.h>
#include <linux/crc-ccitt.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/devm-helpers.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/firmware.h>
#include <linux/gfp_types.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/types.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <drm/drm_panel.h>

#define FT8719_MAX_POINTS		10
#define FT8719_TOUCH_RECORD_LEN		6
#define FT8719_TOUCH_REPORT_LEN		(2 + FT8719_MAX_POINTS * FT8719_TOUCH_RECORD_LEN)
/*
 * Hardware reads the 62-byte touch report together with a 28-byte trailing
 * gesture region in a single SPI data package; the trailing CRC-16 covers all
 * 90 bytes.
 */
#define FT8719_TOUCH_FRAME_LEN		90
#define FT8719_CRC_LEN			2
#define FT8719_RX_BUF_LEN		(FT8719_TOUCH_FRAME_LEN + FT8719_CRC_LEN)

#define FT8719_PKG_STATUS		0x05
#define FT8719_PKG_COMMAND		0xc0
#define FT8719_PKG_DATA			0x3f

#define FT8719_CTRL_WRITE		0x00
#define FT8719_CTRL_READ		(0x80 | 0x20) /* read + data CRC */
#define FT8719_CMD_MAX_LEN		12

#define FT8719_BUSY_DELAY_US		150
#define FT8719_BUSY_TIMEOUT_US		20000
#define FT8719_CS_HIGH_DELAY_US		150
#define FT8719_FIRST_BYTE_DELAY_US	30
#define FT8719_STATUS_MASK		0x81
#define FT8719_STATUS_IDLE_BOOT		0x00
#define FT8719_STATUS_IDLE_FW		0x01

#define FT8719_REG_CHIP_ID_H		0xa3
#define FT8719_REG_CHIP_ID_L		0x9f
#define FT8719_REG_POWER_MODE		0xa5
#define FT8719_REG_FW_VER		0xa6
#define FT8719_POWER_ACTIVE		0x00
#define FT8719_POWER_SLEEP		0x03

#define FT8719_CMD_START		0x55
#define FT8719_CMD_READ_ID		0x90
#define FT8719_CMD_START_APP		0x08
#define FT8719_ROMBOOT_WRITE		0xae
#define FT8719_ROMBOOT_ECC		0xcc
#define FT8719_ROMBOOT_ECC_READ		0xcd
#define FT8719_ROMBOOT_ECC_FINISH	0xce
#define FT8719_ROMBOOT_ECC_OK		0x00

#define FT8719_PRAM_BASE		0x000000
#define FT8719_APP_INFO_OFFSET		0x100
#define FT8719_FW_CHUNK			(4 * 1024 - 4)
#define FT8719_FW_MIN_LEN		0x120
#define FT8719_FW_RETRIES		3
#define FT8719_BOOT_RETRIES		10
#define FT8719_BOOT_DELAY_US		8000
#define FT8719_ECC_TIMEOUT_US		100000

#define FT8719_MODEL_APP		0x8719
#define FT8719_MODEL_ROM		0x87a9
#define FT8719_MODEL_PB			0x87b9

#define FT8719_HEADER_MASK		GENMASK(7, 4)
#define FT8719_HEADER_TOUCH		0x9
#define FT8719_COUNT_MASK		GENMASK(3, 0)
#define FT8719_EVENT_MASK		GENMASK(7, 6)
#define FT8719_ID_MASK			GENMASK(7, 4)
#define FT8719_COORD_MASK		GENMASK(11, 0)
#define FT8719_AREA_MASK		GENMASK(7, 4)
#define FT8719_MAX_AREA			15
#define FT8719_MAX_PRESSURE		255
#define FT8719_ROM_MARKER		0xef
#define FT8719_INVALID_MARKER		0xff

#define FT8719_EVENT_DOWN		0
#define FT8719_EVENT_UP			1
#define FT8719_EVENT_CONTACT		2
#define FT8719_EVENT_RESERVED		3

#define FT8719_MAX_SPI_FREQ_HZ		10000000
#define FT8719_DEFAULT_FW_NAME		"focaltech/ft8719.bin"

enum ft8719_report_state {
	FT8719_REPORT_TOUCH,
	FT8719_REPORT_IDLE,
	FT8719_REPORT_RECOVER,
};

struct ft8719_point {
	u8 id;
	u8 event;
	u16 x;
	u16 y;
	u8 pressure;
	u8 area;
};

static const char * const ft8719_supplies[] = {
	"vdd",
	"vio",
};

struct ft8719_spi {
	struct spi_device *spi;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[ARRAY_SIZE(ft8719_supplies)];
	struct mutex lock;
	struct work_struct recover_work;
	struct work_struct prepare_work;
	struct completion fw_done;
	struct drm_panel_follower panel_follower;

	const char *fw_name;
	u8 *fw_buf;
	size_t fw_size;

	/*
	 * Separate devm_kmalloc() allocations guarantee ARCH_DMA_MINALIGN
	 * alignment and cacheline isolation between the 1-byte package header
	 * and the payload transfer, satisfying MediaTek 4-byte DMA alignment.
	 */
	u8 *pkg_hdr;
	u8 *tx_buf;
	u8 *rx_buf;
	u8 frame[FT8719_TOUCH_FRAME_LEN];

	bool is_panel_follower;
	bool powered;
	bool fw_running;
	bool irq_enabled;
	bool suspended;
};

static u16 ft8719_firmware_ecc(const u8 *data, size_t len)
{
	u16 ecc = 0;
	size_t i;
	unsigned int bit;

	for (i = 0; i + 1 < len; i += 2) {
		ecc ^= get_unaligned_be16(&data[i]);
		for (bit = 0; bit < 16; bit++)
			ecc = (ecc >> 1) ^ ((ecc & 1) ? 0x8408 : 0);
	}

	return ecc;
}

static bool ft8719_model_supported(u16 model)
{
	return model == FT8719_MODEL_APP ||
	       model == FT8719_MODEL_ROM ||
	       model == FT8719_MODEL_PB;
}

static int ft8719_wire_xfer(struct ft8719_spi *ts, u8 pkg,
			    const void *tx_payload, void *rx_payload,
			    size_t payload_len)
{
	struct spi_transfer xfer[2] = { };
	struct spi_message msg;
	int ret;

	if (tx_payload && payload_len > FT8719_FW_CHUNK)
		return -EINVAL;
	if (rx_payload && payload_len > FT8719_RX_BUF_LEN)
		return -EINVAL;

	*ts->pkg_hdr = pkg;
	spi_message_init(&msg);

	xfer[0].tx_buf = ts->pkg_hdr;
	xfer[0].len = 1;
	if (payload_len) {
		xfer[0].delay.value = FT8719_FIRST_BYTE_DELAY_US;
		xfer[0].delay.unit = SPI_DELAY_UNIT_USECS;
	}
	spi_message_add_tail(&xfer[0], &msg);

	if (payload_len) {
		xfer[1].tx_buf = tx_payload;
		xfer[1].rx_buf = rx_payload;
		xfer[1].len = payload_len;
		spi_message_add_tail(&xfer[1], &msg);
	}

	ret = spi_sync(ts->spi, &msg);
	if (ret)
		return ret;

	usleep_range(FT8719_CS_HIGH_DELAY_US, FT8719_CS_HIGH_DELAY_US + 50);
	return 0;
}

static int ft8719_read_status(struct ft8719_spi *ts, u8 *status)
{
	int ret;

	ret = ft8719_wire_xfer(ts, FT8719_PKG_STATUS, NULL, ts->rx_buf, 1);
	if (ret)
		return ret;

	*status = ts->rx_buf[0];
	return 0;
}

static int ft8719_wait_idle(struct ft8719_spi *ts)
{
	const u8 expected = ts->fw_running ? FT8719_STATUS_IDLE_FW :
					     FT8719_STATUS_IDLE_BOOT;
	u8 status = 0xff;
	int ret, poll_ret;

	poll_ret = read_poll_timeout(ft8719_read_status, ret,
				     ret || (status & FT8719_STATUS_MASK) == expected,
				     FT8719_BUSY_DELAY_US,
				     FT8719_BUSY_TIMEOUT_US, true, ts, &status);
	if (ret)
		return ret;
	return poll_ret;
}

static int ft8719_send_command(struct ft8719_spi *ts, u8 ctrl,
			       const u8 *cmd, size_t cmdlen,
			       size_t datalen, bool append_len)
{
	size_t total = cmdlen + (append_len ? 2 : 0);

	if (total > FT8719_CMD_MAX_LEN)
		return -EINVAL;

	ts->tx_buf[0] = ctrl | (u8)total;
	memcpy(&ts->tx_buf[1], cmd, cmdlen);
	if (append_len)
		put_unaligned_be16(datalen, &ts->tx_buf[1 + cmdlen]);

	return ft8719_wire_xfer(ts, FT8719_PKG_COMMAND, ts->tx_buf, NULL,
				1 + total);
}

static int ft8719_send_data(struct ft8719_spi *ts, const u8 *data,
			    size_t datalen)
{
	if (datalen > FT8719_FW_CHUNK)
		return -EINVAL;

	memcpy(ts->tx_buf, data, datalen);
	return ft8719_wire_xfer(ts, FT8719_PKG_DATA, ts->tx_buf, NULL, datalen);
}

static int ft8719_read_data(struct ft8719_spi *ts, u8 *data, size_t datalen)
{
	size_t total = datalen + FT8719_CRC_LEN;
	u16 expected, received;
	int ret;

	if (datalen > FT8719_RX_BUF_LEN - FT8719_CRC_LEN)
		return -EINVAL;

	memset(ts->rx_buf, 0, total);
	ret = ft8719_wire_xfer(ts, FT8719_PKG_DATA, NULL, ts->rx_buf, total);
	if (ret)
		return ret;

	/* Copy payload before CRC check so callers can inspect ROM markers. */
	memcpy(data, ts->rx_buf, datalen);

	expected = crc_ccitt(0xffff, ts->rx_buf, datalen);
	received = get_unaligned_le16(&ts->rx_buf[datalen]);
	if (expected != received)
		return -EBADMSG;

	return 0;
}

static int ft8719_write(struct ft8719_spi *ts, const u8 *cmd, size_t cmdlen,
			const u8 *data, size_t datalen)
{
	bool append_len = ts->fw_running && data && datalen;
	int ret;

	if (!cmd || !cmdlen || cmdlen > FT8719_CMD_MAX_LEN)
		return -EINVAL;
	if (append_len && cmdlen + 2 > FT8719_CMD_MAX_LEN)
		return -EINVAL;

	ret = ft8719_wait_idle(ts);
	if (ret)
		return ret;

	ret = ft8719_send_command(ts, FT8719_CTRL_WRITE, cmd, cmdlen,
				  append_len ? datalen : 0, append_len);
	if (ret)
		return ret;

	if (data && datalen) {
		ret = ft8719_wait_idle(ts);
		if (ret)
			return ret;

		return ft8719_send_data(ts, data, datalen);
	}

	return 0;
}

static int ft8719_read(struct ft8719_spi *ts, const u8 *cmd, size_t cmdlen,
		       u8 *data, size_t datalen)
{
	int ret;

	if (!data || !datalen)
		return -EINVAL;

	if (cmd && cmdlen) {
		if (cmdlen + (ts->fw_running ? 2 : 0) > FT8719_CMD_MAX_LEN)
			return -EINVAL;

		ret = ft8719_wait_idle(ts);
		if (ret)
			return ret;

		ret = ft8719_send_command(ts, FT8719_CTRL_READ, cmd, cmdlen,
					  datalen, ts->fw_running);
		if (ret)
			return ret;

		ret = ft8719_wait_idle(ts);
		if (ret)
			return ret;
	}

	return ft8719_read_data(ts, data, datalen);
}

static int ft8719_write_reg(struct ft8719_spi *ts, u8 addr, u8 val)
{
	return ft8719_write(ts, &addr, 1, &val, 1);
}

static int ft8719_read_reg(struct ft8719_spi *ts, u8 addr, u8 *val)
{
	return ft8719_read(ts, &addr, 1, val, 1);
}

static int ft8719_read_app_id(struct ft8719_spi *ts, u16 *model)
{
	u8 hi, lo;
	int ret;

	ret = ft8719_read_reg(ts, FT8719_REG_CHIP_ID_H, &hi);
	if (ret)
		return ret;

	ret = ft8719_read_reg(ts, FT8719_REG_CHIP_ID_L, &lo);
	if (ret)
		return ret;

	*model = ((u16)hi << 8) | lo;
	return 0;
}

static int ft8719_read_boot_id(struct ft8719_spi *ts, u16 *model)
{
	static const u8 cmd = FT8719_CMD_READ_ID;
	u8 id[2];
	u16 found;
	int ret;

	ret = ft8719_read(ts, &cmd, 1, id, sizeof(id));
	if (ret)
		return ret;

	found = get_unaligned_be16(id);
	if (!ft8719_model_supported(found))
		return -ENODEV;

	*model = found;
	return 0;
}

static int ft8719_enter_boot(struct ft8719_spi *ts)
{
	static const u8 start_cmd = FT8719_CMD_START;
	unsigned int outer, attempt;
	u16 found = 0;

	ts->fw_running = false;

	for (outer = 0; outer < FT8719_BOOT_RETRIES; outer++) {
		gpiod_set_value_cansleep(ts->reset_gpio, 1);
		fsleep(2000);
		gpiod_set_value_cansleep(ts->reset_gpio, 0);
		fsleep(FT8719_BOOT_DELAY_US);

		for (attempt = 0; attempt < 3; attempt++) {
			int ret;

			ret = ft8719_write(ts, &start_cmd, 1, NULL, 0);
			if (ret)
				continue;

			fsleep(FT8719_BOOT_DELAY_US);
			if (ft8719_read_boot_id(ts, &found) == 0)
				return 0;
		}
	}

	dev_warn(&ts->spi->dev, "Failed to enter ROM bootloader\n");
	return -ENODEV;
}

static int ft8719_wait_ready(struct ft8719_spi *ts, unsigned int timeout_ms)
{
	u16 model = 0;
	int ret, poll_ret;

	ts->fw_running = true;
	poll_ret = read_poll_timeout(ft8719_read_app_id, ret,
				     !ret && model == FT8719_MODEL_APP,
				     20000, timeout_ms * 1000, false,
				     ts, &model);
	if (poll_ret) {
		ts->fw_running = false;
		return poll_ret;
	}

	return 0;
}

static int ft8719_firmware_check(const u8 *image, size_t size, size_t *code_len)
{
	u16 length, inverse;

	if (!image || size < FT8719_APP_INFO_OFFSET + 4)
		return -EINVAL;

	length = get_unaligned_be16(&image[FT8719_APP_INFO_OFFSET]);
	inverse = get_unaligned_be16(&image[FT8719_APP_INFO_OFFSET + 2]);
	if ((u32)length + (u32)inverse != 0xffff)
		return -EINVAL;
	if (length < FT8719_FW_MIN_LEN || (length & 1) || length > size)
		return -EINVAL;

	*code_len = length;
	return 0;
}

static int ft8719_write_pram(struct ft8719_spi *ts, const u8 *image,
			     size_t code_len)
{
	size_t offset;

	for (offset = 0; offset < code_len; offset += FT8719_FW_CHUNK) {
		size_t count = min_t(size_t, FT8719_FW_CHUNK, code_len - offset);
		u8 cmd[6];
		int ret;

		cmd[0] = FT8719_ROMBOOT_WRITE;
		put_unaligned_be24(FT8719_PRAM_BASE + offset, &cmd[1]);
		put_unaligned_be16(count, &cmd[4]);

		ret = ft8719_write(ts, cmd, sizeof(cmd), image + offset, count);
		if (ret)
			return ret;

		/* Required inter-chunk settling delay for 4 KiB PRAM writes. */
		fsleep(3000);
	}

	return 0;
}

static int ft8719_check_ecc(struct ft8719_spi *ts, const u8 *image,
			    size_t code_len)
{
	static const u8 finish_cmd = FT8719_ROMBOOT_ECC_FINISH;
	static const u8 read_cmd = FT8719_ROMBOOT_ECC_READ;
	u8 cmd[7], dev_bytes[2], status = 0xff;
	u16 expected, device;
	int ret, poll_ret;

	expected = ft8719_firmware_ecc(image, code_len);

	cmd[0] = FT8719_ROMBOOT_ECC;
	put_unaligned_be24(FT8719_PRAM_BASE, &cmd[1]);
	put_unaligned_be24(code_len, &cmd[4]);

	ret = ft8719_write(ts, cmd, sizeof(cmd), NULL, 0);
	if (ret)
		return ret;

	fsleep(2000);
	poll_ret = read_poll_timeout(ft8719_read, ret,
				     ret || status == FT8719_ROMBOOT_ECC_OK,
				     1000, FT8719_ECC_TIMEOUT_US, false,
				     ts, &finish_cmd, 1, &status, 1);
	if (ret)
		return ret;
	if (poll_ret)
		return poll_ret;

	ret = ft8719_read(ts, &read_cmd, 1, dev_bytes, sizeof(dev_bytes));
	if (ret)
		return ret;

	device = get_unaligned_be16(dev_bytes);
	if (device != expected) {
		dev_err(&ts->spi->dev,
			"PRAM ECC mismatch: device 0x%04x != expected 0x%04x\n",
			device, expected);
		return -EBADMSG;
	}

	return 0;
}

static int ft8719_download_firmware(struct ft8719_spi *ts, const u8 *image,
				    size_t size)
{
	static const u8 start_app = FT8719_CMD_START_APP;
	size_t code_len = 0;
	unsigned int attempt;
	int ret;

	ret = ft8719_firmware_check(image, size, &code_len);
	if (ret) {
		dev_err(&ts->spi->dev, "Invalid firmware header (%zu B)\n",
			size);
		return ret;
	}

	for (attempt = 0; attempt < FT8719_FW_RETRIES; attempt++) {
		ret = ft8719_enter_boot(ts);
		if (ret)
			continue;

		ret = ft8719_write_pram(ts, image, code_len);
		if (ret) {
			dev_warn(&ts->spi->dev,
				 "PRAM write attempt %u failed: %d\n",
				 attempt, ret);
			continue;
		}

		ret = ft8719_check_ecc(ts, image, code_len);
		if (ret) {
			dev_warn(&ts->spi->dev,
				 "PRAM ECC attempt %u failed: %d\n",
				 attempt, ret);
			continue;
		}

		ret = ft8719_write(ts, &start_app, 1, NULL, 0);
		if (ret)
			continue;

		msleep(200);
		ret = ft8719_wait_ready(ts, 200);
		if (ret == 0) {
			u8 fw_ver = 0;

			ret = ft8719_read_reg(ts, FT8719_REG_FW_VER, &fw_ver);
			if (ret)
				dev_warn(&ts->spi->dev,
					 "Failed to read firmware version: %d\n",
					 ret);
			dev_info(&ts->spi->dev,
				 "Firmware loaded (%zu B, ver 0x%02x)\n",
				 code_len, fw_ver);
			return 0;
		}
	}

	ts->fw_running = false;
	return ret ? ret : -EIO;
}

static void ft8719_release_all_touches(struct ft8719_spi *ts)
{
	unsigned int i;

	for (i = 0; i < FT8719_MAX_POINTS; i++) {
		input_mt_slot(ts->input, i);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, false);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void ft8719_flush_frame(struct ft8719_spi *ts)
{
	/* Discard any stale ROM or boot frame latched before enabling IRQ. */
	ft8719_read_data(ts, ts->frame, sizeof(ts->frame));
}

static int ft8719_read_report(struct ft8719_spi *ts, u8 *frame, size_t len,
			      enum ft8719_report_state *state)
{
	int ret;

	if (len < FT8719_TOUCH_REPORT_LEN)
		return -EINVAL;

	ret = ft8719_read_data(ts, frame, len);
	if (ret == 0 || ret == -EBADMSG) {
		bool rom_marker = (ret == -EBADMSG &&
				   frame[0] == FT8719_ROM_MARKER) ||
				  (frame[1] == FT8719_ROM_MARKER &&
				   frame[2] == FT8719_ROM_MARKER &&
				   frame[3] == FT8719_ROM_MARKER);
		bool ff_marker = frame[1] == FT8719_INVALID_MARKER &&
				 frame[2] == FT8719_INVALID_MARKER &&
				 frame[3] == FT8719_INVALID_MARKER &&
				 frame[4] == FT8719_INVALID_MARKER &&
				 frame[5] == FT8719_INVALID_MARKER;
		bool all_zero = ret == -EBADMSG &&
				!memchr_inv(ts->rx_buf, 0, len + FT8719_CRC_LEN);

		if (rom_marker || ff_marker || all_zero) {
			*state = FT8719_REPORT_RECOVER;
			return 0;
		}
		if (ret == -EBADMSG) {
			if (FIELD_GET(FT8719_HEADER_MASK, frame[0]) !=
			    FT8719_HEADER_TOUCH) {
				*state = FT8719_REPORT_IDLE;
				return 0;
			}
			dev_dbg_ratelimited(&ts->spi->dev,
					    "Touch frame CRC mismatch\n");
			return -EBADMSG;
		}
	}
	if (ret)
		return ret;

	if (FIELD_GET(FT8719_HEADER_MASK, frame[0]) == FT8719_HEADER_TOUCH)
		*state = FT8719_REPORT_TOUCH;
	else
		*state = FT8719_REPORT_IDLE;

	return 0;
}

static int ft8719_parse_points(const u8 *frame, size_t len,
			       struct ft8719_point *points)
{
	unsigned int active_count, i;
	int found = 0;

	if (len < FT8719_TOUCH_REPORT_LEN ||
	    FIELD_GET(FT8719_HEADER_MASK, frame[0]) != FT8719_HEADER_TOUCH)
		return -EPROTO;

	active_count = FIELD_GET(FT8719_COUNT_MASK, frame[1]);
	if (active_count > FT8719_MAX_POINTS)
		return -EPROTO;

	for (i = 0; i < FT8719_MAX_POINTS; i++) {
		size_t base = 2 + i * FT8719_TOUCH_RECORD_LEN;
		u8 id = FIELD_GET(FT8719_ID_MASK, frame[base + 2]);
		u8 event = FIELD_GET(FT8719_EVENT_MASK, frame[base]);

		if (id >= FT8719_MAX_POINTS)
			break;
		if (event == FT8719_EVENT_RESERVED)
			continue;
		if (!active_count &&
		    (event == FT8719_EVENT_DOWN || event == FT8719_EVENT_CONTACT))
			return -EPROTO;

		points[found].id = id;
		points[found].event = event;
		points[found].x = FIELD_GET(FT8719_COORD_MASK,
					    get_unaligned_be16(&frame[base]));
		points[found].y = FIELD_GET(FT8719_COORD_MASK,
					    get_unaligned_be16(&frame[base + 2]));
		points[found].pressure = frame[base + 4];
		points[found].area = FIELD_GET(FT8719_AREA_MASK, frame[base + 5]);
		found++;
	}

	return found;
}

static irqreturn_t ft8719_irq_handler(int irq, void *dev_id)
{
	struct ft8719_spi *ts = dev_id;
	struct ft8719_point pts[FT8719_MAX_POINTS];
	bool need_recover = false;

	scoped_guard(mutex, &ts->lock) {
		enum ft8719_report_state state;
		int ret, count, i;

		if (!ts->fw_running || ts->suspended)
			return IRQ_HANDLED;

		ret = ft8719_read_report(ts, ts->frame, sizeof(ts->frame),
					 &state);
		if (ret)
			return IRQ_HANDLED;

		if (state == FT8719_REPORT_RECOVER) {
			ts->fw_running = false;
			ft8719_release_all_touches(ts);
			need_recover = true;
		} else if (state == FT8719_REPORT_TOUCH) {
			count = ft8719_parse_points(ts->frame,
						    sizeof(ts->frame), pts);
			if (count < 0)
				return IRQ_HANDLED;

			for (i = 0; i < count; i++) {
				bool active = pts[i].event == FT8719_EVENT_DOWN ||
					      pts[i].event == FT8719_EVENT_CONTACT;

				input_mt_slot(ts->input, pts[i].id);
				input_mt_report_slot_state(ts->input,
							   MT_TOOL_FINGER,
							   active);
				if (active) {
					touchscreen_report_pos(ts->input,
							       &ts->prop,
							       pts[i].x,
							       pts[i].y, true);
					input_report_abs(ts->input,
							 ABS_MT_PRESSURE,
							 pts[i].pressure);
					input_report_abs(ts->input,
							 ABS_MT_TOUCH_MAJOR,
							 pts[i].area);
				}
			}

			input_mt_sync_frame(ts->input);
			input_sync(ts->input);
		}
	}

	if (need_recover) {
		dev_warn_ratelimited(&ts->spi->dev,
				     "Controller reset detected, scheduling firmware reload\n");
		schedule_work(&ts->recover_work);
	}

	return IRQ_HANDLED;
}

static void ft8719_recover_work(struct work_struct *work)
{
	struct ft8719_spi *ts = container_of(work, struct ft8719_spi, recover_work);
	int ret;

	guard(mutex)(&ts->lock);

	if (ts->suspended)
		return;

	if (!ts->fw_buf || !ts->fw_size) {
		dev_err(&ts->spi->dev,
			"Cannot recover controller: no cached firmware image\n");
		return;
	}

	ft8719_release_all_touches(ts);
	ret = ft8719_download_firmware(ts, ts->fw_buf, ts->fw_size);
	if (ret) {
		dev_err(&ts->spi->dev, "Firmware recovery failed: %d\n", ret);
		return;
	}

	ft8719_flush_frame(ts);
}

static void ft8719_fw_load(struct ft8719_spi *ts, const struct firmware *fw)
{
	bool enable = false;
	size_t code_len = 0;
	int ret;

	if (!fw) {
		dev_err(&ts->spi->dev,
			"Firmware '%s' not found; touch inactive\n",
			ts->fw_name);
		return;
	}

	ret = ft8719_firmware_check(fw->data, fw->size, &code_len);
	if (ret) {
		dev_err(&ts->spi->dev, "Invalid firmware '%s' (%zu B)\n",
			ts->fw_name, fw->size);
		return;
	}

	scoped_guard(mutex, &ts->lock) {
		ret = ft8719_download_firmware(ts, fw->data, fw->size);
		if (ret) {
			dev_err(&ts->spi->dev,
				"Initial firmware download failed: %d\n", ret);
			return;
		}

		/*
		 * Use plain kmemdup() (freed by probe-registered devm action)
		 * rather than devm_kmemdup() inside an asynchronous callback,
		 * and bound the cached copy to the validated PRAM code_len.
		 */
		ts->fw_buf = kmemdup(fw->data, code_len, GFP_KERNEL);
		if (ts->fw_buf)
			ts->fw_size = code_len;
		else
			dev_warn(&ts->spi->dev,
				 "Failed to cache firmware; ESD/resume reload unavailable\n");

		ft8719_flush_frame(ts);

		if (!ts->irq_enabled && !ts->suspended) {
			ts->irq_enabled = true;
			enable = true;
		}
	}

	if (enable)
		enable_irq(ts->spi->irq);
}

static void ft8719_fw_cb(const struct firmware *fw, void *context)
{
	struct ft8719_spi *ts = context;

	ft8719_fw_load(ts, fw);
	release_firmware(fw);
	complete_all(&ts->fw_done);
}

static void ft8719_free_fw_buf(void *data)
{
	struct ft8719_spi *ts = data;

	kfree(ts->fw_buf);
	ts->fw_buf = NULL;
	ts->fw_size = 0;
}

static void ft8719_wait_fw_cb(void *data)
{
	struct ft8719_spi *ts = data;

	wait_for_completion(&ts->fw_done);
}

static int ft8719_power_on_locked(struct ft8719_spi *ts)
{
	int ret;

	if (ts->powered)
		return 0;

	/* Hold reset asserted while enabling power rails for deterministic boot. */
	gpiod_set_value_cansleep(ts->reset_gpio, 1);

	ret = regulator_bulk_enable(ARRAY_SIZE(ts->supplies), ts->supplies);
	if (ret) {
		dev_err(&ts->spi->dev, "Failed to enable regulators: %d\n", ret);
		return ret;
	}

	fsleep(5000);
	gpiod_set_value_cansleep(ts->reset_gpio, 0);
	fsleep(12000);
	ts->powered = true;

	return 0;
}

static void ft8719_power_off_locked(struct ft8719_spi *ts)
{
	if (!ts->powered)
		return;

	gpiod_set_value_cansleep(ts->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(ts->supplies), ts->supplies);
	ts->powered = false;
}

static void ft8719_power_off_action(void *data)
{
	struct ft8719_spi *ts = data;

	guard(mutex)(&ts->lock);
	ft8719_power_off_locked(ts);
}

static void ft8719_quiesce(struct ft8719_spi *ts, bool power_off)
{
	bool was_enabled;
	int ret;

	scoped_guard(mutex, &ts->lock)
		ts->suspended = true;

	/*
	 * Drain prepare_work first so it cannot re-enable the IRQ, then
	 * disable the IRQ to drain any in-flight ISR before cancelling
	 * recover_work. All blocking waits happen outside ts->lock.
	 */
	cancel_work_sync(&ts->prepare_work);

	scoped_guard(mutex, &ts->lock) {
		was_enabled = ts->irq_enabled;
		ts->irq_enabled = false;
	}

	if (was_enabled)
		disable_irq(ts->spi->irq);

	cancel_work_sync(&ts->recover_work);

	guard(mutex)(&ts->lock);

	ft8719_release_all_touches(ts);
	if (ts->fw_running) {
		ret = ft8719_write_reg(ts, FT8719_REG_POWER_MODE,
				       FT8719_POWER_SLEEP);
		if (ret)
			dev_warn(&ts->spi->dev,
				 "Failed to enter sleep mode: %d\n", ret);
	}

	if (power_off) {
		ts->fw_running = false;
		ft8719_power_off_locked(ts);
	}
}

static void ft8719_prepare_work(struct work_struct *work)
{
	struct ft8719_spi *ts = container_of(work, struct ft8719_spi,
					     prepare_work);
	const struct firmware *fw = NULL;
	bool need_fw, enable = false;
	u8 *cached = NULL;
	size_t code_len = 0;
	int ret;

	scoped_guard(mutex, &ts->lock) {
		if (ts->suspended)
			return;
		need_fw = !ts->fw_buf;
	}

	if (need_fw) {
		ret = request_firmware(&fw, ts->fw_name, &ts->spi->dev);
		if (ret) {
			dev_err(&ts->spi->dev,
				"Failed to load firmware '%s': %d\n",
				ts->fw_name, ret);
			return;
		}

		ret = ft8719_firmware_check(fw->data, fw->size, &code_len);
		if (ret) {
			dev_err(&ts->spi->dev,
				"Invalid firmware '%s' (%zu B)\n",
				ts->fw_name, fw->size);
			release_firmware(fw);
			return;
		}

		cached = kmemdup(fw->data, code_len, GFP_KERNEL);
		release_firmware(fw);
		if (!cached)
			return;
	}

	scoped_guard(mutex, &ts->lock) {
		if (cached && !ts->fw_buf) {
			ts->fw_buf = cached;
			ts->fw_size = code_len;
			cached = NULL;
		}

		if (!ts->suspended && ts->fw_buf &&
		    !ft8719_power_on_locked(ts)) {
			ret = ft8719_download_firmware(ts, ts->fw_buf,
						       ts->fw_size);
			if (ret) {
				dev_err(&ts->spi->dev,
					"Panel-prepare firmware download failed: %d\n",
					ret);
				ft8719_power_off_locked(ts);
			} else {
				ft8719_flush_frame(ts);
				if (!ts->irq_enabled) {
					ts->irq_enabled = true;
					enable = true;
				}
			}
		}
	}

	kfree(cached);

	if (enable)
		enable_irq(ts->spi->irq);
}

static int ft8719_panel_prepared(struct drm_panel_follower *follower)
{
	struct ft8719_spi *ts = container_of(follower, struct ft8719_spi,
					     panel_follower);

	scoped_guard(mutex, &ts->lock)
		ts->suspended = false;

	schedule_work(&ts->prepare_work);

	return 0;
}

static int ft8719_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct ft8719_spi *ts = container_of(follower, struct ft8719_spi,
					     panel_follower);

	ft8719_quiesce(ts, true);

	return 0;
}

static const struct drm_panel_follower_funcs ft8719_panel_follower_funcs = {
	.panel_prepared = ft8719_panel_prepared,
	.panel_unpreparing = ft8719_panel_unpreparing,
};

static int ft8719_spi_probe(struct spi_device *spi)
{
	struct ft8719_spi *ts;
	struct input_dev *input;
	unsigned int i;
	int ret;

	if (spi->irq <= 0)
		return dev_err_probe(&spi->dev, -EINVAL,
				     "Missing touchscreen IRQ\n");

	spi->mode = (spi->mode & ~SPI_MODE_X_MASK) | SPI_MODE_1;
	spi->bits_per_word = 8;
	spi->max_speed_hz = min_not_zero(spi->max_speed_hz,
					 (u32)FT8719_MAX_SPI_FREQ_HZ);

	ret = spi_setup(spi);
	if (ret)
		return dev_err_probe(&spi->dev, ret, "spi_setup failed\n");

	ts = devm_kzalloc(&spi->dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	init_completion(&ts->fw_done);
	spi_set_drvdata(spi, ts);

	ret = devm_mutex_init(&spi->dev, &ts->lock);
	if (ret)
		return ret;

	ts->pkg_hdr = devm_kmalloc(&spi->dev, 1, GFP_KERNEL);
	ts->tx_buf = devm_kmalloc(&spi->dev, FT8719_FW_CHUNK, GFP_KERNEL);
	ts->rx_buf = devm_kmalloc(&spi->dev, FT8719_RX_BUF_LEN, GFP_KERNEL);
	if (!ts->pkg_hdr || !ts->tx_buf || !ts->rx_buf)
		return -ENOMEM;

	/* Hold reset asserted until power-on sequencing runs. */
	ts->reset_gpio = devm_gpiod_get(&spi->dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ts->reset_gpio))
		return dev_err_probe(&spi->dev, PTR_ERR(ts->reset_gpio),
				     "Failed to get reset GPIO\n");

	for (i = 0; i < ARRAY_SIZE(ts->supplies); i++)
		ts->supplies[i].supply = ft8719_supplies[i];

	ret = devm_regulator_bulk_get(&spi->dev, ARRAY_SIZE(ts->supplies),
				      ts->supplies);
	if (ret)
		return dev_err_probe(&spi->dev, ret,
				     "Failed to get regulators\n");

	ret = devm_add_action_or_reset(&spi->dev, ft8719_power_off_action, ts);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(&spi->dev, ft8719_free_fw_buf, ts);
	if (ret)
		return ret;

	if (device_property_read_string(&spi->dev, "firmware-name",
					&ts->fw_name))
		ts->fw_name = FT8719_DEFAULT_FW_NAME;

	input = devm_input_allocate_device(&spi->dev);
	if (!input)
		return -ENOMEM;

	input->name = "FocalTech FT8719 SPI Touchscreen";
	input->id.bustype = BUS_SPI;

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, 0, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, 0, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0,
			     FT8719_MAX_AREA, 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE, 0,
			     FT8719_MAX_PRESSURE, 0, 0);

	touchscreen_parse_properties(input, true, &ts->prop);
	if (!ts->prop.max_x || !ts->prop.max_y)
		return dev_err_probe(&spi->dev, -EINVAL,
				     "Missing touchscreen-size-x/y\n");

	ret = input_mt_init_slots(input, FT8719_MAX_POINTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return dev_err_probe(&spi->dev, ret,
				     "input_mt_init_slots failed\n");

	ts->input = input;

	/*
	 * Register work autocancel before IRQ, input registration, and
	 * follower/firmware hooks so LIFO teardown quiesces callbacks before
	 * freeing IRQ, works, cached firmware, regulators, and DMA buffers.
	 */
	ret = devm_work_autocancel(&spi->dev, &ts->recover_work,
				   ft8719_recover_work);
	if (ret)
		return ret;

	ret = devm_work_autocancel(&spi->dev, &ts->prepare_work,
				   ft8719_prepare_work);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(&spi->dev, spi->irq,
					NULL, ft8719_irq_handler,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(&spi->dev), ts);
	if (ret)
		return dev_err_probe(&spi->dev, ret,
				     "Failed to request IRQ %d\n", spi->irq);

	ret = input_register_device(input);
	if (ret)
		return dev_err_probe(&spi->dev, ret,
				     "input_register_device failed\n");

	if (drm_is_panel_follower(&spi->dev)) {
		ts->is_panel_follower = true;
		ts->suspended = true;
		ts->panel_follower.funcs = &ft8719_panel_follower_funcs;
		ret = devm_drm_panel_add_follower(&spi->dev,
						  &ts->panel_follower);
		if (ret)
			return dev_err_probe(&spi->dev, ret,
					     "Failed to register DRM panel follower\n");
		return 0;
	}

	scoped_guard(mutex, &ts->lock)
		ret = ft8719_power_on_locked(ts);
	if (ret)
		return ret;

	ret = request_firmware_nowait(THIS_MODULE, FW_ACTION_UEVENT,
				      ts->fw_name, &spi->dev, GFP_KERNEL,
				      ts, ft8719_fw_cb);
	if (ret)
		return dev_err_probe(&spi->dev, ret,
				     "Failed to schedule firmware load\n");

	return devm_add_action_or_reset(&spi->dev, ft8719_wait_fw_cb, ts);
}

static int ft8719_suspend(struct device *dev)
{
	struct ft8719_spi *ts = dev_get_drvdata(dev);

	if (ts->is_panel_follower)
		return 0;

	wait_for_completion(&ts->fw_done);
	ft8719_quiesce(ts, false);

	return 0;
}

static int ft8719_resume(struct device *dev)
{
	struct ft8719_spi *ts = dev_get_drvdata(dev);
	bool enable = false;
	int ret = 0;

	if (ts->is_panel_follower)
		return 0;

	scoped_guard(mutex, &ts->lock) {
		ts->suspended = false;

		if (ts->fw_running) {
			ret = ft8719_write_reg(ts, FT8719_REG_POWER_MODE,
					       FT8719_POWER_ACTIVE);
			if (!ret) {
				fsleep(10000);
				ret = ft8719_wait_ready(ts, 200);
			}
			if (ret)
				ts->fw_running = false;
		}

		if (!ts->fw_running && ts->fw_buf && ts->fw_size)
			ret = ft8719_download_firmware(ts, ts->fw_buf,
						       ts->fw_size);

		if (ret)
			dev_err(dev, "Failed to resume controller: %d\n", ret);

		if (ts->fw_running) {
			ft8719_flush_frame(ts);
			if (!ts->irq_enabled) {
				ts->irq_enabled = true;
				enable = true;
			}
		}
	}

	if (enable)
		enable_irq(ts->spi->irq);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ft8719_pm_ops, ft8719_suspend, ft8719_resume);

static const struct of_device_id ft8719_of_match[] = {
	{ .compatible = "focaltech,ft8719-spi" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ft8719_of_match);

static const struct spi_device_id ft8719_spi_id[] = {
	{ "ft8719-spi", 0 },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(spi, ft8719_spi_id);

static struct spi_driver ft8719_spi_driver = {
	.driver = {
		.name = "focaltech-ft8719-spi",
		.of_match_table = ft8719_of_match,
		.pm = pm_sleep_ptr(&ft8719_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = ft8719_spi_probe,
	.id_table = ft8719_spi_id,
};
module_spi_driver(ft8719_spi_driver);

MODULE_AUTHOR("Dracen W <dracen1111@gmail.com>");
MODULE_DESCRIPTION("FocalTech FT8719 SPI Touchscreen Driver");
MODULE_FIRMWARE(FT8719_DEFAULT_FW_NAME);
MODULE_LICENSE("GPL");
