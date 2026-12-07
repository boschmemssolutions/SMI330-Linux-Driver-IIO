// SPDX-License-Identifier: BSD-3-Clause OR GPL-2.0
/*
 * Parts of this file are created by GenAI by using GitHub Copilot.
 *
 * This file is provided under a dual BSD/GPLv2 license.  When using or
 * redistributing this file, you may do so under either license.
 *
 * Copyright (c) 2024,2025,2026 Robert Bosch GmbH. All rights reserved.
 *
 * GPL LICENSE
 *
 * This file is free software licensed under the terms of version 2
 * of the GNU General Public License, available from the file LICENSE-GPL
 * in the main directory of this source tree.
 *
 * BSD LICENSE
 *
 * BSD-3-Clause
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its
 *    contributors may be used to endorse or promote products derived from
 *    this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
 * (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
 * STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
 * IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 **/
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/units.h>
#include <linux/version.h>
#include <linux/workqueue.h>

#include <linux/iio/buffer.h>
#include <linux/iio/buffer_impl.h>
#include <linux/iio/events.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>

#include "smi330.h"

#define SMI330_CHIP_ID 0x42

#define SMI330_FIFO_MAX_LENGTH (SMI330_FIFO_SIZE / (sizeof(u16)))
/* FIFO words per sensor (XYZ) and per frame with both sensors */
#define SMI330_FIFO_SENSOR_WORDS 3
#define SMI330_FIFO_FRAME_LENGTH (2 * SMI330_FIFO_SENSOR_WORDS)
#define SMI330_FIFO_MAX_WM \
	((SMI330_FIFO_MAX_LENGTH - 1) - 3 * SMI330_FIFO_FRAME_LENGTH)
/* Time after which fifo_work offers held frames to the IIO buffer again */
#define SMI330_FIFO_RETRY_MS 10

#define SMI330_POWER_ON_DELAY 30000
#define SMI330_SC_ST_DELAY 50000
#define SMI330_SOFT_RESET_DELAY 2000
#define SMI330_SPI_SWITCH_DELAY 200
#define SMI330_FEAT_ENG_POLL 10000
#define SMI330_FEAT_ENG_TIMEOUT 1000000

/* Register map */
#define SMI330_CHIP_ID_REG 0x00
#define SMI330_ERR_REG 0x01
#define SMI330_STATUS_REG 0x02
#define SMI330_ACCEL_X_REG 0x03
#define SMI330_GYRO_X_REG 0x06
#define SMI330_TEMP_REG 0x09
#define SMI330_INT1_STATUS_REG 0x0D
#define SMI330_FEATURE_IO0_REG 0x10
#define SMI330_FEATURE_IO1_REG 0x11
#define SMI330_FEATURE_IO2_REG 0x12
#define SMI330_FEATURE_IO_STATUS_REG 0x14
#define SMI330_FIFO_FILL_LEVEL_REG 0x15
#define SMI330_FIFO_DATA_REG 0x16
#define SMI330_ACCEL_CFG_REG 0x20
#define SMI330_GYRO_CFG_REG 0x21
#define SMI330_ALT_ACCEL_CFG_REG 0x28
#define SMI330_ALT_GYRO_CFG_REG 0x29
#define SMI330_ALT_CONF_REG 0x2A
#define SMI330_ALT_STATUS_REG 0x2B
#define SMI330_FIFO_WATERMARK_REG 0x35
#define SMI330_FIFO_CONF_REG 0x36
#define SMI330_FIFO_CTRL_REG 0x37
#define SMI330_IO_INT_CTRL_REG 0x38
#define SMI330_INT_CONF_REG 0x39
#define SMI330_INT_MAP1_REG 0x3A
#define SMI330_INT_MAP2_REG 0x3B
#define SMI330_FEATURE_CTRL_REG 0x40
#define SMI330_FEATURE_DATA_ADDR_REG 0x41
#define SMI330_FEATURE_DATA_TX_REG 0x42
#define SMI330_FEATURE_DATA_STATUS_REG 0x43
#define SMI330_GYR_DP_OFF_X_REG 0x66
#define SMI330_GYR_DP_DGAIN_X_REG 0x67
#define SMI330_GYR_DP_OFF_Y_REG 0x68
#define SMI330_GYR_DP_DGAIN_Y_REG 0x69
#define SMI330_GYR_DP_OFF_Z_REG 0x6A
#define SMI330_GYR_DP_DGAIN_Z_REG 0x6B
#define SMI330_CMD_REG 0x7E
#define SMI330_RES_CFG_REG 0x7F

/* Register mask */
#define SMI330_CHIP_ID_MASK GENMASK(7, 0)
#define SMI330_ERR_FATAL_MASK BIT(0)
#define SMI330_ERR_ACC_CONF_MASK BIT(5)
#define SMI330_ERR_GYR_CONF_MASK BIT(6)
#define SMI330_STATUS_POR_MASK BIT(0)
#define SMI330_INT_STATUS_NOMO_MASK BIT(0)
#define SMI330_INT_STATUS_ANYMO_MASK BIT(1)
#define SMI330_INT_STATUS_TILT_MASK BIT(7)
#define SMI330_INT_STATUS_ACC_GYR_DRDY_MASK GENMASK(13, 12)
#define SMI330_INT_STATUS_FWM_MASK BIT(14)
#define SMI330_INT_STATUS_FFULL_MASK BIT(15)
#define SMI330_ST_SELECT_ACC_MASK BIT(0)
#define SMI330_ST_SELECT_GYR_MASK BIT(1)
#define SMI330_FEATURE_IO0_NOMO_X_EN_MASK BIT(0)
#define SMI330_FEATURE_IO0_NOMO_Y_EN_MASK BIT(1)
#define SMI330_FEATURE_IO0_NOMO_Z_EN_MASK BIT(2)
#define SMI330_FEATURE_IO0_ANYMO_X_EN_MASK BIT(3)
#define SMI330_FEATURE_IO0_ANYMO_Y_EN_MASK BIT(4)
#define SMI330_FEATURE_IO0_ANYMO_Z_EN_MASK BIT(5)
#define SMI330_FEATURE_IO0_TILT_EN_MASK BIT(11)
#define SMI330_FEATURE_IO1_ERROR_MASK GENMASK(3, 0)
#define SMI330_FEATURE_IO1_SC_COMPLETE_MASK BIT(4)
#define SMI330_FEATURE_IO1_SC_RESULT_MASK BIT(5)
#define SMI330_FEATURE_IO1_ST_RESULT_MASK BIT(6)
#define SMI330_FEATURE_IO1_STATE_MASK GENMASK(12, 11)
#define SMI330_FEATURE_IO1_STATE_SELF_CAL 1
#define SMI330_FEATURE_IO_STATUS_MASK BIT(0)
#define SMI330_FIFO_FILL_LEVEL_MASK GENMASK(10, 0)
#define SMI330_CFG_MASK GENMASK(15, 0)
#define SMI330_CFG_ODR_MASK GENMASK(3, 0)
#define SMI330_CFG_RANGE_MASK GENMASK(6, 4)
#define SMI330_CFG_BW_MASK BIT(7)
#define SMI330_CFG_AVG_NUM_MASK GENMASK(10, 8)
#define SMI330_CFG_MODE_MASK GENMASK(14, 12)
#define SMI330_ALT_CONF_ACC_EN_MASK BIT(0)
#define SMI330_ALT_CONF_GYR_EN_MASK BIT(4)
#define SMI330_ALT_CONF_EN_MASK \
	(SMI330_ALT_CONF_ACC_EN_MASK | SMI330_ALT_CONF_GYR_EN_MASK)
#define SMI330_ALT_CONF_RST_CONF_EN_MASK BIT(8)
#define SMI330_FIFO_WATERMARK_MASK GENMASK(9, 0)
#define SMI330_FIFO_CONF_MASK GENMASK(11, 9)
#define SMI330_FIFO_CONF_TEMP_MASK BIT(11)
#define SMI330_FIFO_CONF_ACC_EN_MASK BIT(9)
#define SMI330_FIFO_CONF_GYR_EN_MASK BIT(10)
#define SMI330_FIFO_CTRL_FLUSH_MASK BIT(0)
#define SMI330_IO_INT_CTRL_INT1_MASK GENMASK(2, 0)
#define SMI330_IO_INT_CTRL_INT2_MASK GENMASK(10, 8)
#define SMI330_INT_CONF_LATCH_MASK BIT(0)
#define SMI330_INT_MAP1_TILT_MASK GENMASK(15, 14)
#define SMI330_INT_MAP1_ANYMO_MASK GENMASK(3, 2)
#define SMI330_INT_MAP1_NOMO_MASK GENMASK(1, 0)
#define SMI330_INT_MAP2_FIFO_FULL_MASK GENMASK(15, 14)
#define SMI330_INT_MAP2_FIFO_WM_MASK GENMASK(13, 12)
#define SMI330_INT_MAP2_ACC_DRDY_MASK GENMASK(11, 10)
#define SMI330_INT_MAP2_GYR_DRDY_MASK GENMASK(9, 8)
#define SMI330_INT_MAP2_FIFO_MASK \
	(SMI330_INT_MAP2_FIFO_FULL_MASK | SMI330_INT_MAP2_FIFO_WM_MASK)
#define SMI330_INT_MAP2_DRDY_MASK \
	(SMI330_INT_MAP2_ACC_DRDY_MASK | SMI330_INT_MAP2_GYR_DRDY_MASK)
#define SMI330_FEATURE_DATA_STATUS_TX_READY_MASK BIT(1)

/* Register values */
#define SMI330_FEATURE_IO2_STARTUP_CONFIG 0x012C
#define SMI330_IO_INT_CTRL_LVL BIT(0)
#define SMI330_IO_INT_CTRL_OD BIT(1)
#define SMI330_IO_INT_CTRL_EN BIT(2)
#define SMI330_FEATURE_CTRL_ENABLE BIT(0)
#define SMI330_CMD_SELF_CALIBRATION (BIT(0) | BIT(8))
#define SMI330_CMD_SELF_TEST BIT(8)
#define SMI330_CMD_SELF_CALIBRATION_ABORT BIT(9)
#define SMI330_CMD_SOFT_RESET 0xDEAF

/* Extended register map */
#define SMI330_GYRO_SC_ST_VALUES_EX_REG 0x28
#define SMI330_GYRO_SC_SELECT_EX_REG 0x26
#define SMI330_ST_SELECT_EX_REG 0x25
#define SMI330_ST_RESULT_EX_REG 0x24
#define SMI330_ALT_CONF_CHG_EX_REG 0x23
#define SMI330_TILT_2_EX_REG 0x22
#define SMI330_TILT_1_EX_REG 0x21
#define SMI330_NOMO_3_EX_REG 0x0A
#define SMI330_NOMO_2_EX_REG 0x09
#define SMI330_NOMO_1_EX_REG 0x08
#define SMI330_ANYMO_3_EX_REG 0x07
#define SMI330_ANYMO_2_EX_REG 0x06
#define SMI330_ANYMO_1_EX_REG 0x05

/* Extended register mask */
#define SMI330_GYRO_SC_SELECT_ALL_MASK GENMASK(2, 0)
#define SMI330_ST_SELECT_ACC_GYR_MASK GENMASK(1, 0)
#define SMI330_ST_ACC_SUCCESS_MASK GENMASK(2, 0)
#define SMI330_ST_GYR_SUCCESS_MASK GENMASK(6, 3)
#define SMI330_ALT_CONF_CHG_USER_MASK GENMASK(7, 4)
#define SMI330_ALT_CONF_CHG_ALT_MASK GENMASK(3, 0)
#define SMI330_TILT2_BETA_ACC_MEAN_MASK GENMASK(15, 0)
#define SMI330_TILT1_MIN_ANGLE_MASK GENMASK(15, 8)
#define SMI330_TILT1_SEGMENT_SIZE_MASK GENMASK(7, 0)
#define SMI330_MOTION3_WAIT_TIME_MASK GENMASK(15, 13)
#define SMI330_MOTION3_DURATION_MASK GENMASK(12, 0)
#define SMI330_MOTION2_HYSTERESIS_MASK GENMASK(9, 0)
#define SMI330_MOTION1_ACC_REF_MASK BIT(12)
#define SMI330_MOTION1_SLOPE_THRES_MASK GENMASK(11, 0)

/* T°C = (temp / 256) + 23 */
#define SMI330_TEMP_OFFSET 5888 /* 23 * 256 */
#define SMI330_TEMP_SCALE 3906250 /* (1 / 256) * 1e9 => 3.90625 m°C/LSB */
#define SMI330_TEMP_INVALID 0x8000

/*
 * Macros are checked by name rather than by version: distribution kernels,
 * e.g. Ubuntu 5.15, backport some of them.
 */
#ifndef field_prep
#define field_prep(mask, val)                                        \
	({                                                           \
		__auto_type __mask = (mask);                         \
		typeof(__mask) __val = (val);                        \
		unsigned int __shift = BITS_PER_TYPE(__mask) <= 32 ? \
						     __ffs(__mask) :       \
						     __ffs64(__mask);      \
		(__val << __shift) & __mask;                         \
	})
#endif

#ifndef field_get
#define field_get(mask, reg)                                         \
	({                                                           \
		__auto_type __mask = (mask);                         \
		typeof(__mask) __reg = (reg);                        \
		unsigned int __shift = BITS_PER_TYPE(__mask) <= 32 ? \
						     __ffs(__mask) :       \
						     __ffs64(__mask);      \
		(__reg & __mask) >> __shift;                         \
	})
#endif

#ifndef IIO_DECLARE_BUFFER_WITH_TS
#define IIO_DECLARE_BUFFER_WITH_TS(type, name, count)          \
	type name[ALIGN((count), sizeof(s64) / sizeof(type)) + \
		  sizeof(s64) / sizeof(type)]
#endif

/* write_event_config() takes the state as bool since 6.13 */
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 13, 0)
#define SMI330_EVENT_STATE int
#else
#define SMI330_EVENT_STATE bool
#endif

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 15, 0)
static inline bool iio_device_claim_direct(struct iio_dev *indio_dev)
{
	return !iio_device_claim_direct_mode(indio_dev);
}

#define iio_device_release_direct(indio_dev) \
	iio_device_release_direct_mode(indio_dev)
#endif

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 12, 0)
static int iio_device_suspend_triggering(struct iio_dev *indio_dev)
{
	if (indio_dev->pollfunc && indio_dev->pollfunc->irq > 0)
		disable_irq(indio_dev->pollfunc->irq);

	return 0;
}

static int iio_device_resume_triggering(struct iio_dev *indio_dev)
{
	if (indio_dev->pollfunc && indio_dev->pollfunc->irq > 0)
		enable_irq(indio_dev->pollfunc->irq);

	return 0;
}
#endif

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 4, 0)
#define iio_trigger_poll_nested(trig) iio_trigger_poll_chained((trig))
#endif

/* Not every architecture defines ARCH_DMA_MINALIGN before 6.5 */
#ifndef IIO_DMA_MINALIGN
#define IIO_DMA_MINALIGN ARCH_KMALLOC_MINALIGN
#endif

#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 19, 0)
#define iio_device_get_current_mode(indio_dev) (indio_dev)->currentmode
#endif

/* A function: distribution kernels may declare it although older than 5.18 */
#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 18, 0)
static int smi330_fwnode_irq_get_byname(const struct fwnode_handle *fwnode,
					const char *name)
{
	int index;

	if (!name)
		return -EINVAL;

	index = fwnode_property_match_string(fwnode, "interrupt-names", name);
	if (index < 0)
		return index;

	return fwnode_irq_get(fwnode, index);
}

#define fwnode_irq_get_byname smi330_fwnode_irq_get_byname
#endif

// clang-format off
#define SMI330_ACCEL_CHANNEL(_axis) {					\
	.type = IIO_ACCEL,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type =					\
		BIT(IIO_CHAN_INFO_ENABLE) |				\
		BIT(IIO_CHAN_INFO_SAMP_FREQ) |                          \
		BIT(IIO_CHAN_INFO_SCALE) |				\
		BIT(IIO_CHAN_INFO_OVERSAMPLING_RATIO) |			\
		BIT(IIO_CHAN_INFO_LOW_PASS_FILTER_3DB_FREQUENCY),	\
	.info_mask_shared_by_type_available =				\
		BIT(IIO_CHAN_INFO_ENABLE) |				\
		BIT(IIO_CHAN_INFO_SCALE) |				\
		BIT(IIO_CHAN_INFO_OVERSAMPLING_RATIO) |			\
		BIT(IIO_CHAN_INFO_LOW_PASS_FILTER_3DB_FREQUENCY),	\
	.info_mask_shared_by_dir_available =				\
		BIT(IIO_CHAN_INFO_SAMP_FREQ),				\
	.scan_index = SMI330_SCAN_ACCEL_##_axis,			\
	.scan_type = {							\
		.sign = 's',						\
		.realbits = 16,						\
		.storagebits = 16,					\
		.endianness = IIO_LE,					\
	},								\
	.event_spec = smi330_accel_events,				\
	.num_event_specs = ARRAY_SIZE(smi330_accel_events),		\
}

#define SMI330_GYRO_CHANNEL(_axis) {					\
	.type = IIO_ANGL_VEL,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type =					\
		BIT(IIO_CHAN_INFO_ENABLE) |				\
		BIT(IIO_CHAN_INFO_SAMP_FREQ) |				\
		BIT(IIO_CHAN_INFO_SCALE) |				\
		BIT(IIO_CHAN_INFO_OVERSAMPLING_RATIO) |			\
		BIT(IIO_CHAN_INFO_LOW_PASS_FILTER_3DB_FREQUENCY),	\
	.info_mask_shared_by_type_available =				\
		BIT(IIO_CHAN_INFO_ENABLE) |				\
		BIT(IIO_CHAN_INFO_SCALE) |				\
		BIT(IIO_CHAN_INFO_OVERSAMPLING_RATIO) |			\
		BIT(IIO_CHAN_INFO_LOW_PASS_FILTER_3DB_FREQUENCY),	\
	.info_mask_shared_by_dir_available =				\
		BIT(IIO_CHAN_INFO_SAMP_FREQ),				\
	.scan_index = SMI330_SCAN_GYRO_##_axis,				\
	.scan_type = {							\
		.sign = 's',						\
		.realbits = 16,						\
		.storagebits = 16,					\
		.endianness = IIO_LE,					\
	},								\
}

#define SMI330_TEMP_CHANNEL(_index) {			\
	.type = IIO_TEMP,				\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |	\
		BIT(IIO_CHAN_INFO_OFFSET) |		\
		BIT(IIO_CHAN_INFO_SCALE),		\
	.scan_index = _index,				\
	.scan_type = {					\
		.sign = 's',				\
		.realbits = 16,				\
		.storagebits = 16,			\
		.endianness = IIO_LE,			\
	},						\
}

// clang-format on

enum smi330_accel_range {
	SMI330_ACCEL_RANGE_2G = 0x00,
	SMI330_ACCEL_RANGE_4G = 0x01,
	SMI330_ACCEL_RANGE_8G = 0x02,
	SMI330_ACCEL_RANGE_16G = 0x03
};

enum smi330_gyro_range {
	SMI330_GYRO_RANGE_125 = 0x00,
	SMI330_GYRO_RANGE_250 = 0x01,
	SMI330_GYRO_RANGE_500 = 0x02,
	SMI330_GYRO_RANGE_1000 = 0x03,
	SMI330_GYRO_RANGE_2000 = 0x04
};

enum smi330_odr {
	SMI330_ODR_0_78125_HZ = 0x01,
	SMI330_ODR_1_5625_HZ = 0x02,
	SMI330_ODR_3_125_HZ = 0x03,
	SMI330_ODR_6_25_HZ = 0x04,
	SMI330_ODR_12_5_HZ = 0x05,
	SMI330_ODR_25_HZ = 0x06,
	SMI330_ODR_50_HZ = 0x07,
	SMI330_ODR_100_HZ = 0x08,
	SMI330_ODR_200_HZ = 0x09,
	SMI330_ODR_400_HZ = 0x0A,
	SMI330_ODR_800_HZ = 0x0B,
	SMI330_ODR_1600_HZ = 0x0C,
	SMI330_ODR_3200_HZ = 0x0D,
	SMI330_ODR_6400_HZ = 0x0E
};

enum smi330_avg_num {
	SMI330_AVG_NUM_1 = 0x00,
	SMI330_AVG_NUM_2 = 0x01,
	SMI330_AVG_NUM_4 = 0x02,
	SMI330_AVG_NUM_8 = 0x03,
	SMI330_AVG_NUM_16 = 0x04,
	SMI330_AVG_NUM_32 = 0x05,
	SMI330_AVG_NUM_64 = 0x06
};

enum smi330_mode {
	SMI330_MODE_SUSPEND = 0x00,
	SMI330_MODE_GYRO_DRIVE = 0x01,
	SMI330_MODE_LOW_POWER = 0x03,
	SMI330_MODE_NORMAL = 0x04,
	SMI330_MODE_HIGH_PERF = 0x07
};

enum smi330_bw {
	SMI330_BW_2 = 0x00, /* ODR/2 */
	SMI330_BW_4 = 0x01 /* ODR/4 */
};

enum smi330_auto_op_adv_feat {
	A_NO_MOTION = 0x01,
	B_ANY_MOTION = 0x02,
	H_TILT_DETECTION = 0x08
};

enum smi330_auto_op_use {
	SMI330_AUTO_OP_USER_A,
	SMI330_AUTO_OP_USER_B,
	SMI330_AUTO_OP_USER_H,
	SMI330_AUTO_OP_ALT_A,
	SMI330_AUTO_OP_ALT_B,
	SMI330_AUTO_OP_ALT_H,
};

enum smi330_operation_mode {
	SMI330_IDLE,
	SMI330_DATA_READY,
	SMI330_FIFO,
};

enum smi330_auto_op_setup {
	SMI330_AUTO_OP_RESET,
	SMI330_AUTO_OP_SET,
};

enum smi330_auto_op_mode {
	SMI330_AUTO_OP_EN_ACC,
	SMI330_AUTO_OP_EN_GYR,
	SMI330_AUTO_OP_EN_ALL,
	SMI330_AUTO_OP_DISABLE,
};

enum smi330_auto_op_config {
	SMI330_AUTO_OP_CONFIG_USER,
	SMI330_AUTO_OP_CONFIG_ALT,
};

enum smi330_sensor {
	SMI330_ACCEL,
	SMI330_GYRO,
	SMI330_ALT_ACCEL,
	SMI330_ALT_GYRO,
};

enum smi330_sensor_conf_select {
	SMI330_ODR,
	SMI330_RANGE,
	SMI330_BW,
	SMI330_AVG_NUM,
	SMI330_MODE,
};

/* Returned when a self-test or self-calibration ran and did not pass */
#define SMI330_DIAG_FAILED 1

enum smi330_diagnostic {
	SMI330_TEST_ACCEL,
	SMI330_TEST_GYRO,
	SMI330_CAL_GYRO,
	SMI330_DIAGNOSTIC_COUNT,
};

enum smi330_int_out {
	SMI330_INT_DISABLED,
	SMI330_INT_1,
	SMI330_INT_2,
	SMI330_INT_I3C_IBI,
};

struct smi330_attributes {
	int *reg_vals;
	int *vals;
	int len;
	int type;
	int mask;
};

struct smi330_cfg {
	enum smi330_operation_mode op_mode;
	enum smi330_int_out data_irq;
	enum smi330_int_out feat_irq;
};

struct smi330_savestate {
	enum smi330_mode acc_pwr;
	enum smi330_mode gyr_pwr;
	enum smi330_odr acc_odr;
	enum smi330_odr gyr_odr;
};

struct smi330_sc_st_savestate {
	int acc_cfg;
	int alt_acc_cfg;
	int alt_gyr_cfg;
};

/*
 * Registers restored after a power loss, in this order: FIFO, interrupt
 * setup and gyroscope self-calibration results first (the FIFO must be
 * enabled before the sensors, TCD 7.8.2), then the sensor configurations,
 * then the feature engine registers and finally the alternate
 * configuration switch and the feature enables, which need a running
 * accelerometer (TCD 7.9.1).
 */
static const int smi330_reg_savestate[] = {
	SMI330_FIFO_WATERMARK_REG, SMI330_FIFO_CONF_REG,
	SMI330_IO_INT_CTRL_REG,	   SMI330_INT_CONF_REG,
	SMI330_INT_MAP1_REG,	   SMI330_INT_MAP2_REG,
	SMI330_GYR_DP_OFF_X_REG,   SMI330_GYR_DP_DGAIN_X_REG,
	SMI330_GYR_DP_OFF_Y_REG,   SMI330_GYR_DP_DGAIN_Y_REG,
	SMI330_GYR_DP_OFF_Z_REG,   SMI330_GYR_DP_DGAIN_Z_REG,
};

/* Sensor configurations, also restored after suspend-to-idle */
static const int smi330_cfg_savestate[] = {
	SMI330_ALT_ACCEL_CFG_REG,
	SMI330_ALT_GYRO_CFG_REG,
	SMI330_ACCEL_CFG_REG,
	SMI330_GYRO_CFG_REG,
};

static const int smi330_feat_savestate[] = {
	SMI330_ALT_CONF_REG,
	SMI330_FEATURE_IO0_REG,
};

static const u8 smi330_ext_reg_savestate[] = {
	SMI330_ANYMO_1_EX_REG,	    SMI330_ANYMO_2_EX_REG,
	SMI330_ANYMO_3_EX_REG,	    SMI330_NOMO_1_EX_REG,
	SMI330_NOMO_2_EX_REG,	    SMI330_NOMO_3_EX_REG,
	SMI330_TILT_1_EX_REG,	    SMI330_TILT_2_EX_REG,
	SMI330_ALT_CONF_CHG_EX_REG,
};

/* Reset values of smi330_ext_reg_savestate (TCD 7.18.1) */
static const int smi330_ext_reg_default[] = {
	0x100A, 0x0002, 0x600A, 0x100A, 0x0002, 0x600A, 0xD264, 0xF069, 0x0000,
};

struct smi330_regs_pm {
	int reg_settings[ARRAY_SIZE(smi330_reg_savestate)];
	int cfg_settings[ARRAY_SIZE(smi330_cfg_savestate)];
	int feat_settings[ARRAY_SIZE(smi330_feat_savestate)];
};

struct smi330_data {
	struct iio_dev *indio_dev;
	struct regmap *regmap;
	struct smi330_cfg cfg;
	struct smi330_savestate savestate;
	struct smi330_regs_pm pm_state;
	/*
	 * Copy of the feature engine registers in smi330_ext_reg_savestate.
	 * Only the host writes them, so the copy follows every write. The
	 * registers cannot be read while the sensors are idle, so the copy is
	 * what is saved across suspend.
	 */
	int ext_cache[ARRAY_SIZE(smi330_ext_reg_savestate)];
	/* The device may not hold ext_cache after a failed restore */
	bool ext_restore_pending;
	/* The feature interrupt is armed as a wake source while suspended */
	bool irq_wake_enabled;
	/*
	 * A self-calibration did not stop when it was aborted, or the
	 * configuration from before it is not restored yet: the configuration
	 * must not change until it has stopped (TCD 7.10) and is restored.
	 */
	bool sc_abort_pending;
	struct smi330_sc_st_savestate sc_st_savestate;
	/* Result of the last completed run; reads never start a run */
	bool diagnostic_done[SMI330_DIAGNOSTIC_COUNT];
	bool diagnostic_failed[SMI330_DIAGNOSTIC_COUNT];
	int data_irq_num;
	int feat_irq_num;
	/* INT_CONF latch mode shared by both pins, -1 until a pin is set up */
	int int_latch;
	/* FIFO watermark in words */
	int watermark;
	/* Layout used for the last successful watermark programming. */
	unsigned int watermark_frame_words;
	/* Sensors stored in the FIFO (FIFO_CONF source bits) */
	int fifo_srcs;
	s64 current_timestamp;
	s64 last_timestamp;
	/*
	 * The frames of the last FIFO read, kept in fifo: frame i was taken at
	 * fifo_first + i * fifo_step. Those from fifo_pos on are held, as the
	 * IIO buffer has not taken them yet. The FIFO is read only when no
	 * frame is held, so a frame is given up only once the IIO buffer has
	 * it, whatever its length and fill level are.
	 */
	int fifo_pos;
	int fifo_count;
	s64 fifo_first;
	s64 fifo_step;
	/* Offers held frames to the IIO buffer again */
	struct delayed_work fifo_work;
	/* The FIFO interrupts are unmapped because frames were held */
	bool fifo_irq_off;
	size_t ts_offset;
	/* Hard IRQ timestamp per interrupt pin (INT1, INT2) */
	atomic64_t irq_timestamp[2];
	/*
	 * Serializes all register accesses and the driver state. An extended
	 * register transaction (FEATURE_DATA_ADDR, then FEATURE_DATA_TX) must
	 * not be interleaved with any other register access (TCD 7.18).
	 * Lock order: IIO mlock (iio_device_claim_direct()) before lock.
	 */
	struct mutex lock;
	struct iio_trigger *trig;
	__le16 fifo[SMI330_FIFO_MAX_LENGTH] __aligned(IIO_DMA_MINALIGN);
	IIO_DECLARE_BUFFER_WITH_TS(__le16, buf, SMI330_SCAN_LEN);
};

const struct regmap_config smi330_regmap_config = {
	.reg_bits = 8,
	.val_bits = 16,
	.val_format_endian = REGMAP_ENDIAN_LITTLE,
};
EXPORT_SYMBOL_NS_GPL(smi330_regmap_config, SMI330_NS);

static bool smi330_mode_fast(u16 cfg)
{
	switch (FIELD_GET(SMI330_CFG_MODE_MASK, cfg)) {
	case SMI330_MODE_NORMAL:
	case SMI330_MODE_HIGH_PERF:
		return true;
	default:
		return false;
	}
}

/*
 * True if a sensor runs in normal or high performance mode in each
 * configuration that auto-operation may switch to (TCD 7.13).
 */
static bool smi330_timing_fast(const struct smi330_write_timing *timing)
{
	bool acc, gyr;

	acc = smi330_mode_fast(timing->acc_cfg) &&
	      (!(timing->alt_conf & SMI330_ALT_CONF_ACC_EN_MASK) ||
	       smi330_mode_fast(timing->alt_acc_cfg));
	gyr = smi330_mode_fast(timing->gyr_cfg) &&
	      (!(timing->alt_conf & SMI330_ALT_CONF_GYR_EN_MASK) ||
	       smi330_mode_fast(timing->alt_gyr_cfg));

	return acc || gyr;
}

/**
 * smi330_post_write_delay_us() - interface idle time after a write
 * @timing: sensor configurations written so far
 * @data: register address, then little endian 16-bit values of consecutive
 *	  registers, as passed to the write of a regmap bus
 * @count: size of @data in bytes
 *
 * Tracks the power mode from the written sensor configurations. A write
 * that changes the power mode needs the idle time of the slower mode.
 *
 * Return: idle time in microseconds
 */
unsigned int smi330_post_write_delay_us(struct smi330_write_timing *timing,
					const void *data, size_t count)
{
	const u8 *buf = data;
	bool fast = smi330_timing_fast(timing);
	size_t i;
	u8 reg;
	u16 val;

	if (count < 1)
		return SMI330_IDLE_TIME_SUSPEND_US;

	reg = buf[0];
	for (i = 1; i + 1 < count; i += 2, reg++) {
		val = buf[i] | buf[i + 1] << 8;
		switch (reg) {
		case SMI330_ACCEL_CFG_REG:
			timing->acc_cfg = val;
			break;
		case SMI330_GYRO_CFG_REG:
			timing->gyr_cfg = val;
			break;
		case SMI330_ALT_ACCEL_CFG_REG:
			timing->alt_acc_cfg = val;
			break;
		case SMI330_ALT_GYRO_CFG_REG:
			timing->alt_gyr_cfg = val;
			break;
		case SMI330_ALT_CONF_REG:
			timing->alt_conf = val;
			break;
		case SMI330_CMD_REG:
			if (val == SMI330_CMD_SOFT_RESET)
				memset(timing, 0, sizeof(*timing));
			break;
		}
	}

	if (fast && smi330_timing_fast(timing))
		return SMI330_IDLE_TIME_US;

	return SMI330_IDLE_TIME_SUSPEND_US;
}
EXPORT_SYMBOL_NS_GPL(smi330_post_write_delay_us, SMI330_NS);

static struct iio_event_spec smi330_accel_events[] = {
	/* Any-Motion */
	{
		.type = IIO_EV_TYPE_ROC,
		.dir = IIO_EV_DIR_RISING,
		.mask_shared_by_all =
			BIT(IIO_EV_INFO_VALUE) | BIT(IIO_EV_INFO_PERIOD) |
			BIT(IIO_EV_INFO_HYSTERESIS) | BIT(IIO_EV_INFO_TIMEOUT),
		.mask_separate = BIT(IIO_EV_INFO_ENABLE),
	},
	/* No-Motion */
	{
		.type = IIO_EV_TYPE_ROC,
		.dir = IIO_EV_DIR_FALLING,
		.mask_shared_by_all =
			BIT(IIO_EV_INFO_VALUE) | BIT(IIO_EV_INFO_PERIOD) |
			BIT(IIO_EV_INFO_HYSTERESIS) | BIT(IIO_EV_INFO_TIMEOUT),
		.mask_separate = BIT(IIO_EV_INFO_ENABLE),
	},
	/* Tilt-Detection */
	{
		.type = IIO_EV_TYPE_CHANGE,
		.dir = IIO_EV_DIR_EITHER,
		.mask_shared_by_all = BIT(IIO_EV_INFO_VALUE) |
				      BIT(IIO_EV_INFO_PERIOD) |
				      BIT(IIO_EV_INFO_LOW_PASS_FILTER_3DB),
		.mask_shared_by_type = BIT(IIO_EV_INFO_ENABLE),
	},
};

static const struct iio_chan_spec smi330_channels[] = {
	SMI330_ACCEL_CHANNEL(X),
	SMI330_ACCEL_CHANNEL(Y),
	SMI330_ACCEL_CHANNEL(Z),
	SMI330_GYRO_CHANNEL(X),
	SMI330_GYRO_CHANNEL(Y),
	SMI330_GYRO_CHANNEL(Z),
	SMI330_TEMP_CHANNEL(-1), /* No buffer support */
	IIO_CHAN_SOFT_TIMESTAMP(SMI330_SCAN_TIMESTAMP),
};

#define SMI330_SCAN_MASK_ACCEL                                 \
	(BIT(SMI330_SCAN_ACCEL_X) | BIT(SMI330_SCAN_ACCEL_Y) | \
	 BIT(SMI330_SCAN_ACCEL_Z))
#define SMI330_SCAN_MASK_GYRO                                \
	(BIT(SMI330_SCAN_GYRO_X) | BIT(SMI330_SCAN_GYRO_Y) | \
	 BIT(SMI330_SCAN_GYRO_Z))

static const unsigned long smi330_avail_scan_masks[] = {
	SMI330_SCAN_MASK_ACCEL, SMI330_SCAN_MASK_GYRO,
	SMI330_SCAN_MASK_ACCEL | SMI330_SCAN_MASK_GYRO, 0
};

static const struct smi330_attributes smi330_mode_attr = {
	.reg_vals = (int[]){ SMI330_MODE_SUSPEND, SMI330_MODE_LOW_POWER,
			     SMI330_MODE_NORMAL, SMI330_MODE_HIGH_PERF },
	.vals = (int[]){ 0, 3, 4, 7 },
	.len = 4,
	.type = IIO_VAL_INT,
	.mask = SMI330_CFG_MODE_MASK
};

static const struct smi330_attributes smi330_mode_alt_gyro_attr = {
	.reg_vals = (int[]){ SMI330_MODE_SUSPEND, SMI330_MODE_GYRO_DRIVE,
			     SMI330_MODE_LOW_POWER, SMI330_MODE_NORMAL,
			     SMI330_MODE_HIGH_PERF },
	.vals = (int[]){ 0, 1, 3, 4, 7 },
	.len = 5,
	.type = IIO_VAL_INT,
	.mask = SMI330_CFG_MODE_MASK
};

static const struct smi330_attributes smi330_accel_scale_attr = {
	.reg_vals = (int[]){ SMI330_ACCEL_RANGE_2G, SMI330_ACCEL_RANGE_4G,
			     SMI330_ACCEL_RANGE_8G, SMI330_ACCEL_RANGE_16G },
	/* IIO accel scale is in m/s^2 per LSB */
	.vals = (int[]){ 0, 598550, 0, 1197101, 0, 2394202, 0, 4788403 },
	.len = 8,
	.type = IIO_VAL_INT_PLUS_NANO,
	.mask = SMI330_CFG_RANGE_MASK
};

static const struct smi330_attributes smi330_gyro_scale_attr = {
	.reg_vals = (int[]){ SMI330_GYRO_RANGE_125, SMI330_GYRO_RANGE_250,
			     SMI330_GYRO_RANGE_500, SMI330_GYRO_RANGE_1000,
			     SMI330_GYRO_RANGE_2000 },
	/* IIO angular velocity scale is in rad/s per LSB */
	.vals = (int[]){ 0, 66579, 0, 133158, 0, 266316, 0, 532632, 0,
			 1065264 },
	.len = 10,
	.type = IIO_VAL_INT_PLUS_NANO,
	.mask = SMI330_CFG_RANGE_MASK
};

static const struct smi330_attributes smi330_average_attr = {
	.reg_vals = (int[]){ SMI330_AVG_NUM_1, SMI330_AVG_NUM_2,
			     SMI330_AVG_NUM_4, SMI330_AVG_NUM_8,
			     SMI330_AVG_NUM_16, SMI330_AVG_NUM_32,
			     SMI330_AVG_NUM_64 },
	.vals = (int[]){ 1, 2, 4, 8, 16, 32, 64 },
	.len = 7,
	.type = IIO_VAL_INT,
	.mask = SMI330_CFG_AVG_NUM_MASK
};

static const struct smi330_attributes smi330_bandwidth_attr = {
	.reg_vals = (int[]){ SMI330_BW_2, SMI330_BW_4 },
	.vals = (int[]){ 2, 4 },
	.len = 2,
	.type = IIO_VAL_INT,
	.mask = SMI330_CFG_BW_MASK
};

static const struct smi330_attributes smi330_odr_attr = {
	.reg_vals = (int[]){ SMI330_ODR_0_78125_HZ, SMI330_ODR_1_5625_HZ,
			     SMI330_ODR_3_125_HZ, SMI330_ODR_6_25_HZ,
			     SMI330_ODR_12_5_HZ, SMI330_ODR_25_HZ,
			     SMI330_ODR_50_HZ, SMI330_ODR_100_HZ,
			     SMI330_ODR_200_HZ, SMI330_ODR_400_HZ,
			     SMI330_ODR_800_HZ, SMI330_ODR_1600_HZ,
			     SMI330_ODR_3200_HZ, SMI330_ODR_6400_HZ },
	.vals = (int[]){ 0,	 781250, 1,	 562500, 3,   125000, 6,
			 250000, 12,	 500000, 25,	 0,   50,     0,
			 100,	 0,	 200,	 0,	 400, 0,      800,
			 0,	 1600,	 0,	 3200,	 0,   6400,   0 },
	.len = 28,
	.type = IIO_VAL_INT_PLUS_MICRO,
	.mask = SMI330_CFG_ODR_MASK
};

static int smi330_dev_init(struct smi330_data *data);

/* 
 * Fix for bug in IIO core function iio_push_to_buffers_with_timestamp
 * which does not align the timestamp correctly in the buffer.
 * Ref. https://patchwork.kernel.org/project/linux-iio/patch/20250802171539.518747-1-jic23@kernel.org/
 *
 * Remove when fixed in the IIO core.
 */
static int smi330_iio_push_to_buffers_with_timestamp(struct iio_dev *indio_dev,
						     __le16 *buf, int64_t ts)
{
	struct smi330_data *data = iio_priv(indio_dev);
	memcpy(&buf[data->ts_offset], &ts, sizeof(ts));

	return iio_push_to_buffers_with_timestamp(indio_dev, buf, ts);
}

/*
 * Copy the active channels of a full accel+gyro sample (6 words in scan
 * index order) to the front of dst. dst may equal src: a channel is never
 * moved to a higher index.
 */
static void smi330_pack_scan(struct iio_dev *indio_dev, __le16 *dst,
			     const __le16 *src)
{
	int bit, index = 0;

	for_each_set_bit(bit, indio_dev->active_scan_mask, SMI330_SCAN_LEN)
		dst[index++] = src[bit];
}

/* True if the active scan mask contains channels of the given sensor mask */
static bool smi330_scan_has(struct iio_dev *indio_dev, unsigned long mask)
{
	return indio_dev->active_scan_mask &&
	       (*indio_dev->active_scan_mask & mask);
}

static int smi330_get_regs_dma(u8 reg_addr, int *reg_data,
			       struct smi330_data *data)
{
	int ret, status;

	lockdep_assert_held(&data->lock);

	/*
	 * Wait for the feature-engine handshake to become ready instead of
	 * failing on the first not-ready read. A one-shot check can return
	 * -EBUSY for a transient not-ready state and, when called from the
	 * suspend path, abort the whole system suspend.
	 */
	ret = regmap_read_poll_timeout(
		data->regmap, SMI330_FEATURE_DATA_STATUS_REG, status,
		FIELD_GET(SMI330_FEATURE_DATA_STATUS_TX_READY_MASK, status),
		SMI330_FEAT_ENG_POLL, SMI330_FEAT_ENG_TIMEOUT);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, SMI330_FEATURE_DATA_ADDR_REG,
			   reg_addr);
	if (ret)
		return ret;

	return regmap_read(data->regmap, SMI330_FEATURE_DATA_TX_REG, reg_data);
}

static int smi330_set_regs_dma(u8 reg_addr, int reg_data,
			       struct smi330_data *data)
{
	int i, ret, status;

	lockdep_assert_held(&data->lock);

	/*
	 * Wait for the feature-engine handshake to become ready instead of
	 * failing on the first not-ready read. A one-shot check can return
	 * -EBUSY for a transient not-ready state and, when called from the
	 * suspend path, abort the whole system suspend.
	 */
	ret = regmap_read_poll_timeout(
		data->regmap, SMI330_FEATURE_DATA_STATUS_REG, status,
		FIELD_GET(SMI330_FEATURE_DATA_STATUS_TX_READY_MASK, status),
		SMI330_FEAT_ENG_POLL, SMI330_FEAT_ENG_TIMEOUT);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, SMI330_FEATURE_DATA_ADDR_REG,
			   reg_addr);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, SMI330_FEATURE_DATA_TX_REG, reg_data);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(smi330_ext_reg_savestate); i++)
		if (smi330_ext_reg_savestate[i] == reg_addr)
			data->ext_cache[i] = reg_data;

	return 0;
}

/*
 * Write the feature engine settings to a device whose feature engine
 * registers hold their reset values or values written from ext_cache.
 * Only values that differ from the reset value are written, so nothing is
 * transferred when the defaults are in use. A write needs a running
 * sensor. ext_cache keeps the user's settings in any case.
 */
static int smi330_restore_ext_regs(struct smi330_data *data)
{
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(smi330_ext_reg_savestate); i++) {
		if (data->ext_cache[i] == smi330_ext_reg_default[i])
			continue;

		ret = smi330_set_regs_dma(smi330_ext_reg_savestate[i],
					  data->ext_cache[i], data);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * Complete a restore of the feature engine settings that failed on
 * resume, before the settings are used again.
 */
static int smi330_self_cal_recover(struct smi330_data *data);

/*
 * Called before every access to the extended registers. Such an access
 * writes FEATURE_DATA_ADDR, so it must also wait for a self-calibration
 * that did not stop (TCD 7.10).
 */
static int smi330_sync_ext_regs(struct smi330_data *data)
{
	int ret;

	ret = smi330_self_cal_recover(data);
	if (ret)
		return ret;

	if (!data->ext_restore_pending)
		return 0;

	ret = smi330_restore_ext_regs(data);
	if (!ret)
		data->ext_restore_pending = false;

	return ret;
}

static int smi330_get_attributes(enum smi330_sensor_conf_select config,
				 enum smi330_sensor sensor,
				 const struct smi330_attributes **attr)
{
	switch (config) {
	case SMI330_ODR:
		*attr = &smi330_odr_attr;
		return 0;
	case SMI330_RANGE:
		if (sensor == SMI330_ACCEL)
			*attr = &smi330_accel_scale_attr;
		else
			*attr = &smi330_gyro_scale_attr;
		return 0;
	case SMI330_BW:
		*attr = &smi330_bandwidth_attr;
		return 0;
	case SMI330_AVG_NUM:
		*attr = &smi330_average_attr;
		return 0;
	case SMI330_MODE:
		if (sensor == SMI330_ALT_GYRO)
			*attr = &smi330_mode_alt_gyro_attr;
		else
			*attr = &smi330_mode_attr;
		return 0;
	default:
		return -EINVAL;
	}
}

static int smi330_get_odr_ns(enum smi330_odr odr, s64 *odr_ns)
{
	switch (odr) {
	case SMI330_ODR_0_78125_HZ:
		*odr_ns = 1280000000;
		break;
	case SMI330_ODR_1_5625_HZ:
		*odr_ns = 640000000;
		break;
	case SMI330_ODR_3_125_HZ:
		*odr_ns = 320000000;
		break;
	case SMI330_ODR_6_25_HZ:
		*odr_ns = 160000000;
		break;
	case SMI330_ODR_12_5_HZ:
		*odr_ns = 80000000;
		break;
	case SMI330_ODR_25_HZ:
		*odr_ns = 40000000;
		break;
	case SMI330_ODR_50_HZ:
		*odr_ns = 20000000;
		break;
	case SMI330_ODR_100_HZ:
		*odr_ns = 10000000;
		break;
	case SMI330_ODR_200_HZ:
		*odr_ns = 5000000;
		break;
	case SMI330_ODR_400_HZ:
		*odr_ns = 2500000;
		break;
	case SMI330_ODR_800_HZ:
		*odr_ns = 1250000;
		break;
	case SMI330_ODR_1600_HZ:
		*odr_ns = 625000;
		break;
	case SMI330_ODR_3200_HZ:
		*odr_ns = 312500;
		break;
	case SMI330_ODR_6400_HZ:
		*odr_ns = 156250;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int smi330_get_avg_num(enum smi330_avg_num avg, int *avg_num)
{
	int i;

	for (i = 0; i < smi330_average_attr.len; i++) {
		if (smi330_average_attr.reg_vals[i] == avg) {
			*avg_num = smi330_average_attr.vals[i];
			return 0;
		}
	}

	return -EINVAL;
}

static int smi330_get_config_reg(enum smi330_sensor sensor, int *reg)
{
	switch (sensor) {
	case SMI330_ACCEL:
		*reg = SMI330_ACCEL_CFG_REG;
		return 0;
	case SMI330_GYRO:
		*reg = SMI330_GYRO_CFG_REG;
		return 0;
	case SMI330_ALT_ACCEL:
		*reg = SMI330_ALT_ACCEL_CFG_REG;
		return 0;
	case SMI330_ALT_GYRO:
		*reg = SMI330_ALT_GYRO_CFG_REG;
		return 0;
	default:
		return -EINVAL;
	}
}

static int smi330_validate_sensor_config(enum smi330_mode mode,
					 enum smi330_odr odr,
					 enum smi330_avg_num avg)
{
	int ret, avg_num;
	s64 odr_ns, min_odr_ns, skipped_samples;

	switch (mode) {
	case SMI330_MODE_LOW_POWER:
		if (odr > SMI330_ODR_400_HZ)
			return -EINVAL;

		ret = smi330_get_odr_ns(SMI330_ODR_6400_HZ, &min_odr_ns);
		if (ret)
			return ret;

		ret = smi330_get_odr_ns(odr, &odr_ns);
		if (ret)
			return ret;

		ret = smi330_get_avg_num(avg, &avg_num);
		if (ret)
			return ret;

		skipped_samples = div_s64(odr_ns, min_odr_ns) - avg_num;

		if (skipped_samples <= 0)
			return -EINVAL;
		return 0;

	case SMI330_MODE_NORMAL:
	case SMI330_MODE_HIGH_PERF:
		if (odr <= SMI330_ODR_6_25_HZ)
			return -EINVAL;
		return 0;

	default:
		return 0;
	}
}

static int smi330_get_sensor_config_reg(struct smi330_data *data,
					enum smi330_sensor sensor, int *cfg)
{
	int ret, reg;

	ret = smi330_get_config_reg(sensor, &reg);
	if (ret)
		return ret;

	return regmap_read(data->regmap, reg, cfg);
}

static int smi330_get_sensor_config(struct smi330_data *data,
				    enum smi330_sensor sensor,
				    enum smi330_sensor_conf_select config,
				    int *value)

{
	int ret, reg_val, i;
	const struct smi330_attributes *attr;

	ret = smi330_get_sensor_config_reg(data, sensor, &reg_val);
	if (ret)
		return ret;

	ret = smi330_get_attributes(config, sensor, &attr);
	if (ret)
		return ret;

	reg_val = field_get(attr->mask, reg_val);

	if (attr->type == IIO_VAL_INT) {
		for (i = 0; i < attr->len; i++) {
			if (attr->reg_vals[i] == reg_val) {
				*value = attr->vals[i];
				return 0;
			}
		}
	} else {
		for (i = 0; i < attr->len / 2; i++) {
			if (attr->reg_vals[i] == reg_val) {
				*value = attr->vals[2 * i + 1];
				return 0;
			}
		}
	}

	return -EINVAL;
}

static int smi330_get_frequency(struct smi330_data *data,
				enum smi330_sensor sensor, int *val, int *val2)
{
	int ret, cfg, i;

	ret = smi330_get_sensor_config_reg(data, sensor, &cfg);
	if (ret)
		return ret;

	for (i = 0; i < smi330_odr_attr.len / 2; i++) {
		if (smi330_odr_attr.reg_vals[i] ==
		    FIELD_GET(SMI330_CFG_ODR_MASK, cfg)) {
			*val = smi330_odr_attr.vals[2 * i];
			*val2 = smi330_odr_attr.vals[2 * i + 1];
			return IIO_VAL_INT_PLUS_MICRO;
		}
	}

	return -EINVAL;
}

static int smi330_set_sensor_config_reg(struct smi330_data *data,
					enum smi330_sensor sensor, int mask,
					int val)
{
	int ret, reg, cfg, old_cfg, error;
	enum smi330_mode mode;
	enum smi330_odr odr;
	enum smi330_avg_num avg;
	struct device *dev = regmap_get_device(data->regmap);

	ret = smi330_self_cal_recover(data);
	if (ret)
		return ret;

	ret = smi330_get_config_reg(sensor, &reg);
	if (ret)
		return ret;

	ret = regmap_read(data->regmap, reg, &old_cfg);
	if (ret)
		return ret;

	cfg = (val & mask) | (old_cfg & ~mask);

	mode = FIELD_GET(SMI330_CFG_MODE_MASK, cfg);
	odr = FIELD_GET(SMI330_CFG_ODR_MASK, cfg);
	avg = FIELD_GET(SMI330_CFG_AVG_NUM_MASK, cfg);

	ret = smi330_validate_sensor_config(mode, odr, avg);
	if (ret) {
		dev_err(dev, "Invalid sensor configuration\n");
		return ret;
	}

	ret = regmap_write(data->regmap, reg, cfg);
	if (ret)
		return ret;

	ret = regmap_read(data->regmap, SMI330_ERR_REG, &error);
	if (ret)
		return ret;

	if (FIELD_GET(SMI330_ERR_ACC_CONF_MASK, error) ||
	    FIELD_GET(SMI330_ERR_GYR_CONF_MASK, error)) {
		/*
		 * The sensor rejected the configuration and its data is
		 * undefined (TCD 7.15): go back to the previous one.
		 */
		dev_err(dev, "Sensor configuration 0x%04x rejected\n", cfg);
		regmap_write(data->regmap, reg, old_cfg);
		return -EIO;
	}

	return 0;
}

static int smi330_get_reg_value(const struct smi330_attributes *attr, int val,
				int val2, int *reg_val)
{
	int i;

	if (attr->type == IIO_VAL_INT) {
		for (i = 0; i < attr->len; i++) {
			if (attr->vals[i] == val) {
				*reg_val = attr->reg_vals[i];
				return 0;
			}
		}
		return -EINVAL;
	}

	/* vals holds (integer, fractional) pairs: match both parts */
	for (i = 0; i + 1 < attr->len; i += 2) {
		if (attr->vals[i] == val && attr->vals[i + 1] == val2) {
			*reg_val = attr->reg_vals[i / 2];
			return 0;
		}
	}

	return -EINVAL;
}

static int smi330_set_sensor_config(struct smi330_data *data,
				    enum smi330_sensor sensor,
				    enum smi330_sensor_conf_select config,
				    int value, bool using_reg_value)
{
	int ret, reg_val;
	const struct smi330_attributes *attr;

	ret = smi330_get_attributes(config, sensor, &attr);
	if (ret)
		return ret;

	if (using_reg_value) {
		reg_val = value;
	} else {
		ret = smi330_get_reg_value(attr, value, 0, &reg_val);
		if (ret)
			return ret;
	}

	reg_val = field_prep(attr->mask, reg_val);

	return smi330_set_sensor_config_reg(data, sensor, attr->mask, reg_val);
}

static int smi330_get_data(struct smi330_data *data, int chan_type, int axis,
			   int *val)
{
	u8 reg;
	int ret, sample;

	switch (chan_type) {
	case IIO_ACCEL:
		reg = SMI330_ACCEL_X_REG + (axis - IIO_MOD_X);
		break;
	case IIO_ANGL_VEL:
		reg = SMI330_GYRO_X_REG + (axis - IIO_MOD_X);
		break;
	case IIO_TEMP:
		reg = SMI330_TEMP_REG;
		break;
	default:
		return -EINVAL;
	}

	ret = regmap_read(data->regmap, reg, &sample);
	if (ret)
		return ret;

	if (chan_type == IIO_TEMP && sample == SMI330_TEMP_INVALID)
		return -ENODATA;

	*val = sign_extend32(sample, 15);

	return 0;
}

static int smi330_read_avail(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan, const int **vals,
			     int *type, int *length, long mask)
{
	switch (mask) {
	case IIO_CHAN_INFO_ENABLE:
		*vals = smi330_mode_attr.vals;
		*length = smi330_mode_attr.len;
		*type = smi330_mode_attr.type;
		return IIO_AVAIL_LIST;
	case IIO_CHAN_INFO_SCALE:
		if (chan->type == IIO_ACCEL) {
			*vals = smi330_accel_scale_attr.vals;
			*length = smi330_accel_scale_attr.len;
			*type = smi330_accel_scale_attr.type;
		} else {
			*vals = smi330_gyro_scale_attr.vals;
			*length = smi330_gyro_scale_attr.len;
			*type = smi330_gyro_scale_attr.type;
		}
		return IIO_AVAIL_LIST;
	case IIO_CHAN_INFO_OVERSAMPLING_RATIO:
		*vals = smi330_average_attr.vals;
		*length = smi330_average_attr.len;
		*type = smi330_average_attr.type;
		return IIO_AVAIL_LIST;
	case IIO_CHAN_INFO_LOW_PASS_FILTER_3DB_FREQUENCY:
		*vals = smi330_bandwidth_attr.vals;
		*length = smi330_bandwidth_attr.len;
		*type = smi330_bandwidth_attr.type;
		return IIO_AVAIL_LIST;
	case IIO_CHAN_INFO_SAMP_FREQ:
		*vals = smi330_odr_attr.vals;
		*length = smi330_odr_attr.len;
		*type = smi330_odr_attr.type;
		return IIO_AVAIL_LIST;
	default:
		return -EINVAL;
	}
}

static int __smi330_read_raw(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan, int *val,
			     int *val2, long mask)
{
	int ret;
	struct smi330_data *data = iio_priv(indio_dev);
	enum smi330_sensor sensor;

	/* valid for all channel types */
	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = smi330_get_data(data, chan->type, chan->channel2, val);
		return ret ? ret : IIO_VAL_INT;
	default:
		break;
	}

	switch (chan->type) {
	case IIO_ACCEL:
		sensor = SMI330_ACCEL;
		break;
	case IIO_ANGL_VEL:
		sensor = SMI330_GYRO;
		break;
	case IIO_TEMP:
		switch (mask) {
		case IIO_CHAN_INFO_SCALE:
			*val = SMI330_TEMP_SCALE / MEGA;
			*val2 = SMI330_TEMP_SCALE % MEGA;
			return IIO_VAL_INT_PLUS_MICRO;
		case IIO_CHAN_INFO_OFFSET:
			*val = SMI330_TEMP_OFFSET;
			return IIO_VAL_INT;
		default:
			return -EINVAL;
		}
	default:
		return -EINVAL;
	}

	/* valid for acc and gyro channels */
	switch (mask) {
	case IIO_CHAN_INFO_ENABLE:
		ret = smi330_get_sensor_config(data, sensor, SMI330_MODE, val);
		return ret ? ret : IIO_VAL_INT;

	case IIO_CHAN_INFO_OVERSAMPLING_RATIO:
		ret = smi330_get_sensor_config(data, sensor, SMI330_AVG_NUM,
					       val);
		return ret ? ret : IIO_VAL_INT;

	case IIO_CHAN_INFO_LOW_PASS_FILTER_3DB_FREQUENCY:
		ret = smi330_get_sensor_config(data, sensor, SMI330_BW, val);
		return ret ? ret : IIO_VAL_INT;

	case IIO_CHAN_INFO_SAMP_FREQ:
		return smi330_get_frequency(data, sensor, val, val2);

	case IIO_CHAN_INFO_SCALE:
		*val = 0;
		ret = smi330_get_sensor_config(data, sensor, SMI330_RANGE,
					       val2);
		return ret ? ret : IIO_VAL_INT_PLUS_NANO;

	default:
		return -EINVAL;
	}
}

static int smi330_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan, int *val,
			   int *val2, long mask)
{
	int ret;
	struct smi330_data *data = iio_priv(indio_dev);
	bool claim = mask == IIO_CHAN_INFO_RAW &&
		     (chan->type == IIO_ACCEL || chan->type == IIO_ANGL_VEL);

	/* Raw accel/gyro reads are not possible while buffering */
	if (claim) {
		if (!iio_device_claim_direct(indio_dev))
			return -EBUSY;
	}

	mutex_lock(&data->lock);
	ret = __smi330_read_raw(indio_dev, chan, val, val2, mask);
	mutex_unlock(&data->lock);

	if (claim)
		iio_device_release_direct(indio_dev);

	return ret;
}

static int __smi330_write_raw(struct iio_dev *indio_dev,
			      struct iio_chan_spec const *chan, int val,
			      int val2, long mask)
{
	int ret, reg_val;
	struct smi330_data *data = iio_priv(indio_dev);
	const struct smi330_attributes *attr;
	enum smi330_sensor sensor;
	enum smi330_mode *pwr;
	bool was_on, is_on;

	switch (chan->type) {
	case IIO_ACCEL:
		sensor = SMI330_ACCEL;
		break;
	case IIO_ANGL_VEL:
		sensor = SMI330_GYRO;
		break;
	default:
		return -EINVAL;
	}

	switch (mask) {
	case IIO_CHAN_INFO_ENABLE:
		ret = smi330_get_reg_value(&smi330_mode_attr, val, val2,
					   &reg_val);
		if (ret)
			return ret;

		ret = smi330_set_sensor_config(data, sensor, SMI330_MODE,
					       reg_val, true);
		if (ret)
			return ret;

		if (sensor == SMI330_ACCEL)
			pwr = &data->savestate.acc_pwr;
		else
			pwr = &data->savestate.gyr_pwr;

		/*
		 * Switching a sensor on or off flushes the FIFO (TCD 7.8.4):
		 * restart the time base, like after any other lost frames.
		 */
		was_on = *pwr != SMI330_MODE_SUSPEND;
		is_on = reg_val != SMI330_MODE_SUSPEND;
		if (was_on != is_on)
			data->last_timestamp = 0;
		*pwr = reg_val;
		return 0;
	case IIO_CHAN_INFO_SCALE:
		/* Both the integer and the fractional part must match */
		ret = smi330_get_attributes(SMI330_RANGE, sensor, &attr);
		if (ret)
			return ret;

		ret = smi330_get_reg_value(attr, val, val2, &reg_val);
		if (ret)
			return ret;

		return smi330_set_sensor_config(data, sensor, SMI330_RANGE,
						reg_val, true);
	case IIO_CHAN_INFO_OVERSAMPLING_RATIO:
		return smi330_set_sensor_config(data, sensor, SMI330_AVG_NUM,
						val, false);
	case IIO_CHAN_INFO_LOW_PASS_FILTER_3DB_FREQUENCY:
		return smi330_set_sensor_config(data, sensor, SMI330_BW, val,
						false);
	case IIO_CHAN_INFO_SAMP_FREQ:
		ret = smi330_get_reg_value(&smi330_odr_attr, val, val2,
					   &reg_val);
		if (ret)
			return ret;

		ret = smi330_set_sensor_config(data, sensor, SMI330_ODR,
					       reg_val, true);
		if (ret)
			return ret;

		if (sensor == SMI330_ACCEL)
			data->savestate.acc_odr = reg_val;
		else
			data->savestate.gyr_odr = reg_val;
		return 0;
	default:
		return -EINVAL;
	}
}

static int smi330_write_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan, int val, int val2,
			    long mask)
{
	int ret;
	struct smi330_data *data = iio_priv(indio_dev);
	bool claim = mask == IIO_CHAN_INFO_SAMP_FREQ;

	/*
	 * The ODRs must not change while buffering, see
	 * smi330_buffer_preenable().
	 */
	if (claim) {
		if (!iio_device_claim_direct(indio_dev))
			return -EBUSY;
	}

	mutex_lock(&data->lock);
	ret = __smi330_write_raw(indio_dev, chan, val, val2, mask);
	mutex_unlock(&data->lock);

	if (claim)
		iio_device_release_direct(indio_dev);

	return ret;
}

static int smi330_write_raw_get_fmt(struct iio_dev *indio_dev,
				    struct iio_chan_spec const *chan, long info)
{
	switch (info) {
	case IIO_CHAN_INFO_SCALE:
		return IIO_VAL_INT_PLUS_NANO;
	default:
		return IIO_VAL_INT_PLUS_MICRO;
	}
}

static u16 smi330_get_fifo_length(struct smi330_data *data)
{
	int ret, fill_level;

	ret = regmap_read(data->regmap, SMI330_FIFO_FILL_LEVEL_REG,
			  &fill_level);
	if (ret)
		return 0;

	return fill_level & SMI330_FIFO_FILL_LEVEL_MASK;
}

static int smi330_get_fifo_odr(struct smi330_data *data, s64 *tsamp)
{
	bool acc_en, gyro_en;
	enum smi330_odr max_odr;

	/* The frame rate follows the sensors stored in the FIFO (TCD 7.8.2) */
	acc_en = (data->fifo_srcs & SMI330_FIFO_CONF_ACC_EN_MASK) &&
		 data->savestate.acc_pwr != SMI330_MODE_SUSPEND;
	gyro_en = (data->fifo_srcs & SMI330_FIFO_CONF_GYR_EN_MASK) &&
		  data->savestate.gyr_pwr != SMI330_MODE_SUSPEND;

	if (acc_en && gyro_en)
		max_odr = max(data->savestate.acc_odr, data->savestate.gyr_odr);
	else if (acc_en)
		max_odr = data->savestate.acc_odr;
	else if (gyro_en)
		max_odr = data->savestate.gyr_odr;
	else
		return -EINVAL;

	return smi330_get_odr_ns(max_odr, tsamp);
}

static int smi330_config_auto_op_mode(struct smi330_data *data,
				      enum smi330_auto_op_mode auto_op_mode)
{
	switch (auto_op_mode) {
	case SMI330_AUTO_OP_EN_ALL:
		return regmap_update_bits(data->regmap, SMI330_ALT_CONF_REG,
					  SMI330_ALT_CONF_EN_MASK,
					  SMI330_ALT_CONF_EN_MASK);
	case SMI330_AUTO_OP_EN_ACC:
		return regmap_update_bits(data->regmap, SMI330_ALT_CONF_REG,
					  SMI330_ALT_CONF_EN_MASK,
					  SMI330_ALT_CONF_ACC_EN_MASK);
	case SMI330_AUTO_OP_EN_GYR:
		return regmap_update_bits(data->regmap, SMI330_ALT_CONF_REG,
					  SMI330_ALT_CONF_EN_MASK,
					  SMI330_ALT_CONF_GYR_EN_MASK);
	case SMI330_AUTO_OP_DISABLE:
		return regmap_update_bits(data->regmap, SMI330_ALT_CONF_REG,
					  SMI330_ALT_CONF_EN_MASK, 0);
	default:
		return -EINVAL;
	}
}

static int smi330_auto_op_cond(struct smi330_data *data,
			       enum smi330_auto_op_config auto_op_config,
			       enum smi330_auto_op_adv_feat auto_op_adv_feat)
{
	int ret, val, mask;

	ret = smi330_sync_ext_regs(data);
	if (ret)
		return ret;

	ret = smi330_get_regs_dma(SMI330_ALT_CONF_CHG_EX_REG, &val, data);
	if (ret)
		return ret;

	switch (auto_op_config) {
	case SMI330_AUTO_OP_CONFIG_ALT:
		if (FIELD_GET(SMI330_ALT_CONF_CHG_USER_MASK, val) !=
		    auto_op_adv_feat) {
			mask = SMI330_ALT_CONF_CHG_ALT_MASK;
			break;
		}
		return -EIO;
	case SMI330_AUTO_OP_CONFIG_USER:
		if (FIELD_GET(SMI330_ALT_CONF_CHG_ALT_MASK, val) !=
		    auto_op_adv_feat) {
			mask = SMI330_ALT_CONF_CHG_USER_MASK;
			break;
		}
		return -EIO;
	default:
		return -EINVAL;
	}

	/* FIELD_PREP is not possible with non-const mask */
	val = ((auto_op_adv_feat << (__builtin_ffs(mask) - 1)) & mask) |
	      (val & ~mask);

	return smi330_set_regs_dma(SMI330_ALT_CONF_CHG_EX_REG, val, data);
}

/*
 * Save the configuration that a self-test or self-calibration changes. Neither
 * may start while the feature engine is busy, e.g. with a self-calibration
 * that did not stop, because the saved configuration would be overwritten.
 */
static int smi330_sc_st_store_config(struct smi330_data *data)
{
	int ret, io1_data;

	ret = smi330_self_cal_recover(data);
	if (ret)
		return ret;

	ret = regmap_read(data->regmap, SMI330_FEATURE_IO1_REG, &io1_data);
	if (ret)
		return ret;

	if (FIELD_GET(SMI330_FEATURE_IO1_STATE_MASK, io1_data))
		return -EBUSY;

	ret = smi330_get_sensor_config_reg(data, SMI330_ACCEL,
					   &data->sc_st_savestate.acc_cfg);
	if (ret)
		return ret;

	ret = smi330_get_sensor_config_reg(data, SMI330_ALT_ACCEL,
					   &data->sc_st_savestate.alt_acc_cfg);
	if (ret)
		return ret;

	return smi330_get_sensor_config_reg(data, SMI330_ALT_GYRO,
					    &data->sc_st_savestate.alt_gyr_cfg);
}

static int smi330_sc_st_set_precondition(struct smi330_data *data)
{
	int ret, mask, acc_cfg, old_cfg;
	unsigned long delay_us = SMI330_POWER_ON_DELAY;
	s64 odr_ns;

	mask = SMI330_CFG_MODE_MASK | SMI330_CFG_ODR_MASK;

	acc_cfg = FIELD_PREP(SMI330_CFG_MODE_MASK, SMI330_MODE_HIGH_PERF) |
		  FIELD_PREP(SMI330_CFG_ODR_MASK, SMI330_ODR_100_HZ);

	ret = smi330_set_sensor_config_reg(data, SMI330_ACCEL, mask, acc_cfg);
	if (ret)
		return ret;

	/*
	 * A new configuration takes effect when the sampling grids of the
	 * previous and the new ODR coincide (TCD 7.7): wait one sample period
	 * of the previous ODR on top of the start-up time.
	 */
	old_cfg = data->sc_st_savestate.acc_cfg;
	if (FIELD_GET(SMI330_CFG_MODE_MASK, old_cfg) != SMI330_MODE_SUSPEND &&
	    !smi330_get_odr_ns(FIELD_GET(SMI330_CFG_ODR_MASK, old_cfg),
			       &odr_ns))
		delay_us += div_s64(odr_ns, NSEC_PER_USEC);
	fsleep(delay_us);

	ret = smi330_set_sensor_config(data, SMI330_ALT_ACCEL, SMI330_MODE,
				       SMI330_MODE_SUSPEND, true);
	if (ret)
		return ret;

	return smi330_set_sensor_config(data, SMI330_ALT_GYRO, SMI330_MODE,
					SMI330_MODE_SUSPEND, true);
}

static int smi330_sc_st_restore_config(struct smi330_data *data)
{
	int ret;

	ret = smi330_set_sensor_config_reg(data, SMI330_ACCEL, SMI330_CFG_MASK,
					   data->sc_st_savestate.acc_cfg);
	if (ret)
		return ret;

	ret = smi330_set_sensor_config_reg(data, SMI330_ALT_ACCEL,
					   SMI330_CFG_MASK,
					   data->sc_st_savestate.alt_acc_cfg);
	if (ret)
		return ret;

	return smi330_set_sensor_config_reg(data, SMI330_ALT_GYRO,
					    SMI330_CFG_MASK,
					    data->sc_st_savestate.alt_gyr_cfg);
}

/*
 * Restores the configuration after a self-test or self-calibration. If that
 * fails, the next configuration change retries it, and the next self-test or
 * self-calibration does not save the temporary configuration as the user's.
 */
static int smi330_sc_st_finish(struct smi330_data *data)
{
	int ret = smi330_sc_st_restore_config(data);

	if (ret)
		data->sc_abort_pending = true;

	return ret;
}

static int smi330_get_st_result(struct smi330_data *data,
				enum smi330_sensor sensor)
{
	int ret, st_result, expected_result, io1_data;

	if (sensor == SMI330_ACCEL)
		expected_result = SMI330_ST_ACC_SUCCESS_MASK;
	else
		expected_result = SMI330_ST_GYR_SUCCESS_MASK;

	ret = regmap_read_poll_timeout(
		data->regmap, SMI330_FEATURE_IO1_REG, io1_data,
		FIELD_GET(SMI330_FEATURE_IO1_SC_COMPLETE_MASK, io1_data) == 1,
		SMI330_FEAT_ENG_POLL, SMI330_FEAT_ENG_TIMEOUT);
	if (ret)
		return ret;

	if (FIELD_GET(SMI330_FEATURE_IO1_ST_RESULT_MASK, io1_data)) {
		ret = regmap_write(data->regmap, SMI330_FEATURE_DATA_ADDR_REG,
				   SMI330_ST_RESULT_EX_REG);
		if (ret)
			return ret;

		ret = regmap_read(data->regmap, SMI330_FEATURE_DATA_TX_REG,
				  &st_result);
		if (ret)
			return ret;

		pr_info("Self-Test result: 0x%02x\n", st_result);

		if ((st_result & expected_result) != expected_result)
			return SMI330_DIAG_FAILED;
	} else {
		return SMI330_DIAG_FAILED;
	}

	return 0;
}

static int smi330_set_self_test_mode(struct smi330_data *data,
				     enum smi330_sensor sensor)
{
	int ret = regmap_write(data->regmap, SMI330_FEATURE_DATA_ADDR_REG,
			       SMI330_ST_SELECT_EX_REG);
	if (ret)
		return ret;

	if (sensor == SMI330_ACCEL)
		return regmap_write(data->regmap, SMI330_FEATURE_DATA_TX_REG,
				    SMI330_ST_SELECT_ACC_MASK);
	else
		return regmap_write(data->regmap, SMI330_FEATURE_DATA_TX_REG,
				    SMI330_ST_SELECT_GYR_MASK);
}

static int smi330_perform_self_test(struct smi330_data *data,
				    enum smi330_sensor sensor)
{
	int ret, cfg_restore;

	ret = smi330_sc_st_store_config(data);
	if (ret)
		return ret;

	ret = smi330_sc_st_set_precondition(data);
	if (ret)
		goto out;

	ret = smi330_set_self_test_mode(data, sensor);
	if (ret)
		goto out;

	ret = regmap_write(data->regmap, SMI330_CMD_REG, SMI330_CMD_SELF_TEST);
	if (ret)
		goto out;

	fsleep(SMI330_SC_ST_DELAY);

	ret = smi330_get_st_result(data, sensor);

out:
	cfg_restore = smi330_sc_st_finish(data);
	/* An error, also of the restore, takes precedence over the result */
	return ret < 0 || !cfg_restore ? ret : cfg_restore;
}

static int smi330_self_calib_select(struct smi330_data *data)
{
	int ret;

	ret = regmap_write(data->regmap, SMI330_FEATURE_DATA_ADDR_REG,
			   SMI330_GYRO_SC_SELECT_EX_REG);
	if (ret)
		return ret;

	return regmap_write(data->regmap, SMI330_FEATURE_DATA_TX_REG,
			    SMI330_GYRO_SC_SELECT_ALL_MASK);
}

static bool smi330_self_cal_running(int io1_data)
{
	return FIELD_GET(SMI330_FEATURE_IO1_STATE_MASK, io1_data) ==
	       SMI330_FEATURE_IO1_STATE_SELF_CAL;
}

/* Abort a running self-calibration and wait until it has stopped */
static int smi330_self_calibration_abort(struct smi330_data *data)
{
	int ret, io1;

	ret = regmap_write(data->regmap, SMI330_CMD_REG,
			   SMI330_CMD_SELF_CALIBRATION_ABORT);
	if (!ret)
		ret = regmap_read_poll_timeout(data->regmap,
					       SMI330_FEATURE_IO1_REG, io1,
					       !smi330_self_cal_running(io1),
					       SMI330_FEAT_ENG_POLL,
					       SMI330_FEAT_ENG_TIMEOUT);
	return ret;
}

/*
 * Complete the abort of a self-calibration that did not stop, then restore
 * the configuration from before the self-calibration. Until it has stopped,
 * the configuration must not change (TCD 7.10). If the restore fails, it is
 * retried on the next call, and the saved configuration is kept meanwhile.
 */
static int smi330_self_cal_recover(struct smi330_data *data)
{
	int ret, io1;

	if (!data->sc_abort_pending)
		return 0;

	ret = regmap_read(data->regmap, SMI330_FEATURE_IO1_REG, &io1);
	if (ret)
		return ret;

	if (smi330_self_cal_running(io1) && smi330_self_calibration_abort(data))
		return -EBUSY;

	/* The restore writes through smi330_set_sensor_config_reg() */
	data->sc_abort_pending = false;
	ret = smi330_sc_st_restore_config(data);
	if (ret)
		data->sc_abort_pending = true;

	return ret;
}

static int smi330_self_calibration(struct smi330_data *data,
				   struct iio_dev *indio_dev)
{
	struct device *dev = regmap_get_device(data->regmap);
	int ret, cfg_restore, io1_data, abort_ret;

	ret = smi330_sc_st_store_config(data);
	if (ret)
		return ret;

	ret = smi330_sc_st_set_precondition(data);
	if (ret)
		goto out;

	ret = smi330_self_calib_select(data);
	if (ret)
		goto out;

	ret = regmap_write(data->regmap, SMI330_CMD_REG,
			   SMI330_CMD_SELF_CALIBRATION);
	if (ret)
		goto out;

	fsleep(SMI330_SC_ST_DELAY);

	ret = regmap_read_poll_timeout(
		data->regmap, SMI330_FEATURE_IO1_REG, io1_data,
		FIELD_GET(SMI330_FEATURE_IO1_SC_COMPLETE_MASK, io1_data) == 1,
		SMI330_FEAT_ENG_POLL, SMI330_FEAT_ENG_TIMEOUT);
	if (ret) {
		/*
		 * The configuration must not change while a self-calibration
		 * runs (TCD 7.10): abort it. If it may still be running, keep
		 * the configuration until a later abort succeeds.
		 */
		abort_ret = smi330_self_calibration_abort(data);
		if (abort_ret) {
			dev_err(dev,
				"Self-calibration did not stop (%d), configuration not restored\n",
				abort_ret);
			data->sc_abort_pending = true;
			return ret;
		}
		goto out;
	}

	if (!FIELD_GET(SMI330_FEATURE_IO1_SC_RESULT_MASK, io1_data))
		ret = SMI330_DIAG_FAILED;

out:
	cfg_restore = smi330_sc_st_finish(data);
	return ret < 0 || !cfg_restore ? ret : cfg_restore;
}

static int smi330_enable_feature_engine(struct smi330_data *data)
{
	int ret, io1;

	ret = regmap_write(data->regmap, SMI330_FEATURE_IO2_REG,
			   SMI330_FEATURE_IO2_STARTUP_CONFIG);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, SMI330_FEATURE_IO_STATUS_REG,
			   SMI330_FEATURE_IO_STATUS_MASK);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, SMI330_FEATURE_CTRL_REG,
			   SMI330_FEATURE_CTRL_ENABLE);
	if (ret)
		return ret;

	return regmap_read_poll_timeout(data->regmap, SMI330_FEATURE_IO1_REG,
					io1,
					FIELD_GET(SMI330_FEATURE_IO1_ERROR_MASK,
						  io1) == 1,
					SMI330_FEAT_ENG_POLL,
					SMI330_FEAT_ENG_TIMEOUT);
}

static int smi330_enable_adv_feat(struct smi330_data *data, int mask, int val)
{
	int ret, io0, io_status;

	ret = regmap_read(data->regmap, SMI330_FEATURE_IO0_REG, &io0);
	if (ret)
		return ret;

	io_status = FIELD_PREP(SMI330_FEATURE_IO_STATUS_MASK, 1);

	/*
	 * An active configuration must be cleared before it is changed
	 * (TCD 7.17.2.17, FEATURE_IO0).
	 */
	if (io0) {
		ret = regmap_write(data->regmap, SMI330_FEATURE_IO0_REG, 0);
		if (ret)
			return ret;

		ret = regmap_write(data->regmap, SMI330_FEATURE_IO_STATUS_REG,
				   io_status);
		if (ret)
			return ret;
	}

	/* write the new configuration and sync it to the feature engine */
	ret = regmap_write(data->regmap, SMI330_FEATURE_IO0_REG,
			   (io0 & ~mask) | (val & mask));
	if (ret)
		return ret;

	return regmap_write(data->regmap, SMI330_FEATURE_IO_STATUS_REG,
			    io_status);
}

/*
 * After power-on or a soft reset the interface is in I2C mode. A rising
 * edge on CSB, e.g. from this read, switches it to SPI after 200 us
 * (TCD 6.1); the read data is invalid.
 */
static void smi330_dummy_read(struct smi330_data *data)
{
	int dummy;

	regmap_read(data->regmap, SMI330_CHIP_ID_REG, &dummy);
	fsleep(SMI330_SPI_SWITCH_DELAY);
}

static int smi330_soft_reset(struct smi330_data *data)
{
	int ret;

	ret = regmap_write(data->regmap, SMI330_CMD_REG, SMI330_CMD_SOFT_RESET);
	if (ret)
		return ret;
	fsleep(SMI330_SOFT_RESET_DELAY);

	smi330_dummy_read(data);

	ret = smi330_enable_feature_engine(data);

	return ret;
}

static bool smi330_fifo_held(const struct smi330_data *data)
{
	return data->fifo_pos < data->fifo_count;
}

/*
 * Held frames wait for the consumer to read. Nothing tells the driver when
 * it has, and the FIFO interrupts are unmapped meanwhile, so fifo_work has to
 * try again, also to map them again after a failed write. Called with the
 * lock held, or while the interrupts are off and the work is cancelled.
 */
static void smi330_fifo_retry(struct smi330_data *data)
{
	if (smi330_fifo_held(data) || data->fifo_irq_off)
		schedule_delayed_work(&data->fifo_work,
				      msecs_to_jiffies(SMI330_FIFO_RETRY_MS));
}

/*
 * Map the FIFO watermark and full interrupts to the data interrupt pin, or
 * unmap them while frames are held. The FIFO is not read then, so the
 * watermark condition persists: a latched pin is asserted again right after
 * each status read (TCD 7.12), and a level triggered host interrupt would
 * fire without end.
 */
static int smi330_fifo_irq_map(struct smi330_data *data, bool on)
{
	int ret, val = 0;

	if (on)
		val = FIELD_PREP(SMI330_INT_MAP2_FIFO_WM_MASK,
				 data->cfg.data_irq) |
		      FIELD_PREP(SMI330_INT_MAP2_FIFO_FULL_MASK,
				 data->cfg.data_irq);
	ret = regmap_update_bits(data->regmap, SMI330_INT_MAP2_REG,
				 SMI330_INT_MAP2_FIFO_MASK, val);
	if (!ret)
		data->fifo_irq_off = !on;
	return ret;
}

/*
 * Move the frames read from the FIFO to the IIO buffer, oldest first, until
 * it is full. Returns the number of frames moved; the others stay held.
 */
static int smi330_fifo_push(struct iio_dev *indio_dev)
{
	struct smi330_data *data = iio_priv(indio_dev);
	int frame_len = SMI330_FIFO_SENSOR_WORDS * hweight32(data->fifo_srcs);
	int moved = 0;
	s64 timestamp;

	for (; data->fifo_pos < data->fifo_count; data->fifo_pos++, moved++) {
		/*
		 * FIFO_CONF follows the active scan mask, so a frame holds
		 * exactly the active channels in scan order.
		 */
		memcpy(data->buf, &data->fifo[data->fifo_pos * frame_len],
		       frame_len * sizeof(__le16));
		timestamp = data->fifo_first + data->fifo_pos * data->fifo_step;
		if (smi330_iio_push_to_buffers_with_timestamp(indio_dev,
							      data->buf,
							      timestamp))
			break;
	}

	return moved;
}

/*
 * Move complete frames to the IIO buffer: first those held from the last
 * FIFO read, then frames read from the FIFO, up to max_frames in all. The
 * timestamps are interpolated between the last read and now, the time of the
 * newest frame in the FIFO. Frames the IIO buffer has no room for stay held,
 * and the FIFO is not read before they are moved. Called from the interrupt
 * thread or fifo_work (from_irq), or by a flush to the IIO buffer. Returns
 * the number of frames moved or a negative error code.
 */
static int smi330_fifo_drain(struct iio_dev *indio_dev, s64 now,
			     unsigned int max_frames, bool from_irq)
{
	int ret = 0;
	int fill_level, frame_count, read_count, frame_len, moved;
	struct smi330_data *data = iio_priv(indio_dev);
	struct device *dev = regmap_get_device(data->regmap);
	s64 tsamp, last_pushed = 0;

	/* A frame holds XYZ of each sensor enabled in FIFO_CONF */
	frame_len = SMI330_FIFO_SENSOR_WORDS * hweight32(data->fifo_srcs);
	if (frame_len == 0)
		return 0;

	moved = smi330_fifo_push(indio_dev);
	if (smi330_fifo_held(data) || moved >= max_frames)
		goto done;

	fill_level = smi330_get_fifo_length(data);

	/*
	 * The fill level field is 11 bits wide, but the FIFO holds at most
	 * SMI330_FIFO_MAX_LENGTH words. A larger value can only come from a
	 * corrupted bus read; never read more than data->fifo can hold.
	 */
	if (fill_level > (int)SMI330_FIFO_MAX_LENGTH) {
		dev_warn_ratelimited(dev,
				     "Invalid FIFO fill level %d, flushing FIFO\n",
				     fill_level);
		data->last_timestamp = 0;
		ret = regmap_write(data->regmap, SMI330_FIFO_CTRL_REG,
				   SMI330_FIFO_CTRL_FLUSH_MASK);
		goto done;
	}

	frame_count = fill_level / frame_len;
	if (frame_count == 0)
		goto done;

	/*
	 * A full FIFO overwrites its oldest frames, and its fill level does not
	 * reach the capacity then: the full threshold lies before the last two
	 * frames (TCD 7.8.3). A level above any watermark comes only from a late
	 * drain or from held frames, when the full interrupt is unmapped:
	 * restart the time base, or the time of the frames lost would be spread
	 * over those read. Without a loss the frames are timed from now at the
	 * nominal period, never before the last one pushed.
	 */
	if (fill_level > (int)SMI330_FIFO_MAX_WM)
		data->last_timestamp = 0;

	/*
	 * No frame is held here: the last frame of the last read is the last
	 * one in the IIO buffer, and every frame read now is newer.
	 */
	if (data->fifo_count)
		last_pushed = data->fifo_first +
			      (data->fifo_count - 1) * data->fifo_step;

	/*
	 * A flush to the IIO buffer may have read the FIFO after this
	 * interrupt fired: the frames left are newer than its timestamp.
	 */
	if (now <= max(data->last_timestamp, last_pushed))
		now = iio_get_time_ns(indio_dev);

	if (data->last_timestamp != 0) {
		tsamp = div_s64(now - data->last_timestamp, frame_count);
	} else {
		ret = smi330_get_fifo_odr(data, &tsamp);
		if (ret)
			goto done;
		/*
		 * A restarted time base backdates the frames from now. The
		 * FIFO full flag comes two frames before the FIFO overwrites
		 * any (TCD 7.8.3), and the interrupt thread may run late, so
		 * the oldest frame may directly follow the last one pushed:
		 * then spread the frames over the time since.
		 */
		if (last_pushed &&
		    now - tsamp * (frame_count - 1) <= last_pushed)
			tsamp = div_s64(now - last_pushed, frame_count);
	}

	/* Read complete frames only, the oldest first */
	read_count = min_t(unsigned int, frame_count, max_frames - moved);
	ret = regmap_noinc_read(data->regmap, SMI330_FIFO_DATA_REG, data->fifo,
				read_count * frame_len * sizeof(__le16));
	if (ret) {
		/* The frames are lost: restart the time base */
		data->last_timestamp = 0;
		goto rearm;
	}

	data->fifo_pos = 0;
	data->fifo_count = read_count;
	data->fifo_first = now - tsamp * (frame_count - 1);
	data->fifo_step = tsamp;
	/* The time of the last frame read; frames left follow it */
	data->last_timestamp = now - tsamp * (frame_count - read_count);
	moved += smi330_fifo_push(indio_dev);

rearm:
	/*
	 * The watermark interrupt is armed again by the interrupt thread
	 * only: if the FIFO is still at the watermark after a flush to the
	 * IIO buffer, the interrupt is pending and its thread drains it.
	 *
	 * Frames that arrived during the read stay in the FIFO for the next
	 * interrupt. In non-latched mode the watermark interrupt stays
	 * asserted while the fill level is at or above the watermark (TCD
	 * 7.12): no new edge would come, and the bus does not keep up with
	 * the data rate. Only then flush the FIFO.
	 */
	if (from_irq) {
		fill_level = smi330_get_fifo_length(data);
		if (fill_level >= data->watermark) {
			/*
			 * The flushed frames are lost: restart the time base,
			 * or the gap would stretch the sample period of the
			 * next frames.
			 */
			data->last_timestamp = 0;
			regmap_write(data->regmap, SMI330_FIFO_CTRL_REG,
				     SMI330_FIFO_CTRL_FLUSH_MASK);
		}
	}

done:
	if (smi330_fifo_held(data)) {
		if (!data->fifo_irq_off)
			smi330_fifo_irq_map(data, false);
	} else if (data->fifo_irq_off && !smi330_fifo_irq_map(data, true)) {
		/*
		 * The FIFO may be at the watermark when the interrupts are
		 * mapped again: it was not read while frames were held, or
		 * frames arrived since. Whether mapping a condition that holds
		 * gives an edge is not specified, and without one an edge
		 * triggered stream would stall: let fifo_work drain the FIFO
		 * then, also if the level is unknown.
		 */
		if (regmap_read(data->regmap, SMI330_FIFO_FILL_LEVEL_REG,
				&fill_level) ||
		    (fill_level & SMI330_FIFO_FILL_LEVEL_MASK) >=
			    data->watermark)
			schedule_delayed_work(&data->fifo_work, 0);
	}
	smi330_fifo_retry(data);

	/* The interrupt reports any error, a flush only if it moved nothing */
	if (ret < 0 && (from_irq || !moved))
		return ret;
	return moved;
}

/* Drain the FIFO on a watermark or FIFO full interrupt */
static int smi330_fifo_handler(struct iio_dev *indio_dev)
{
	struct smi330_data *data = iio_priv(indio_dev);
	int ret;

	ret = smi330_fifo_drain(indio_dev, data->current_timestamp, UINT_MAX,
				true);

	return ret < 0 ? ret : 0;
}

/*
 * Once held frames are moved, drain the FIFO as its interrupt would have:
 * the interrupt found the IIO buffer full and left the FIFO alone.
 */
static void smi330_fifo_work(struct work_struct *work)
{
	struct smi330_data *data = container_of(to_delayed_work(work),
						struct smi330_data, fifo_work);
	struct iio_dev *indio_dev = data->indio_dev;

	mutex_lock(&data->lock);
	if (data->cfg.op_mode == SMI330_FIFO)
		smi330_fifo_drain(indio_dev, iio_get_time_ns(indio_dev),
				  UINT_MAX, true);
	mutex_unlock(&data->lock);
}

/*
 * Move up to count samples from the FIFO to the IIO buffer before the
 * watermark is reached. The IIO core calls this when a read finds fewer
 * samples in the buffer than requested, e.g. the non-blocking read of an
 * Android flush, which must deliver all samples batched so far. count is not
 * limited to the room left in the IIO buffer: samples it cannot take stay
 * held.
 */
static int smi330_hwfifo_flush_to_buffer(struct iio_dev *indio_dev,
					 unsigned int count)
{
	struct smi330_data *data = iio_priv(indio_dev);
	int ret = 0;

	if (!count)
		return 0;

	mutex_lock(&data->lock);
	if (data->cfg.op_mode == SMI330_FIFO)
		ret = smi330_fifo_drain(indio_dev, iio_get_time_ns(indio_dev),
					count, false);
	mutex_unlock(&data->lock);

	return ret;
}

static irqreturn_t smi330_trigger_handler(int irq, void *p)
{
	struct iio_poll_func *pf = p;
	struct iio_dev *indio_dev = pf->indio_dev;
	struct smi330_data *data = iio_priv(indio_dev);
	struct device *dev = regmap_get_device(data->regmap);
	int ret;

	mutex_lock(&data->lock);
	if (data->cfg.op_mode == SMI330_FIFO) {
		dev_warn(dev, "Can't use trigger when FIFO enabled\n");
		goto out;
	}

	/* One burst read keeps accel and gyro consistent (TCD 7.3) */
	ret = regmap_bulk_read(data->regmap, SMI330_ACCEL_X_REG, data->buf,
			       SMI330_SCAN_LEN);
	if (ret)
		goto out;

	smi330_pack_scan(indio_dev, data->buf, data->buf);
	smi330_iio_push_to_buffers_with_timestamp(indio_dev, data->buf,
						  pf->timestamp);

out:
	mutex_unlock(&data->lock);
	iio_trigger_notify_done(indio_dev->trig);
	return IRQ_HANDLED;
}

/* Interrupt pin of an IRQ number, SMI330_INT_DISABLED if not known */
static enum smi330_int_out smi330_irq_pin(struct smi330_data *data, int irq)
{
	if (irq == data->data_irq_num)
		return data->cfg.data_irq;
	if (irq == data->feat_irq_num)
		return data->cfg.feat_irq;
	return SMI330_INT_DISABLED;
}

static irqreturn_t smi330_irq_thread_handler(int irq, void *indio_dev_)
{
	int ret, int_stat;
	s16 int_status[2] = { 0 };
	struct iio_dev *indio_dev = indio_dev_;
	struct smi330_data *data = iio_priv(indio_dev);
	struct device *dev = regmap_get_device(data->regmap);
	enum smi330_int_out pin = smi330_irq_pin(data, irq);
	s64 timestamp;

	timestamp = atomic64_read(&data->irq_timestamp[pin == SMI330_INT_2]);

	mutex_lock(&data->lock);

	/*
	 * Read (and thereby clear) only the status of the pin that fired; the
	 * other pin is handled by its own thread with its own timestamp. If
	 * the IRQ is not known, read both.
	 */
	if (pin == SMI330_INT_1 || pin == SMI330_INT_2) {
		ret = regmap_read(data->regmap,
				  SMI330_INT1_STATUS_REG + (pin - SMI330_INT_1),
				  &int_stat);
	} else {
		ret = regmap_bulk_read(data->regmap, SMI330_INT1_STATUS_REG,
				       int_status, 2);
		int_stat = int_status[0] | int_status[1];
	}
	if (ret) {
		mutex_unlock(&data->lock);
		return IRQ_NONE;
	}

	data->current_timestamp = timestamp;

	/*
	 * A full FIFO overwrites its oldest frames: the frames since the last
	 * interrupt are not all there, so restart the time base.
	 */
	if (FIELD_GET(SMI330_INT_STATUS_FFULL_MASK, int_stat))
		data->last_timestamp = 0;

	if (FIELD_GET(SMI330_INT_STATUS_FWM_MASK, int_stat) ||
	    FIELD_GET(SMI330_INT_STATUS_FFULL_MASK, int_stat)) {
		/* The events of this status read must still be reported */
		ret = smi330_fifo_handler(indio_dev);
		if (ret)
			dev_err_ratelimited(dev, "FIFO read failed (%d)\n",
					    ret);
	}

	/* The trigger handler takes the lock itself */
	mutex_unlock(&data->lock);

	if (FIELD_GET(SMI330_INT_STATUS_ACC_GYR_DRDY_MASK, int_stat)) {
		indio_dev->pollfunc->timestamp = timestamp;
		iio_trigger_poll_nested(data->trig);
	}

	if (FIELD_GET(SMI330_INT_STATUS_ANYMO_MASK, int_stat)) {
		iio_push_event(indio_dev,
			       IIO_MOD_EVENT_CODE(IIO_ACCEL, 0,
						  IIO_MOD_X_OR_Y_OR_Z,
						  IIO_EV_TYPE_ROC,
						  IIO_EV_DIR_RISING),
			       timestamp);
	}

	if (FIELD_GET(SMI330_INT_STATUS_NOMO_MASK, int_stat)) {
		iio_push_event(indio_dev,
			       IIO_MOD_EVENT_CODE(IIO_ACCEL, 0,
						  IIO_MOD_X_OR_Y_OR_Z,
						  IIO_EV_TYPE_ROC,
						  IIO_EV_DIR_FALLING),
			       timestamp);
	}

	if (FIELD_GET(SMI330_INT_STATUS_TILT_MASK, int_stat)) {
		iio_push_event(indio_dev,
			       IIO_MOD_EVENT_CODE(IIO_ACCEL, 0,
						  IIO_MOD_X_OR_Y_OR_Z,
						  IIO_EV_TYPE_CHANGE,
						  IIO_EV_DIR_EITHER),
			       timestamp);
	}

	return IRQ_HANDLED;
}

static irqreturn_t smi330_irq_handler(int irq, void *p)
{
	struct iio_dev *indio_dev = p;
	struct smi330_data *data = iio_priv(indio_dev);

	atomic64_set(&data->irq_timestamp[smi330_irq_pin(data, irq) ==
					  SMI330_INT_2],
		     iio_get_time_ns(indio_dev));

	return IRQ_WAKE_THREAD;
}

static int smi330_set_int_pin_config(struct smi330_data *data,
				     enum smi330_int_out irq_num,
				     bool active_high, bool open_drain,
				     bool latch)
{
	int ret, mask, val;

	val = active_high ? SMI330_IO_INT_CTRL_LVL : 0;
	val |= open_drain ? SMI330_IO_INT_CTRL_OD : 0;
	val |= SMI330_IO_INT_CTRL_EN;

	switch (irq_num) {
	case SMI330_INT_1:
		mask = SMI330_IO_INT_CTRL_INT1_MASK;
		val = FIELD_PREP(mask, val);
		break;
	case SMI330_INT_2:
		mask = SMI330_IO_INT_CTRL_INT2_MASK;
		val = FIELD_PREP(mask, val);
		break;
	default:
		return -EINVAL;
	}

	ret = regmap_update_bits(data->regmap, SMI330_IO_INT_CTRL_REG, mask,
				 val);
	if (ret)
		return ret;

	return regmap_update_bits(data->regmap, SMI330_INT_CONF_REG,
				  SMI330_INT_CONF_LATCH_MASK,
				  FIELD_PREP(SMI330_INT_CONF_LATCH_MASK,
					     latch));
}

static int smi330_setup_irq(struct device *dev, struct iio_dev *indio_dev,
			    int irq, enum smi330_int_out irq_num)
{
	int ret, irq_type;
	bool open_drain, active_high, latch;
	struct smi330_data *data = iio_priv(indio_dev);
	struct irq_data *desc;

	desc = irq_get_irq_data(irq);
	if (!desc)
		return -EINVAL;

	irq_type = irqd_get_trigger_type(desc);
	switch (irq_type) {
	case IRQF_TRIGGER_RISING:
		latch = false;
		active_high = true;
		break;
	case IRQF_TRIGGER_HIGH:
		latch = true;
		active_high = true;
		break;
	case IRQF_TRIGGER_FALLING:
		latch = false;
		active_high = false;
		break;
	case IRQF_TRIGGER_LOW:
		latch = true;
		active_high = false;
		break;
	default:
		return -EINVAL;
	}

	/*
	 * INT_CONF.int_latch applies to both pins: they need the same kind of
	 * trigger (edge: pulsed, level: latched).
	 */
	if (data->int_latch >= 0 && data->int_latch != latch) {
		dev_err(dev, "INT1 and INT2 need the same trigger type\n");
		return -EINVAL;
	}
	data->int_latch = latch;

	open_drain = device_property_read_bool(dev, "drive-open-drain");

	ret = smi330_set_int_pin_config(data, irq_num, active_high, open_drain,
					latch);
	if (ret)
		return ret;

	return devm_request_threaded_irq(dev, irq, smi330_irq_handler,
					 smi330_irq_thread_handler,
					 irq_type | IRQF_ONESHOT,
					 indio_dev->name, indio_dev);
}

static int smi330_register_irq(struct device *dev, struct iio_dev *indio_dev)
{
	int ret, irq;
	struct smi330_data *data = iio_priv(indio_dev);
	struct smi330_cfg *cfg = &data->cfg;
	struct fwnode_handle *fwnode;

	fwnode = dev_fwnode(dev);
	if (!fwnode)
		return -ENODEV;

	/*
	 * Propagate -EPROBE_DEFER: the interrupt controller may not be ready
	 * yet, which must not turn into a permanent probe failure.
	 */
	irq = fwnode_irq_get_byname(fwnode, "INT1");
	if (irq == -EPROBE_DEFER)
		return irq;
	if (irq > 0) {
		ret = smi330_setup_irq(dev, indio_dev, irq, SMI330_INT_1);
		if (ret)
			return ret;
		if (cfg->data_irq == SMI330_INT_1)
			data->data_irq_num = irq;
		if (cfg->feat_irq == SMI330_INT_1)
			data->feat_irq_num = irq;
	} else if (cfg->data_irq == SMI330_INT_1 ||
		   cfg->feat_irq == SMI330_INT_1) {
		return -ENODEV;
	}

	irq = fwnode_irq_get_byname(fwnode, "INT2");
	if (irq == -EPROBE_DEFER)
		return irq;
	if (irq > 0) {
		ret = smi330_setup_irq(dev, indio_dev, irq, SMI330_INT_2);
		if (ret)
			return ret;
		if (cfg->data_irq == SMI330_INT_2)
			data->data_irq_num = irq;
		if (cfg->feat_irq == SMI330_INT_2)
			data->feat_irq_num = irq;
	} else if (cfg->data_irq == SMI330_INT_2 ||
		   cfg->feat_irq == SMI330_INT_2) {
		return -ENODEV;
	}

	return 0;
}

static int smi330_hw_fifo_enable(struct iio_dev *indio_dev)
{
	int ret, srcs = 0;
	struct smi330_data *data = iio_priv(indio_dev);
	struct device *dev = regmap_get_device(data->regmap);

	if (data->savestate.acc_pwr == SMI330_MODE_LOW_POWER ||
	    data->savestate.gyr_pwr == SMI330_MODE_LOW_POWER) {
		dev_warn(dev, "Fifo can't be enabled in low power mode");
		return -EINVAL;
	}

	/* A new stream: nothing is carried over from the last one */
	data->last_timestamp = 0;
	data->fifo_count = 0;

	/*
	 * Store only the buffered sensors: the FIFO then runs at their ODR
	 * and never holds dummy frames of a sensor that is not buffered.
	 */
	if (smi330_scan_has(indio_dev, SMI330_SCAN_MASK_ACCEL))
		srcs |= SMI330_FIFO_CONF_ACC_EN_MASK;
	if (smi330_scan_has(indio_dev, SMI330_SCAN_MASK_GYRO))
		srcs |= SMI330_FIFO_CONF_GYR_EN_MASK;

	ret = regmap_update_bits(data->regmap, SMI330_FIFO_CONF_REG,
				 SMI330_FIFO_CONF_MASK, srcs);
	if (ret)
		return ret;
	data->fifo_srcs = srcs;

	ret = smi330_fifo_irq_map(data, true);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, SMI330_FIFO_CTRL_REG,
			   SMI330_FIFO_CTRL_FLUSH_MASK);
	if (ret)
		return ret;

	data->cfg.op_mode = SMI330_FIFO;

	return 0;
}

static int smi330_hw_fifo_disable(struct iio_dev *indio_dev)
{
	int ret;
	struct smi330_data *data = iio_priv(indio_dev);

	ret = regmap_update_bits(data->regmap, SMI330_FIFO_CONF_REG,
				 SMI330_FIFO_CONF_MASK, 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(data->regmap, SMI330_INT_MAP2_REG,
				 SMI330_INT_MAP2_FIFO_MASK, 0);
	if (ret)
		return ret;
	/* Not because frames are held: fifo_work must not map them again */
	data->fifo_irq_off = false;

	data->cfg.op_mode = SMI330_IDLE;

	return 0;
}

/* With no sensor selected, advertise the conservative two-sensor limit. */
static unsigned int smi330_watermark_frame_words(const unsigned long *mask)
{
	unsigned long scan = 0;
	unsigned int words = 0;

	if (mask)
		scan = READ_ONCE(*mask);
	if (scan & SMI330_SCAN_MASK_ACCEL)
		words += SMI330_FIFO_SENSOR_WORDS;
	if (scan & SMI330_SCAN_MASK_GYRO)
		words += SMI330_FIFO_SENSOR_WORDS;

	return words ? words : SMI330_FIFO_FRAME_LENGTH;
}

static int __smi330_hwfifo_set_watermark(struct iio_dev *indio_dev,
					 unsigned int val)
{
	struct smi330_data *data = iio_priv(indio_dev);
	unsigned int words =
		smi330_watermark_frame_words(indio_dev->active_scan_mask);
	unsigned int max_samples = SMI330_FIFO_MAX_WM / words;
	unsigned int batches, watermark;
	int ret;

	if (!val)
		return -EINVAL;
	/*
	 * IIO reports the buffer ready (poll) when it holds val samples. A
	 * watermark above the FIFO capacity is therefore split into equal
	 * batches, so that the buffer reaches val at an interrupt. A capped
	 * watermark would reach it only up to one batch later, beyond the
	 * requested latency. Round up, so that the batches add up to val.
	 */
	batches = (val - 1) / max_samples + 1;
	watermark = ((val - 1) / batches + 1) * words;
	ret = regmap_write(data->regmap, SMI330_FIFO_WATERMARK_REG, watermark);
	if (ret)
		return ret;

	data->watermark = watermark;
	data->watermark_frame_words = words;
	return 0;
}

static int smi330_hwfifo_set_watermark(struct iio_dev *indio_dev,
				       unsigned int val)
{
	int ret;
	struct smi330_data *data = iio_priv(indio_dev);

	mutex_lock(&data->lock);
	ret = __smi330_hwfifo_set_watermark(indio_dev, val);
	mutex_unlock(&data->lock);

	return ret;
}

/*
 * In data-ready mode, interrupt only on new data of the buffered sensors.
 * Otherwise a buffer with one sensor would also be triggered by the other
 * sensor's ODR and push repeated values. Applies to our own trigger only;
 * smi330_set_drdy_trigger_state() unmaps both when the trigger stops.
 */
static int smi330_map_buffer_drdy(struct iio_dev *indio_dev)
{
	struct smi330_data *data = iio_priv(indio_dev);
	int val = 0;

	if (!data->trig || indio_dev->trig != data->trig)
		return 0;

	if (smi330_scan_has(indio_dev, SMI330_SCAN_MASK_ACCEL))
		val |= FIELD_PREP(SMI330_INT_MAP2_ACC_DRDY_MASK,
				  data->cfg.data_irq);
	if (smi330_scan_has(indio_dev, SMI330_SCAN_MASK_GYRO))
		val |= FIELD_PREP(SMI330_INT_MAP2_GYR_DRDY_MASK,
				  data->cfg.data_irq);

	return regmap_update_bits(data->regmap, SMI330_INT_MAP2_REG,
				  SMI330_INT_MAP2_DRDY_MASK, val);
}

/* True if a sensor configuration produces samples */
static bool smi330_cfg_running(int cfg)
{
	switch (FIELD_GET(SMI330_CFG_MODE_MASK, cfg)) {
	case SMI330_MODE_LOW_POWER:
	case SMI330_MODE_NORMAL:
	case SMI330_MODE_HIGH_PERF:
		return true;
	default:
		return false;
	}
}

static int __smi330_buffer_preenable(struct iio_dev *indio_dev)
{
	int ret, acc_cfg, gyr_cfg, alt_conf;
	struct smi330_data *data = iio_priv(indio_dev);
	struct device *dev = regmap_get_device(data->regmap);

	/*
	 * Data is only valid with the user configuration: finish a pending
	 * restore after a self-calibration first, or fail while it still runs.
	 */
	ret = smi330_self_cal_recover(data);
	if (ret)
		return ret;

	/*
	 * Without a data interrupt there is no FIFO interrupt either: only a
	 * trigger, e.g. an hrtimer trigger, can deliver data.
	 */
	if (iio_device_get_current_mode(indio_dev) != INDIO_BUFFER_TRIGGERED &&
	    data->cfg.data_irq == SMI330_INT_DISABLED) {
		dev_err(dev,
			"A buffer needs a trigger without data interrupt\n");
		return -EINVAL;
	}

	/*
	 * When the accelerometer and gyroscope ODRs differ, the FIFO runs at
	 * the higher ODR and fills the other sensor with dummy frames (TCD
	 * 7.8.1), and in data-ready mode the slower sensor repeats stale
	 * values. A buffer with both sensors therefore needs equal ODRs.
	 * sampling_frequency cannot be written while the buffer is enabled,
	 * so the check holds until the buffer is disabled.
	 *
	 * A buffer with one sensor may use any ODR: the FIFO then stores only
	 * that sensor and only its data-ready interrupt is mapped.
	 */
	if (!smi330_scan_has(indio_dev, SMI330_SCAN_MASK_ACCEL) ||
	    !smi330_scan_has(indio_dev, SMI330_SCAN_MASK_GYRO))
		return 0;

	ret = smi330_get_sensor_config_reg(data, SMI330_ACCEL, &acc_cfg);
	if (ret)
		return ret;

	ret = smi330_get_sensor_config_reg(data, SMI330_GYRO, &gyr_cfg);
	if (ret)
		return ret;

	if (FIELD_GET(SMI330_CFG_ODR_MASK, acc_cfg) !=
	    FIELD_GET(SMI330_CFG_ODR_MASK, gyr_cfg)) {
		dev_err(dev, "Accelerometer and gyroscope ODR differ\n");
		return -EINVAL;
	}

	/*
	 * With auto-operation, the enabled sensors switch to their alternate
	 * configuration (TCD 7.13). Both sensors must then still deliver data
	 * at equal ODRs. The alternate configuration cannot be written while
	 * the buffer is enabled.
	 */
	ret = regmap_read(data->regmap, SMI330_ALT_CONF_REG, &alt_conf);
	if (ret)
		return ret;

	if (!(alt_conf & SMI330_ALT_CONF_EN_MASK))
		return 0;

	if (alt_conf & SMI330_ALT_CONF_ACC_EN_MASK) {
		ret = smi330_get_sensor_config_reg(data, SMI330_ALT_ACCEL,
						   &acc_cfg);
		if (ret)
			return ret;
	}

	if (alt_conf & SMI330_ALT_CONF_GYR_EN_MASK) {
		ret = smi330_get_sensor_config_reg(data, SMI330_ALT_GYRO,
						   &gyr_cfg);
		if (ret)
			return ret;
	}

	if (!smi330_cfg_running(acc_cfg) || !smi330_cfg_running(gyr_cfg) ||
	    FIELD_GET(SMI330_CFG_ODR_MASK, acc_cfg) !=
		    FIELD_GET(SMI330_CFG_ODR_MASK, gyr_cfg)) {
		dev_err(dev,
			"Both sensors need equal ODRs in the alternate configuration\n");
		return -EINVAL;
	}

	return 0;
}

static int smi330_buffer_preenable(struct iio_dev *indio_dev)
{
	int ret;
	struct smi330_data *data = iio_priv(indio_dev);

	mutex_lock(&data->lock);
	ret = __smi330_buffer_preenable(indio_dev);
	mutex_unlock(&data->lock);

	return ret;
}

static int __smi330_buffer_postenable(struct iio_dev *indio_dev)
{
	struct smi330_data *data = iio_priv(indio_dev);

	/* The active channels are packed, the timestamp follows aligned */
	data->ts_offset = round_up(bitmap_weight(indio_dev->active_scan_mask,
						 SMI330_SCAN_LEN),
				   sizeof(data->current_timestamp) /
					   sizeof(data->buf[0]));

	if (iio_device_get_current_mode(indio_dev) == INDIO_BUFFER_TRIGGERED)
		return smi330_map_buffer_drdy(indio_dev);

	if (data->cfg.data_irq != SMI330_INT_DISABLED)
		return smi330_hw_fifo_enable(indio_dev);

	return 0;
}

static int smi330_buffer_postenable(struct iio_dev *indio_dev)
{
	int ret;
	struct smi330_data *data = iio_priv(indio_dev);

	mutex_lock(&data->lock);
	ret = __smi330_buffer_postenable(indio_dev);
	mutex_unlock(&data->lock);

	return ret;
}

static int __smi330_buffer_predisable(struct iio_dev *indio_dev)
{
	struct smi330_data *data = iio_priv(indio_dev);

	if (iio_device_get_current_mode(indio_dev) == INDIO_BUFFER_TRIGGERED)
		return 0;

	if (data->cfg.data_irq != SMI330_INT_DISABLED)
		return smi330_hw_fifo_disable(indio_dev);

	return 0;
}

static int smi330_buffer_predisable(struct iio_dev *indio_dev)
{
	int ret;
	struct smi330_data *data = iio_priv(indio_dev);

	mutex_lock(&data->lock);
	ret = __smi330_buffer_predisable(indio_dev);
	mutex_unlock(&data->lock);

	return ret;
}

static int __smi330_set_drdy_trigger_state(struct iio_trigger *trig,
					   bool enable)
{
	int val;
	struct smi330_data *data = iio_trigger_get_drvdata(trig);

	if (enable)
		data->cfg.op_mode = SMI330_DATA_READY;
	else
		data->cfg.op_mode = SMI330_IDLE;

	val = FIELD_PREP(SMI330_INT_MAP2_ACC_DRDY_MASK,
			 enable ? data->cfg.data_irq : 0);
	val |= FIELD_PREP(SMI330_INT_MAP2_GYR_DRDY_MASK,
			  enable ? data->cfg.data_irq : 0);
	return regmap_update_bits(data->regmap, SMI330_INT_MAP2_REG,
				  SMI330_INT_MAP2_DRDY_MASK, val);
}

static int smi330_set_drdy_trigger_state(struct iio_trigger *trig, bool enable)
{
	int ret;
	struct smi330_data *data = iio_trigger_get_drvdata(trig);

	mutex_lock(&data->lock);
	ret = __smi330_set_drdy_trigger_state(trig, enable);
	mutex_unlock(&data->lock);

	return ret;
}

static ssize_t alt_status_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	int ret, status;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);

	mutex_lock(&data->lock);
	ret = regmap_read(data->regmap, SMI330_ALT_STATUS_REG, &status);
	mutex_unlock(&data->lock);
	if (ret)
		return ret;

	return snprintf(buf, PAGE_SIZE, "0x%x\n", status);
}

static ssize_t alt_acc_mode_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	int ret, mode;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);

	mutex_lock(&data->lock);
	ret = smi330_get_sensor_config(data, SMI330_ALT_ACCEL, SMI330_MODE,
				       &mode);
	mutex_unlock(&data->lock);
	if (ret)
		return ret;

	return snprintf(buf, PAGE_SIZE, "%d\n", mode);
}

static ssize_t alt_acc_avg_num_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	int ret, avg_num;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);

	mutex_lock(&data->lock);
	ret = smi330_get_sensor_config(data, SMI330_ALT_ACCEL, SMI330_AVG_NUM,
				       &avg_num);
	mutex_unlock(&data->lock);
	if (ret)
		return ret;

	return snprintf(buf, PAGE_SIZE, "%d\n", avg_num);
}

static ssize_t alt_acc_odr_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct smi330_data *data = iio_priv(dev_to_iio_dev(dev));
	int ret, val, val2;

	mutex_lock(&data->lock);
	ret = smi330_get_frequency(data, SMI330_ALT_ACCEL, &val, &val2);
	mutex_unlock(&data->lock);
	if (ret < 0)
		return ret;

	return sysfs_emit(buf, "%d.%06d\n", val, val2);
}

static ssize_t alt_gyr_mode_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	int ret, mode;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);

	mutex_lock(&data->lock);
	ret = smi330_get_sensor_config(data, SMI330_ALT_GYRO, SMI330_MODE,
				       &mode);
	mutex_unlock(&data->lock);
	if (ret)
		return ret;

	return snprintf(buf, PAGE_SIZE, "%d\n", mode);
}

static ssize_t alt_gyr_avg_num_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	int ret, avg_num;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);

	mutex_lock(&data->lock);
	ret = smi330_get_sensor_config(data, SMI330_ALT_GYRO, SMI330_AVG_NUM,
				       &avg_num);
	mutex_unlock(&data->lock);
	if (ret)
		return ret;

	return snprintf(buf, PAGE_SIZE, "%d\n", avg_num);
}

static ssize_t alt_gyr_odr_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct smi330_data *data = iio_priv(dev_to_iio_dev(dev));
	int ret, val, val2;

	mutex_lock(&data->lock);
	ret = smi330_get_frequency(data, SMI330_ALT_GYRO, &val, &val2);
	mutex_unlock(&data->lock);
	if (ret < 0)
		return ret;

	return sysfs_emit(buf, "%d.%06d\n", val, val2);
}

static ssize_t hwfifo_watermark_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct smi330_data *data = iio_priv(dev_to_iio_dev(dev));
	unsigned int samples = 0;

	mutex_lock(&data->lock);
	if (data->watermark_frame_words)
		samples = data->watermark / data->watermark_frame_words;
	mutex_unlock(&data->lock);

	return sysfs_emit(buf, "%u\n", samples);
}

static ssize_t hwfifo_watermark_min_show(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	return snprintf(buf, PAGE_SIZE, "%d\n", 1);
}

static ssize_t hwfifo_watermark_max_show(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	const unsigned long *mask;
	unsigned int words;

	/*
	 * This driver has one buffer. Its selected mask remains allocated
	 * while sysfs is accessible and cannot change during capture. Do not
	 * dereference active_scan_mask here: the IIO core frees it on disable.
	 */
	mask = indio_dev->buffer ? indio_dev->buffer->scan_mask : NULL;
	words = smi330_watermark_frame_words(mask);

	return sysfs_emit(buf, "%u\n",
			  (unsigned int)SMI330_FIFO_MAX_WM / words);
}

static ssize_t hwfifo_fill_level_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);
	int fill_level;

	mutex_lock(&data->lock);
	fill_level = smi330_get_fifo_length(data);
	mutex_unlock(&data->lock);

	return snprintf(buf, PAGE_SIZE, "%d\n", fill_level);
}

static ssize_t hwfifo_enabled_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);

	if (data->cfg.op_mode == SMI330_FIFO)
		return sprintf(buf, "1\n");
	else
		return sprintf(buf, "0\n");
}

static ssize_t smi330_diagnostic_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	struct smi330_data *data = iio_priv(dev_to_iio_dev(dev));
	int diagnostic = to_iio_dev_attr(attr)->address;
	const char *result;
	ssize_t ret;

	mutex_lock(&data->lock);
	if (!data->diagnostic_done[diagnostic])
		result = "not_run";
	else if (data->diagnostic_failed[diagnostic])
		result = "failed";
	else
		result = "passed";
	ret = sysfs_emit(buf, "%s\n", result);
	mutex_unlock(&data->lock);

	return ret;
}

static ssize_t smi330_diagnostic_store(struct device *dev,
				       struct device_attribute *attr,
				       const char *buf, size_t count)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);
	int diagnostic = to_iio_dev_attr(attr)->address;
	int ret;

	if (!sysfs_streq(buf, "1"))
		return -EINVAL;
	if (!iio_device_claim_direct(indio_dev))
		return -EBUSY;

	mutex_lock(&data->lock);
	if (diagnostic == SMI330_CAL_GYRO)
		ret = smi330_self_calibration(data, indio_dev);
	else
		ret = smi330_perform_self_test(data,
					       diagnostic == SMI330_TEST_ACCEL ?
							     SMI330_ACCEL :
							     SMI330_GYRO);
	/* Only a completed run replaces the result */
	if (ret >= 0) {
		data->diagnostic_failed[diagnostic] = ret == SMI330_DIAG_FAILED;
		data->diagnostic_done[diagnostic] = true;
	}
	mutex_unlock(&data->lock);
	iio_device_release_direct(indio_dev);

	return ret < 0 ? ret : count;
}

static ssize_t control_auto_op_mode_store(struct device *dev,
					  struct device_attribute *attr,
					  const char *buf, size_t count)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);
	u16 op_mode;

	ret = kstrtou16(buf, 10, &op_mode);
	if (ret)
		return ret;

	if (op_mode != SMI330_AUTO_OP_EN_ACC &&
	    op_mode != SMI330_AUTO_OP_EN_GYR &&
	    op_mode != SMI330_AUTO_OP_EN_ALL &&
	    op_mode != SMI330_AUTO_OP_DISABLE) {
		return -EINVAL;
	}

	/* The buffer check in preenable must keep holding */
	if (!iio_device_claim_direct(indio_dev))
		return -EBUSY;

	mutex_lock(&data->lock);
	ret = smi330_self_cal_recover(data);
	if (!ret)
		ret = smi330_config_auto_op_mode(data, op_mode);
	mutex_unlock(&data->lock);
	iio_device_release_direct(indio_dev);
	if (ret)
		return ret;

	return count;
}

static ssize_t config_user_overwrite_store(struct device *dev,
					   struct device_attribute *attr,
					   const char *buf, size_t count)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);
	u16 user_overwrite;
	unsigned int val;

	ret = kstrtou16(buf, 10, &user_overwrite);
	if (ret)
		return ret;

	if (user_overwrite != SMI330_AUTO_OP_RESET &&
	    user_overwrite != SMI330_AUTO_OP_SET) {
		return -EINVAL;
	}

	val = FIELD_PREP(SMI330_ALT_CONF_RST_CONF_EN_MASK, user_overwrite);

	mutex_lock(&data->lock);
	ret = smi330_self_cal_recover(data);
	if (!ret)
		ret = regmap_update_bits(data->regmap, SMI330_ALT_CONF_REG,
					 SMI330_ALT_CONF_RST_CONF_EN_MASK, val);
	mutex_unlock(&data->lock);
	if (ret)
		return ret;

	return count;
}

static ssize_t set_auto_op_mode_cond_store(struct device *dev,
					   struct device_attribute *attr,
					   const char *buf, size_t count)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);
	u16 option;

	ret = kstrtou16(buf, 10, &option);
	if (ret)
		return ret;

	mutex_lock(&data->lock);
	switch (option) {
	case SMI330_AUTO_OP_USER_A:
		ret = smi330_auto_op_cond(data, SMI330_AUTO_OP_CONFIG_USER,
					  A_NO_MOTION);
		break;

	case SMI330_AUTO_OP_USER_B:
		ret = smi330_auto_op_cond(data, SMI330_AUTO_OP_CONFIG_USER,
					  B_ANY_MOTION);
		break;

	case SMI330_AUTO_OP_USER_H:
		ret = smi330_auto_op_cond(data, SMI330_AUTO_OP_CONFIG_USER,
					  H_TILT_DETECTION);
		break;

	case SMI330_AUTO_OP_ALT_A:
		ret = smi330_auto_op_cond(data, SMI330_AUTO_OP_CONFIG_ALT,
					  A_NO_MOTION);
		break;

	case SMI330_AUTO_OP_ALT_B:
		ret = smi330_auto_op_cond(data, SMI330_AUTO_OP_CONFIG_ALT,
					  B_ANY_MOTION);
		break;

	case SMI330_AUTO_OP_ALT_H:
		ret = smi330_auto_op_cond(data, SMI330_AUTO_OP_CONFIG_ALT,
					  H_TILT_DETECTION);
		break;

	default:
		ret = -EINVAL;
		break;
	}
	mutex_unlock(&data->lock);

	if (ret)
		return ret;

	return count;
}

static ssize_t alt_acc_mode_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	int ret, reg_val;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);
	u16 mode;

	ret = kstrtou16(buf, 10, &mode);
	if (ret)
		return ret;

	ret = smi330_get_reg_value(&smi330_mode_attr, mode, 0, &reg_val);
	if (ret)
		return ret;

	/* The buffer check in preenable must keep holding */
	if (!iio_device_claim_direct(indio_dev))
		return -EBUSY;

	mutex_lock(&data->lock);
	ret = smi330_set_sensor_config(data, SMI330_ALT_ACCEL, SMI330_MODE,
				       reg_val, true);
	mutex_unlock(&data->lock);
	iio_device_release_direct(indio_dev);
	if (ret)
		return ret;

	return count;
}

static ssize_t alt_acc_avg_num_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);
	u16 avg_num;

	ret = kstrtou16(buf, 10, &avg_num);
	if (ret)
		return ret;

	mutex_lock(&data->lock);
	ret = smi330_set_sensor_config(data, SMI330_ALT_ACCEL, SMI330_AVG_NUM,
				       avg_num, false);
	mutex_unlock(&data->lock);
	if (ret)
		return ret;

	return count;
}

static ssize_t alt_acc_odr_store(struct device *dev,
				 struct device_attribute *attr, const char *buf,
				 size_t count)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);
	int ret, val, val2, odr;

	ret = iio_str_to_fixpoint(buf, 100000, &val, &val2);
	if (ret)
		return ret;
	ret = smi330_get_reg_value(&smi330_odr_attr, val, val2, &odr);
	if (ret)
		return ret;

	if (!iio_device_claim_direct(indio_dev))
		return -EBUSY;

	mutex_lock(&data->lock);
	ret = smi330_set_sensor_config(data, SMI330_ALT_ACCEL, SMI330_ODR, odr,
				       true);
	mutex_unlock(&data->lock);
	iio_device_release_direct(indio_dev);

	return ret ? ret : count;
}

static ssize_t alt_gyr_mode_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	int ret, reg_val;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);
	u16 mode;

	ret = kstrtou16(buf, 10, &mode);
	if (ret)
		return ret;

	ret = smi330_get_reg_value(&smi330_mode_alt_gyro_attr, mode, 0,
				   &reg_val);
	if (ret)
		return ret;

	/* The buffer check in preenable must keep holding */
	if (!iio_device_claim_direct(indio_dev))
		return -EBUSY;

	mutex_lock(&data->lock);
	ret = smi330_set_sensor_config(data, SMI330_ALT_GYRO, SMI330_MODE,
				       reg_val, true);
	mutex_unlock(&data->lock);
	iio_device_release_direct(indio_dev);
	if (ret)
		return ret;

	return count;
}

static ssize_t alt_gyr_avg_num_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);
	u16 avg_num;

	ret = kstrtou16(buf, 10, &avg_num);
	if (ret)
		return ret;

	mutex_lock(&data->lock);
	ret = smi330_set_sensor_config(data, SMI330_ALT_GYRO, SMI330_AVG_NUM,
				       avg_num, false);
	mutex_unlock(&data->lock);
	if (ret)
		return ret;

	return count;
}

static ssize_t alt_gyr_odr_store(struct device *dev,
				 struct device_attribute *attr, const char *buf,
				 size_t count)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);
	int ret, val, val2, odr;

	ret = iio_str_to_fixpoint(buf, 100000, &val, &val2);
	if (ret)
		return ret;
	ret = smi330_get_reg_value(&smi330_odr_attr, val, val2, &odr);
	if (ret)
		return ret;

	if (!iio_device_claim_direct(indio_dev))
		return -EBUSY;

	mutex_lock(&data->lock);
	ret = smi330_set_sensor_config(data, SMI330_ALT_GYRO, SMI330_ODR, odr,
				       true);
	mutex_unlock(&data->lock);
	iio_device_release_direct(indio_dev);

	return ret ? ret : count;
}

/* Driver state matching the power-on defaults of the device */
static void smi330_init_state(struct smi330_data *data)
{
	data->watermark = 0;
	data->watermark_frame_words = 0;
	memset(data->diagnostic_done, 0, sizeof(data->diagnostic_done));
	data->fifo_srcs = SMI330_FIFO_CONF_ACC_EN_MASK |
			  SMI330_FIFO_CONF_GYR_EN_MASK;
	data->last_timestamp = 0;
	data->fifo_count = 0;
	data->fifo_irq_off = false;
	data->cfg.op_mode = SMI330_IDLE;
	data->savestate.acc_pwr = SMI330_MODE_SUSPEND;
	data->savestate.gyr_pwr = SMI330_MODE_SUSPEND;
	data->savestate.acc_odr = SMI330_ODR_100_HZ;
	data->savestate.gyr_odr = SMI330_ODR_100_HZ;
	BUILD_BUG_ON(ARRAY_SIZE(smi330_ext_reg_default) !=
		     ARRAY_SIZE(smi330_ext_reg_savestate));
	memcpy(data->ext_cache, smi330_ext_reg_default,
	       sizeof(data->ext_cache));
	data->ext_restore_pending = false;
	/* A reset stops a self-calibration */
	data->sc_abort_pending = false;
}

/*
 * Reset the device to its power-on defaults. The reset also clears the
 * interrupt pin setup done at probe (IO_INT_CTRL reset value 0: outputs
 * disabled), which is restored so that interrupts keep working.
 */
static int smi330_soft_reset_restore(struct smi330_data *data)
{
	int ret, io_int_ctrl, int_conf;

	lockdep_assert_held(&data->lock);

	ret = regmap_read(data->regmap, SMI330_IO_INT_CTRL_REG, &io_int_ctrl);
	if (ret)
		return ret;

	ret = regmap_read(data->regmap, SMI330_INT_CONF_REG, &int_conf);
	if (ret)
		return ret;

	ret = smi330_soft_reset(data);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, SMI330_IO_INT_CTRL_REG, io_int_ctrl);
	if (ret)
		return ret;

	ret = regmap_write(data->regmap, SMI330_INT_CONF_REG, int_conf);
	if (ret)
		return ret;

	smi330_init_state(data);

	return smi330_dev_init(data);
}

static ssize_t soft_reset_store(struct device *dev,
				struct device_attribute *attr, const char *buf,
				size_t count)
{
	int ret;
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct smi330_data *data = iio_priv(indio_dev);

	/* The buffer state would no longer match the device */
	if (!iio_device_claim_direct(indio_dev))
		return -EBUSY;

	mutex_lock(&data->lock);
	ret = smi330_soft_reset_restore(data);
	mutex_unlock(&data->lock);

	iio_device_release_direct(indio_dev);

	return ret ? ret : count;
}

static int __smi330_read_event_config(struct iio_dev *indio_dev,
				      const struct iio_chan_spec *chan,
				      enum iio_event_type type,
				      enum iio_event_direction dir)
{
	int ret, cfg;
	struct smi330_data *data = iio_priv(indio_dev);

	ret = regmap_read(data->regmap, SMI330_FEATURE_IO0_REG, &cfg);
	if (ret)
		return ret;

	switch (type) {
	case IIO_EV_TYPE_ROC:
		if (dir == IIO_EV_DIR_RISING) {
			switch (chan->channel2) {
			case IIO_MOD_X:
				return FIELD_GET(SMI330_FEATURE_IO0_ANYMO_X_EN_MASK,
						 cfg);
			case IIO_MOD_Y:
				return FIELD_GET(SMI330_FEATURE_IO0_ANYMO_Y_EN_MASK,
						 cfg);
			case IIO_MOD_Z:
				return FIELD_GET(SMI330_FEATURE_IO0_ANYMO_Z_EN_MASK,
						 cfg);
			default:
				return 0;
			}
		}
		if (dir == IIO_EV_DIR_FALLING) {
			switch (chan->channel2) {
			case IIO_MOD_X:
				return FIELD_GET(SMI330_FEATURE_IO0_NOMO_X_EN_MASK,
						 cfg);
			case IIO_MOD_Y:
				return FIELD_GET(SMI330_FEATURE_IO0_NOMO_Y_EN_MASK,
						 cfg);
			case IIO_MOD_Z:
				return FIELD_GET(SMI330_FEATURE_IO0_NOMO_Z_EN_MASK,
						 cfg);
			default:
				return 0;
			}
		}
		return 0;
	case IIO_EV_TYPE_CHANGE:
		if (dir == IIO_EV_DIR_EITHER)
			return FIELD_GET(SMI330_FEATURE_IO0_TILT_EN_MASK, cfg);
		return 0;
	default:
		return 0;
	}
}

static int smi330_read_event_config(struct iio_dev *indio_dev,
				    const struct iio_chan_spec *chan,
				    enum iio_event_type type,
				    enum iio_event_direction dir)
{
	int ret;
	struct smi330_data *data = iio_priv(indio_dev);

	mutex_lock(&data->lock);
	ret = __smi330_read_event_config(indio_dev, chan, type, dir);
	mutex_unlock(&data->lock);

	return ret;
}

/*
 * The feature engine works on accelerometer data. In low power mode, any- and
 * no-motion need at least 12.5 Hz and tilt at least 50 Hz (TCD Table 34).
 * The configuration may still change after the event is enabled, so only warn.
 */
static void smi330_check_feature_accel(struct smi330_data *data, int en_mask)
{
	struct device *dev = regmap_get_device(data->regmap);
	enum smi330_odr min_odr = SMI330_ODR_12_5_HZ;
	unsigned int cfg, odr;

	if (regmap_read(data->regmap, SMI330_ACCEL_CFG_REG, &cfg))
		return;

	if (en_mask == SMI330_FEATURE_IO0_TILT_EN_MASK)
		min_odr = SMI330_ODR_50_HZ;

	odr = FIELD_GET(SMI330_CFG_ODR_MASK, cfg);
	switch (FIELD_GET(SMI330_CFG_MODE_MASK, cfg)) {
	case SMI330_MODE_SUSPEND:
		dev_warn(dev,
			 "Event enabled while the accelerometer is suspended\n");
		break;
	case SMI330_MODE_LOW_POWER:
		if (odr < min_odr)
			dev_warn(dev,
				 "Event enabled with an accelerometer ODR too low for low power mode\n");
		break;
	default:
		break;
	}
}

static int __smi330_write_event_config(struct iio_dev *indio_dev,
				       const struct iio_chan_spec *chan,
				       enum iio_event_type type,
				       enum iio_event_direction dir, int state)
{
	int ret, int_mask, int_val, en_mask, en_val;
	struct smi330_data *data = iio_priv(indio_dev);

	ret = smi330_sync_ext_regs(data);
	if (ret)
		return ret;

	switch (type) {
	case IIO_EV_TYPE_ROC:
		if (dir == IIO_EV_DIR_RISING) {
			switch (chan->channel2) {
			case IIO_MOD_X:
				en_mask = SMI330_FEATURE_IO0_ANYMO_X_EN_MASK;
				en_val = FIELD_PREP(en_mask, state);
				break;
			case IIO_MOD_Y:
				en_mask = SMI330_FEATURE_IO0_ANYMO_Y_EN_MASK;
				en_val = FIELD_PREP(en_mask, state);
				break;
			case IIO_MOD_Z:
				en_mask = SMI330_FEATURE_IO0_ANYMO_Z_EN_MASK;
				en_val = FIELD_PREP(en_mask, state);
				break;
			default:
				return -EINVAL;
			}
			int_mask = SMI330_INT_MAP1_ANYMO_MASK;
			int_val = FIELD_PREP(int_mask, data->cfg.feat_irq);
			break;
		} else if (dir == IIO_EV_DIR_FALLING) {
			switch (chan->channel2) {
			case IIO_MOD_X:
				en_mask = SMI330_FEATURE_IO0_NOMO_X_EN_MASK;
				en_val = FIELD_PREP(en_mask, state);
				break;
			case IIO_MOD_Y:
				en_mask = SMI330_FEATURE_IO0_NOMO_Y_EN_MASK;
				en_val = FIELD_PREP(en_mask, state);
				break;
			case IIO_MOD_Z:
				en_mask = SMI330_FEATURE_IO0_NOMO_Z_EN_MASK;
				en_val = FIELD_PREP(en_mask, state);
				break;
			default:
				return -EINVAL;
			}
			int_mask = SMI330_INT_MAP1_NOMO_MASK;
			int_val = FIELD_PREP(int_mask, data->cfg.feat_irq);
			break;
		}
		return -EINVAL;
	case IIO_EV_TYPE_CHANGE:
		if (dir == IIO_EV_DIR_EITHER) {
			en_mask = SMI330_FEATURE_IO0_TILT_EN_MASK;
			en_val = FIELD_PREP(en_mask, state);
			int_mask = SMI330_INT_MAP1_TILT_MASK;
			int_val = FIELD_PREP(int_mask, data->cfg.feat_irq);
			break;
		}
		return -EINVAL;
	default:
		return -EINVAL;
	}

	ret = smi330_enable_adv_feat(data, en_mask, en_val);
	if (ret)
		return ret;

	ret = regmap_update_bits(data->regmap, SMI330_INT_MAP1_REG, int_mask,
				 int_val);
	if (ret)
		return ret;

	if (state)
		smi330_check_feature_accel(data, en_mask);

	return 0;
}

static int smi330_write_event_config(struct iio_dev *indio_dev,
				     const struct iio_chan_spec *chan,
				     enum iio_event_type type,
				     enum iio_event_direction dir,
				     SMI330_EVENT_STATE state)
{
	int ret;
	struct smi330_data *data = iio_priv(indio_dev);

	mutex_lock(&data->lock);
	ret = __smi330_write_event_config(indio_dev, chan, type, dir, state);
	mutex_unlock(&data->lock);

	return ret;
}

static int smi330_get_event_reg_mask(enum iio_event_type type,
				     enum iio_event_direction dir,
				     enum iio_event_info info, int *reg,
				     int *mask)
{
	switch (type) {
	case IIO_EV_TYPE_ROC:
		if (dir == IIO_EV_DIR_RISING) {
			switch (info) {
			case IIO_EV_INFO_PERIOD:
				*reg = SMI330_ANYMO_3_EX_REG;
				*mask = SMI330_MOTION3_DURATION_MASK;
				return 0;
			case IIO_EV_INFO_VALUE:
				*reg = SMI330_ANYMO_1_EX_REG;
				*mask = SMI330_MOTION1_SLOPE_THRES_MASK;
				return 0;
			case IIO_EV_INFO_HYSTERESIS:
				*reg = SMI330_ANYMO_2_EX_REG;
				*mask = SMI330_MOTION2_HYSTERESIS_MASK;
				return 0;
			case IIO_EV_INFO_TIMEOUT:
				*reg = SMI330_ANYMO_3_EX_REG;
				*mask = SMI330_MOTION3_WAIT_TIME_MASK;
				return 0;
			default:
				return -EINVAL;
			}
		} else if (dir == IIO_EV_DIR_FALLING) {
			switch (info) {
			case IIO_EV_INFO_PERIOD:
				*reg = SMI330_NOMO_3_EX_REG;
				*mask = SMI330_MOTION3_DURATION_MASK;
				return 0;
			case IIO_EV_INFO_VALUE:
				*reg = SMI330_NOMO_1_EX_REG;
				*mask = SMI330_MOTION1_SLOPE_THRES_MASK;
				return 0;
			case IIO_EV_INFO_HYSTERESIS:
				*reg = SMI330_NOMO_2_EX_REG;
				*mask = SMI330_MOTION2_HYSTERESIS_MASK;
				return 0;
			case IIO_EV_INFO_TIMEOUT:
				*reg = SMI330_NOMO_3_EX_REG;
				*mask = SMI330_MOTION3_WAIT_TIME_MASK;
				return 0;
			default:
				return -EINVAL;
			}
		} else {
			return -EINVAL;
		}
	case IIO_EV_TYPE_CHANGE:
		if (dir == IIO_EV_DIR_EITHER) {
			switch (info) {
			case IIO_EV_INFO_VALUE:
				*reg = SMI330_TILT_1_EX_REG;
				*mask = SMI330_TILT1_MIN_ANGLE_MASK;
				return 0;
			case IIO_EV_INFO_PERIOD:
				*reg = SMI330_TILT_1_EX_REG;
				*mask = SMI330_TILT1_SEGMENT_SIZE_MASK;
				return 0;
			case IIO_EV_INFO_LOW_PASS_FILTER_3DB:
				*reg = SMI330_TILT_2_EX_REG;
				*mask = SMI330_TILT2_BETA_ACC_MEAN_MASK;
				return 0;
			default:
				return -EINVAL;
			}
		} else {
			return -EINVAL;
		}
	default:
		return -EINVAL;
	}

	return 0;
}

static int __smi330_read_event_value(struct iio_dev *indio_dev,
				     const struct iio_chan_spec *chan,
				     enum iio_event_type type,
				     enum iio_event_direction dir,
				     enum iio_event_info info, int *val,
				     int *val2)
{
	int ret, reg, mask, config;
	struct smi330_data *data = iio_priv(indio_dev);

	ret = smi330_get_event_reg_mask(type, dir, info, &reg, &mask);
	if (ret)
		return ret;

	ret = smi330_sync_ext_regs(data);
	if (ret)
		return ret;

	ret = smi330_get_regs_dma(reg, &config, data);
	if (ret)
		return ret;

	/* FIELD_GET is not possible with non-const mask */
	*val = ((config) & (mask)) >> (__builtin_ffs(mask) - 1);

	return IIO_VAL_INT;
}

static int smi330_read_event_value(struct iio_dev *indio_dev,
				   const struct iio_chan_spec *chan,
				   enum iio_event_type type,
				   enum iio_event_direction dir,
				   enum iio_event_info info, int *val,
				   int *val2)
{
	int ret;
	struct smi330_data *data = iio_priv(indio_dev);

	mutex_lock(&data->lock);
	ret = __smi330_read_event_value(indio_dev, chan, type, dir, info, val,
					val2);
	mutex_unlock(&data->lock);

	return ret;
}

static int __smi330_write_event_value(struct iio_dev *indio_dev,
				      const struct iio_chan_spec *chan,
				      enum iio_event_type type,
				      enum iio_event_direction dir,
				      enum iio_event_info info, int val,
				      int val2)
{
	int ret, reg, mask, config;
	struct smi330_data *data = iio_priv(indio_dev);

	ret = smi330_get_event_reg_mask(type, dir, info, &reg, &mask);
	if (ret)
		return ret;

	/* A value that does not fit the field would be truncated */
	if (val < 0 || val2 != 0 || val > field_get(mask, mask))
		return -EINVAL;

	ret = smi330_sync_ext_regs(data);
	if (ret)
		return ret;

	ret = smi330_get_regs_dma(reg, &config, data);
	if (ret)
		return ret;

	config = field_prep(mask, val) | (config & ~mask);

	return smi330_set_regs_dma(reg, config, data);
}

static int smi330_write_event_value(struct iio_dev *indio_dev,
				    const struct iio_chan_spec *chan,
				    enum iio_event_type type,
				    enum iio_event_direction dir,
				    enum iio_event_info info, int val, int val2)
{
	int ret;
	struct smi330_data *data = iio_priv(indio_dev);

	mutex_lock(&data->lock);
	ret = __smi330_write_event_value(indio_dev, chan, type, dir, info, val,
					 val2);
	mutex_unlock(&data->lock);

	return ret;
}

static void smi330_disable_irqs(struct smi330_data *data)
{
	if (data->data_irq_num >= 0)
		disable_irq(data->data_irq_num);
	if (data->feat_irq_num >= 0 && data->feat_irq_num != data->data_irq_num)
		disable_irq(data->feat_irq_num);
}

static void smi330_enable_irqs(struct smi330_data *data)
{
	if (data->data_irq_num >= 0)
		enable_irq(data->data_irq_num);
	if (data->feat_irq_num >= 0 && data->feat_irq_num != data->data_irq_num)
		enable_irq(data->feat_irq_num);
}

static int smi330_read_regs(struct smi330_data *data, const int *regs,
			    int *vals, int count)
{
	int i, ret;

	for (i = 0; i < count; i++) {
		ret = regmap_read(data->regmap, regs[i], &vals[i]);
		if (ret)
			return ret;
	}

	return 0;
}

static int smi330_write_regs(struct smi330_data *data, const int *regs,
			     const int *vals, int count)
{
	int i, ret;

	for (i = 0; i < count; i++) {
		ret = regmap_write(data->regmap, regs[i], vals[i]);
		if (ret)
			return ret;
	}

	return 0;
}

/* The feature engine registers are kept in data->ext_cache */
static int smi330_save_registers(struct smi330_data *data)
{
	struct smi330_regs_pm *pm = &data->pm_state;
	int ret;

	ret = smi330_read_regs(data, smi330_reg_savestate, pm->reg_settings,
			       ARRAY_SIZE(smi330_reg_savestate));
	if (ret)
		return ret;

	return smi330_read_regs(data, smi330_feat_savestate, pm->feat_settings,
				ARRAY_SIZE(smi330_feat_savestate));
}

/* Restore the context saved by smi330_save_registers() after a reset */
static int smi330_restore_registers(struct smi330_data *data)
{
	struct smi330_regs_pm *pm = &data->pm_state;
	int ret, i;

	ret = smi330_write_regs(data, smi330_reg_savestate, pm->reg_settings,
				ARRAY_SIZE(smi330_reg_savestate));
	if (ret)
		return ret;

	ret = smi330_write_regs(data, smi330_cfg_savestate, pm->cfg_settings,
				ARRAY_SIZE(smi330_cfg_savestate));
	if (ret)
		return ret;

	/*
	 * Never run the features with settings other than the user's: if
	 * they cannot be written now, keep the features disabled and write
	 * the settings before they are used again.
	 */
	ret = smi330_restore_ext_regs(data);
	data->ext_restore_pending = ret != 0;
	if (ret) {
		dev_warn(regmap_get_device(data->regmap),
			 "feature settings not restored (%d), features disabled\n",
			 ret);
		for (i = 0; i < ARRAY_SIZE(smi330_feat_savestate); i++)
			if (smi330_feat_savestate[i] == SMI330_FEATURE_IO0_REG)
				pm->feat_settings[i] = 0;
	}

	ret = smi330_write_regs(data, smi330_feat_savestate, pm->feat_settings,
				ARRAY_SIZE(smi330_feat_savestate));
	if (ret)
		return ret;

	/* Sync feature engine config after restoring FEATURE_IO0 */
	return regmap_write(data->regmap, SMI330_FEATURE_IO_STATUS_REG,
			    FIELD_PREP(SMI330_FEATURE_IO_STATUS_MASK, 1));
}

/*
 * @power_lost: set when the device will lose power across the sleep state
 * (suspend-to-mem or, always, hibernation/suspend-to-disk). In that case the
 * full register context must be saved so it can be restored on resume.
 */
static int __smi330_suspend(struct device *dev, bool power_lost)
{
	int ret, acc_cfg, avg, mask, val;
	struct iio_dev *indio_dev = dev_get_drvdata(dev);
	struct smi330_data *data = iio_priv(indio_dev);

	dev_info(&indio_dev->dev, "Suspending device\n");

	ret = iio_device_suspend_triggering(indio_dev);
	if (ret)
		return ret;

	smi330_disable_irqs(data);
	cancel_delayed_work_sync(&data->fifo_work);
	mutex_lock(&data->lock);

	/* Save the configuration from before a self-calibration */
	ret = smi330_self_cal_recover(data);
	if (ret)
		goto err_enable_irqs;

	/* Restored on resume, or right away if suspending fails */
	ret = smi330_read_regs(data, smi330_cfg_savestate,
			       data->pm_state.cfg_settings,
			       ARRAY_SIZE(smi330_cfg_savestate));
	if (ret)
		goto err_enable_irqs;

	if (power_lost) {
		ret = smi330_save_registers(data);
		if (ret)
			goto err_enable_irqs;
	}

	ret = smi330_set_sensor_config(data, SMI330_GYRO, SMI330_MODE,
				       SMI330_MODE_SUSPEND, true);
	if (ret)
		goto err_restore_cfg;

	ret = smi330_set_sensor_config(data, SMI330_ALT_ACCEL, SMI330_MODE,
				       SMI330_MODE_SUSPEND, true);
	if (ret)
		goto err_restore_cfg;

	ret = smi330_set_sensor_config(data, SMI330_ALT_GYRO, SMI330_MODE,
				       SMI330_MODE_SUSPEND, true);
	if (ret)
		goto err_restore_cfg;

	if (device_may_wakeup(&indio_dev->dev)) {
		/*
		 * Keep the accelerometer in low power mode at 100 Hz for the
		 * wake-up features, in one write. Low power mode at 100 Hz
		 * allows at most 32 averaged samples (TCD 7.4, table 28).
		 */
		ret = smi330_get_sensor_config_reg(data, SMI330_ACCEL,
						   &acc_cfg);
		if (ret)
			goto err_restore_cfg;

		avg = min_t(int, FIELD_GET(SMI330_CFG_AVG_NUM_MASK, acc_cfg),
			    SMI330_AVG_NUM_32);
		mask = SMI330_CFG_MODE_MASK | SMI330_CFG_ODR_MASK |
		       SMI330_CFG_AVG_NUM_MASK;
		val = FIELD_PREP(SMI330_CFG_MODE_MASK, SMI330_MODE_LOW_POWER) |
		      FIELD_PREP(SMI330_CFG_ODR_MASK, SMI330_ODR_100_HZ) |
		      FIELD_PREP(SMI330_CFG_AVG_NUM_MASK, avg);
		ret = smi330_set_sensor_config_reg(data, SMI330_ACCEL, mask,
						   val);
		if (ret)
			goto err_restore_cfg;

		/*
		 * The auto-operation mode change stays enabled and may switch
		 * to the alternative configuration (TCD 7.13): keep the
		 * accelerometer running there too.
		 */
		ret = smi330_set_sensor_config_reg(data, SMI330_ALT_ACCEL, mask,
						   val);
		if (ret)
			goto err_restore_cfg;

		/*
		 * Arming the interrupt as a wake source is best effort: some
		 * irqchips (e.g. bcm2835 GPIO) do not implement irq_set_wake
		 * and return -ENXIO. That only means the device cannot wake the
		 * system; it must not abort the whole suspend.
		 */
		ret = enable_irq_wake(data->feat_irq_num);
		data->irq_wake_enabled = !ret;
		if (ret)
			dev_warn(&indio_dev->dev,
				 "could not enable irq wake (%d), suspending without wakeup\n",
				 ret);
	} else {
		ret = smi330_set_sensor_config(data, SMI330_ACCEL, SMI330_MODE,
					       SMI330_MODE_SUSPEND, true);
		if (ret)
			goto err_restore_cfg;
	}

	mutex_unlock(&data->lock);
	return 0;

err_restore_cfg:
	/* Best effort: back to the configuration before the suspend attempt */
	smi330_write_regs(data, smi330_cfg_savestate,
			  data->pm_state.cfg_settings,
			  ARRAY_SIZE(smi330_cfg_savestate));
err_enable_irqs:
	mutex_unlock(&data->lock);
	smi330_fifo_retry(data);
	smi330_enable_irqs(data);
	iio_device_resume_triggering(indio_dev);
	return ret;
}

/* @power_lost: mirror of __smi330_suspend(), see its documentation. */
static int __smi330_resume(struct device *dev, bool power_lost)
{
	int i, ret;
	struct iio_dev *indio_dev = dev_get_drvdata(dev);
	struct smi330_data *data = iio_priv(indio_dev);

	dev_info(&indio_dev->dev, "Resuming device\n");

	/*
	 * Only disarm what suspend armed: disabling an interrupt that is not
	 * a wake source triggers an "Unbalanced IRQ wake disable" warning.
	 */
	if (data->irq_wake_enabled) {
		data->irq_wake_enabled = false;
		ret = disable_irq_wake(data->feat_irq_num);
		if (ret)
			dev_warn(&indio_dev->dev,
				 "could not disable irq wake (%d)\n", ret);
	}

	mutex_lock(&data->lock);

	if (power_lost) {
		/* After a possible power-on reset */
		smi330_dummy_read(data);

		ret = smi330_soft_reset(data);
		if (ret)
			goto enable_irqs;

		ret = smi330_restore_registers(data);
		if (ret)
			goto enable_irqs;
	} else {
		/* Complete configurations, including averaging and ranges */
		ret = smi330_write_regs(data, smi330_cfg_savestate,
					data->pm_state.cfg_settings,
					ARRAY_SIZE(smi330_cfg_savestate));
		if (ret)
			goto enable_irqs;
	}

	/*
	 * The sensors restart with the restored configuration: their data is
	 * invalid until the start-up time has passed (TCD 7.3), and the FIFO
	 * holds dummy frames meanwhile (TCD 7.8.1). Wait before the FIFO is
	 * flushed and the interrupts are enabled again.
	 */
	for (i = 0; i < ARRAY_SIZE(smi330_cfg_savestate); i++) {
		if (smi330_cfg_running(data->pm_state.cfg_settings[i])) {
			fsleep(SMI330_POWER_ON_DELAY);
			break;
		}
	}

	if (data->cfg.op_mode == SMI330_FIFO) {
		data->last_timestamp = 0;
		ret = regmap_write(data->regmap, SMI330_FIFO_CTRL_REG,
				   SMI330_FIFO_CTRL_FLUSH_MASK);
		if (ret)
			goto enable_irqs;
	}

enable_irqs:
	mutex_unlock(&data->lock);
	/* The suspend cancelled the work that delivers held FIFO frames */
	smi330_fifo_retry(data);
	smi330_enable_irqs(data);
	iio_device_resume_triggering(indio_dev);
	return ret;
}

/*
 * System suspend (suspend-to-idle/standby/mem). Only suspend-to-mem powers the
 * device off, which is what pm_suspend_target_state reflects. This variable is
 * NOT set on the hibernation path (it stays PM_SUSPEND_ON), so it must never be
 * used to decide save/restore for suspend-to-disk - see smi330_freeze()/
 * smi330_restore() below.
 */
static int __maybe_unused smi330_suspend(struct device *dev)
{
	return __smi330_suspend(dev, pm_suspend_target_state >= PM_SUSPEND_MEM);
}

static int __maybe_unused smi330_resume(struct device *dev)
{
	return __smi330_resume(dev, pm_suspend_target_state >= PM_SUSPEND_MEM);
}

/*
 * Hibernation (suspend-to-disk) always powers the device off completely, so the
 * full register context must always be saved on freeze/poweroff and restored
 * (after a soft reset) on thaw/restore, regardless of pm_suspend_target_state.
 */
static int __maybe_unused smi330_freeze(struct device *dev)
{
	return __smi330_suspend(dev, true);
}

static int __maybe_unused smi330_restore(struct device *dev)
{
	return __smi330_resume(dev, true);
}

const struct dev_pm_ops smi330_pm_ops = {
	.suspend = smi330_suspend,
	.resume = smi330_resume,
	.freeze = smi330_freeze,
	.thaw = smi330_restore,
	.poweroff = smi330_freeze,
	.restore = smi330_restore,
};
EXPORT_SYMBOL_NS_GPL(smi330_pm_ops, SMI330_NS);

static IIO_DEVICE_ATTR_WO(control_auto_op_mode, 0);
static IIO_DEVICE_ATTR_WO(set_auto_op_mode_cond, 0);
static IIO_DEVICE_ATTR_WO(config_user_overwrite, 0);
static IIO_DEVICE_ATTR_RW(alt_acc_mode, 0);
static IIO_DEVICE_ATTR_RW(alt_acc_avg_num, 0);
static IIO_DEVICE_ATTR_RW(alt_acc_odr, 0);
static IIO_DEVICE_ATTR_RW(alt_gyr_mode, 0);
static IIO_DEVICE_ATTR_RW(alt_gyr_avg_num, 0);
static IIO_DEVICE_ATTR_RW(alt_gyr_odr, 0);
static IIO_DEVICE_ATTR_RO(alt_status, 0);

static struct attribute *smi330_event_attributes[] = {
	&iio_dev_attr_control_auto_op_mode.dev_attr.attr,
	&iio_dev_attr_set_auto_op_mode_cond.dev_attr.attr,
	&iio_dev_attr_config_user_overwrite.dev_attr.attr,
	&iio_dev_attr_alt_acc_mode.dev_attr.attr,
	&iio_dev_attr_alt_acc_avg_num.dev_attr.attr,
	&iio_dev_attr_alt_acc_odr.dev_attr.attr,
	&iio_dev_attr_alt_gyr_mode.dev_attr.attr,
	&iio_dev_attr_alt_gyr_avg_num.dev_attr.attr,
	&iio_dev_attr_alt_gyr_odr.dev_attr.attr,
	&iio_dev_attr_alt_status.dev_attr.attr,
	NULL,
};

static const struct attribute_group smi330_event_attribute_group = {
	.attrs = smi330_event_attributes,
};

static IIO_DEVICE_ATTR(self_test_acc, 0644, smi330_diagnostic_show,
		       smi330_diagnostic_store, SMI330_TEST_ACCEL);
static IIO_DEVICE_ATTR(self_test_gyro, 0644, smi330_diagnostic_show,
		       smi330_diagnostic_store, SMI330_TEST_GYRO);
static IIO_DEVICE_ATTR(self_cal, 0644, smi330_diagnostic_show,
		       smi330_diagnostic_store, SMI330_CAL_GYRO);
static IIO_DEVICE_ATTR_WO(soft_reset, 0);

static struct attribute *smi330_dev_attributes[] = {
	&iio_dev_attr_self_test_acc.dev_attr.attr,
	&iio_dev_attr_self_test_gyro.dev_attr.attr,
	&iio_dev_attr_self_cal.dev_attr.attr,
	&iio_dev_attr_soft_reset.dev_attr.attr,
	NULL,
};

static const struct attribute_group smi330_dev_attribute_group = {
	.attrs = smi330_dev_attributes,
};

static IIO_DEVICE_ATTR_RO(hwfifo_watermark_min, 0);
static IIO_DEVICE_ATTR_RO(hwfifo_watermark_max, 0);
static IIO_DEVICE_ATTR_RO(hwfifo_watermark, 0);
static IIO_DEVICE_ATTR_RO(hwfifo_enabled, 0);
static IIO_DEVICE_ATTR_RO(hwfifo_fill_level, 0);

#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 2, 0)
static const struct attribute *smi330_fifo_attributes[] = {
	&iio_dev_attr_hwfifo_watermark_min.dev_attr.attr,
	&iio_dev_attr_hwfifo_watermark_max.dev_attr.attr,
	&iio_dev_attr_hwfifo_watermark.dev_attr.attr,
	&iio_dev_attr_hwfifo_enabled.dev_attr.attr,
	&iio_dev_attr_hwfifo_fill_level.dev_attr.attr,
	NULL,
};
#else
static const struct iio_dev_attr *smi330_fifo_attributes[] = {
	&iio_dev_attr_hwfifo_watermark_min, &iio_dev_attr_hwfifo_watermark_max,
	&iio_dev_attr_hwfifo_watermark,	    &iio_dev_attr_hwfifo_enabled,
	&iio_dev_attr_hwfifo_fill_level,    NULL,
};
#endif

static const struct iio_buffer_setup_ops smi330_buffer_ops = {
	.preenable = smi330_buffer_preenable,
	.postenable = smi330_buffer_postenable,
	.predisable = smi330_buffer_predisable,
};

static const struct iio_trigger_ops smi330_trigger_ops = {
	.set_trigger_state = &smi330_set_drdy_trigger_state,
};

static struct iio_info smi330_info = {
	.attrs = &smi330_dev_attribute_group,
	.read_event_config = smi330_read_event_config,
	.read_event_value = smi330_read_event_value,
	.write_event_config = smi330_write_event_config,
	.write_event_value = smi330_write_event_value,
	.read_avail = smi330_read_avail,
	.read_raw = smi330_read_raw,
	.write_raw = smi330_write_raw,
	.write_raw_get_fmt = smi330_write_raw_get_fmt,
	.hwfifo_set_watermark = smi330_hwfifo_set_watermark,
	.hwfifo_flush_to_buffer = smi330_hwfifo_flush_to_buffer,
};

static int smi330_dev_init(struct smi330_data *data)
{
	int ret, chip_id, val;
	struct device *dev = regmap_get_device(data->regmap);

	ret = regmap_read(data->regmap, SMI330_CHIP_ID_REG, &chip_id);
	if (ret)
		return ret;

	chip_id = FIELD_GET(SMI330_CHIP_ID_MASK, chip_id);
	if (chip_id != SMI330_CHIP_ID)
		dev_info(dev, "Unknown chip id: 0x%04x\n", chip_id);

	ret = regmap_read(data->regmap, SMI330_ERR_REG, &val);
	if (ret || FIELD_GET(SMI330_ERR_FATAL_MASK, val))
		return -ENODEV;

	ret = regmap_read(data->regmap, SMI330_STATUS_REG, &val);
	if (ret || FIELD_GET(SMI330_STATUS_POR_MASK, val) == 0)
		return -ENODEV;

	return smi330_set_sensor_config(data, SMI330_GYRO, SMI330_RANGE,
					SMI330_GYRO_RANGE_125, true);
}

static void smi330_cancel_fifo_work(void *arg)
{
	struct smi330_data *data = arg;

	cancel_delayed_work_sync(&data->fifo_work);
}

int smi330_core_probe(struct device *dev, struct regmap *regmap)
{
	int ret;
	struct iio_dev *indio_dev;
	struct smi330_data *data;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	dev_set_drvdata(dev, indio_dev);
	data->indio_dev = indio_dev;
	data->regmap = regmap;
	mutex_init(&data->lock);
	INIT_DELAYED_WORK(&data->fifo_work, smi330_fifo_work);
	/*
	 * Runs after the interrupts are freed and the IIO device is
	 * unregistered: neither an interrupt nor a read can arm the work then.
	 */
	ret = devm_add_action_or_reset(dev, smi330_cancel_fifo_work, data);
	if (ret)
		return ret;

	if (IS_ENABLED(CONFIG_SMI330_IRQ_DATA_INT1))
		data->cfg.data_irq = SMI330_INT_1;
	else if (IS_ENABLED(CONFIG_SMI330_IRQ_DATA_INT2))
		data->cfg.data_irq = SMI330_INT_2;
	else
		data->cfg.data_irq = SMI330_INT_DISABLED;

	if (IS_ENABLED(CONFIG_SMI330_IRQ_ADV_FEAT_INT1))
		data->cfg.feat_irq = SMI330_INT_1;
	else if (IS_ENABLED(CONFIG_SMI330_IRQ_ADV_FEAT_INT2))
		data->cfg.feat_irq = SMI330_INT_2;
	else
		data->cfg.feat_irq = SMI330_INT_DISABLED;

	/* After a possible power-on reset */
	smi330_dummy_read(data);

	ret = smi330_soft_reset(data);
	if (ret)
		return dev_err_probe(dev, ret, "Soft reset failed\n");

	indio_dev->channels = smi330_channels;
	indio_dev->num_channels = ARRAY_SIZE(smi330_channels);
	indio_dev->available_scan_masks = smi330_avail_scan_masks;
	indio_dev->name = "smi330";
	indio_dev->modes = INDIO_DIRECT_MODE | INDIO_BUFFER_SOFTWARE;
	indio_dev->info = &smi330_info;

	/*
	 * Emit timestamps in the boot-time domain so they match Android's
	 * elapsedRealtimeNano() expected by the sensor HAL, and so all Bosch
	 * IIO devices share one common clock (required for accel/gyro fusion).
	 */
	iio_device_set_clock(indio_dev, CLOCK_BOOTTIME);

	data->data_irq_num = -1;
	data->feat_irq_num = -1;
	data->int_latch = -1;
	smi330_init_state(data);

	ret = smi330_dev_init(data);
	if (ret)
		return dev_err_probe(dev, ret, "Init failed\n");

	/* The feature interrupt does not depend on the data interrupt */
	if (data->cfg.data_irq != SMI330_INT_DISABLED ||
	    data->cfg.feat_irq != SMI330_INT_DISABLED) {
		/* IRQ threads may run as soon as the first IRQ is requested */
		mutex_lock(&data->lock);
		ret = smi330_register_irq(dev, indio_dev);
		mutex_unlock(&data->lock);
		if (ret)
			return dev_err_probe(
				dev, ret,
				"Register IRQ failed - check Kconfig and devicetree\n");
	}

	if (data->cfg.data_irq != SMI330_INT_DISABLED) {
		data->trig = devm_iio_trigger_alloc(dev, "%s-trigger",
						    indio_dev->name);
		if (!data->trig)
			return -ENOMEM;

		data->trig->ops = &smi330_trigger_ops;
		iio_trigger_set_drvdata(data->trig, data);

		ret = devm_iio_trigger_register(dev, data->trig);
		if (ret)
			return dev_err_probe(dev, ret,
					     "IIO register trigger failed\n");

		/* 
		 * Set default operation mode to data ready, 
		 * remove the trigger if you want to use HW fifo. 
		 */
		indio_dev->trig = iio_trigger_get(data->trig);
	}

#if LINUX_VERSION_CODE < KERNEL_VERSION(5, 16, 0)
	ret = devm_iio_triggered_buffer_setup_ext(dev, indio_dev,
						  iio_pollfunc_store_time,
						  smi330_trigger_handler,
						  &smi330_buffer_ops,
						  smi330_fifo_attributes);
#else
	ret = devm_iio_triggered_buffer_setup_ext(dev, indio_dev,
						  iio_pollfunc_store_time,
						  smi330_trigger_handler,
						  IIO_BUFFER_DIRECTION_IN,
						  &smi330_buffer_ops,
						  smi330_fifo_attributes);
#endif
	if (ret)
		return dev_err_probe(dev, ret, "IIO buffer setup failed\n");

	if (data->cfg.feat_irq != SMI330_INT_DISABLED) {
		smi330_info.event_attrs = &smi330_event_attribute_group;

		if (device_property_read_bool(dev, "wakeup-source")) {
			ret = device_init_wakeup(&indio_dev->dev, true);
			if (ret)
				return dev_err_probe(dev, ret,
						     "Wakeup init failed\n");
		}
	}

	ret = devm_iio_device_register(dev, indio_dev);
	if (ret)
		return dev_err_probe(dev, ret, "Register IIO device failed\n");

	return 0;
}
EXPORT_SYMBOL_NS_GPL(smi330_core_probe, SMI330_NS);

MODULE_AUTHOR("Roman Huber <roman.huber@de.bosch.com>");
MODULE_AUTHOR("Stefan Gutmann <stefan.gutmann@de.bosch.com>");
MODULE_DESCRIPTION("Bosch SMI330 driver");
MODULE_LICENSE("Dual BSD/GPL");
