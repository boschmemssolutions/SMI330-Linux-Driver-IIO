/* SPDX-License-Identifier: BSD-3-Clause OR GPL-2.0 */
/*
 * Parts of this file are created by GenAI by using GitHub Copilot.
 *
 * This file is provided under a dual BSD/GPLv2 license.  When using or
 * redistributing this file, you may do so under either license.
 *
 * Copyright (c) 2024,2026 Robert Bosch GmbH. All rights reserved.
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
#ifndef _SMI330_H
#define _SMI330_H

#include <linux/iio/iio.h>
#include <linux/version.h>

/*
 * Symbol namespaces are given as strings since 6.13. Older kernels take a
 * bare identifier, which MODULE_IMPORT_NS() of 5.15 stringifies without
 * expanding macros.
 */
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 13, 0)
#define SMI330_NS IIO_SMI330
#define SMI330_IMPORT_NS MODULE_IMPORT_NS(IIO_SMI330)
#else
#define SMI330_NS "IIO_SMI330"
#define SMI330_IMPORT_NS MODULE_IMPORT_NS(SMI330_NS)
#endif

#define SMI330_FIFO_SIZE 2048

/*
 * Interface idle time (TCD 6.2, 6.3): 2 us after any access in any mode,
 * 450 us after a write in suspend mode. Low power mode is not specified
 * for writes and treated like suspend mode.
 */
#define SMI330_IDLE_TIME_US 2
#define SMI330_IDLE_TIME_SUSPEND_US 450

/*
 * Sensor configurations written so far, to tell the power mode of the
 * device. All zero is the state after a reset: both sensors suspended.
 */
struct smi330_write_timing {
	u16 acc_cfg;
	u16 gyr_cfg;
	u16 alt_acc_cfg;
	u16 alt_gyr_cfg;
	u16 alt_conf;
};

enum {
	SMI330_SCAN_ACCEL_X,
	SMI330_SCAN_ACCEL_Y,
	SMI330_SCAN_ACCEL_Z,
	SMI330_SCAN_GYRO_X,
	SMI330_SCAN_GYRO_Y,
	SMI330_SCAN_GYRO_Z,
	SMI330_SCAN_TIMESTAMP,
	SMI330_SCAN_LEN = SMI330_SCAN_TIMESTAMP,
};

extern const struct regmap_config smi330_regmap_config;
extern const struct dev_pm_ops smi330_pm_ops;

int smi330_core_probe(struct device *dev, struct regmap *regmap);
unsigned int smi330_post_write_delay_us(struct smi330_write_timing *timing,
					const void *data, size_t count);

#endif /* _SMI330_H */
