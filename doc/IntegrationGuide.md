# SMI330 Linux IIO Driver – Integration Guide

## Table of Contents

1. [Scope of Release](#1-scope-of-release)
   - 1.1 [Driver Source Files](#11-driver-source-files)
   - 1.2 [Documentation Files](#12-documentation-files)

2. [Device Tree Integration](#2-device-tree-integration)
    - 2.1 [Device Tree Binding Properties](#21-device-tree-binding-properties)
    - 2.2 [I2C Integration Example](#22-i2c-integration-example)
    - 2.3 [SPI Integration Example](#23-spi-integration-example)
    - 2.4 [Interrupt Configuration Guidelines](#24-interrupt-configuration-guidelines)
    - 2.5 [Alternative I2C Addresses](#25-alternative-i2c-addresses)

3. [In-Tree Integration](#3-in-tree-integration)
    - 3.1 [Prerequisites](#31-prerequisites)
    - 3.2 [Integration](#32-integration)

4. [Runtime Interface & Operation](#4-runtime-interface--operation)
    - 4.1 [Basic Sensor Channels](#41-basic-sensor-channels)
    - 4.2 [Sensor Configuration](#42-sensor-configuration)
    - 4.3 [Buffer and Streaming Operations](#43-buffer-and-streaming-operations)
    - 4.4 [Advanced Features (interrupt required)](#44-advanced-features-interrupt-required)

5. [Verification & Testing](#5-verification--testing)
    - 5.1 [Driver Loading Verification](#51-driver-loading-verification)
    - 5.2 [Functional Testing](#52-functional-testing)
    - 5.3 [Troubleshooting Common Issues](#53-troubleshooting-common-issues-quick-hints)

6. [Known Limitations](#6-known-limitations)

7. [Documentation & Support Resources](#7-documentation--support-resources)
     - 7.1 [Technical Documentation](#71-technical-documentation)
     - 7.2 [Related Driver Projects](#72-related-driver-projects)

---
## 1. Scope of Release

Includes the driver sources, the license files and this documentation required to add SMI330 to a Linux kernel build.

### 1.1 Driver Source Files
* **Core:** `drivers/iio/imu/smi330/smi330_core.c` – IIO device logic (channels, FIFO, events, power)
* **I2C bus:** `drivers/iio/imu/smi330/smi330_i2c.c` – Regmap I2C transport
* **SPI bus:** `drivers/iio/imu/smi330/smi330_spi.c` – Regmap SPI transport  
* **Header:** `drivers/iio/imu/smi330/smi330.h` – Shared declarations (scan indices, FIFO size, regmap config, PM ops, probe)
* **Kconfig:** `drivers/iio/imu/smi330/Kconfig` – Config + interrupt mapping
* **Makefile:** `drivers/iio/imu/smi330/Makefile` – Build wiring

### 1.2 Documentation Files
* **README:** `README.md` – Overview and quick integration steps
* **Integration Guide:** `doc/IntegrationGuide.md` – This document (device tree properties in section 2, sysfs interface in section 4)
* **Licenses:** `drivers/iio/imu/smi330/LICENSE.md`, `LICENSE-BSD`, `LICENSE-GPL` and `DISCLAIMER.txt`

---
## 2. Device Tree Integration

Device Tree configuration is essential for hardware detection, bus configuration, and interrupt setup. The SMI330 driver follows standard Linux device tree conventions.

### 2.1 Device Tree Binding Properties
**Required:** `compatible = "bosch,smi330"`, `reg = <addr>` (I2C 0x68/0x69, or SPI CS)

**Bus:** SPI: `spi-max-frequency`; I2C: normal bus props.

**Optional:** `interrupts`, `interrupt-names`, `vdd-supply`, `vddio-supply`, `drive-open-drain`, `wakeup-source`.

`wakeup-source` takes effect only when the advanced features interrupt is mapped to INT1 or INT2 in Kconfig.

The driver does not enable or disable regulators. The platform must keep both supplies powered while the device is in use, including when it is expected to wake the system.

### 2.2 I2C Integration Example

```dts
&i2c1 {
    status = "okay";
    clock-frequency = <400000>;

    smi330: imu@68 {
        compatible = "bosch,smi330";
        reg = <0x68>;  /* 0x69 if SDO pin is high */
        
        /* Power supplies */
        vdd-supply = <&vdd_3v3>;
        vddio-supply = <&vdd_3v3>;
        
        /* Interrupt configuration */
        interrupt-parent = <&gpio>;
        interrupts = <26 IRQ_TYPE_EDGE_RISING>,    /* INT1 */
                     <20 IRQ_TYPE_EDGE_RISING>;    /* INT2 */
        interrupt-names = "INT1", "INT2";
        
        /* Optional features */
        wakeup-source;          /* Enable wake-up capability */
        drive-open-drain;       /* Use open-drain outputs */
    };
};
```

### 2.3 SPI Integration Example

```dts
&spi0 {
    status = "okay";
    
    smi330: imu@0 {
        compatible = "bosch,smi330";
        reg = <0>;                          /* Chip select 0 */
        spi-max-frequency = <10000000>;     /* 10 MHz maximum */
        
        /* Power supplies */
        vdd-supply = <&vdd_3v3>;
        vddio-supply = <&vdd_3v3>;
        
        /* Interrupt configuration */
        interrupt-parent = <&gpio>;
        interrupts = <26 IRQ_TYPE_EDGE_RISING>,    /* INT1 */
                     <20 IRQ_TYPE_EDGE_RISING>;    /* INT2 */
        interrupt-names = "INT1", "INT2";
        
        /* Optional features */
        wakeup-source;
    };
};
```

### 2.4 Interrupt Configuration Guidelines
**Mapping:** Mapping of IRQ function to pin is configured in Kconfig; dual pins → INT1 data/FIFO, INT2 events (recommended).  
**Edge:** Prefer `IRQ_TYPE_EDGE_RISING`; others (falling / level) supported.  
**GPIO:** Must support IRQ; ensure not shared; for wake use wake‑capable controller.

INT1 and INT2 share the latch setting: both must use edge triggering or both must use level triggering. Their polarities may differ. A pin selected in Kconfig must have a matching `interrupt-names` entry; otherwise probe fails.

**GPIO Pin Requirements:**
* Pins must support interrupt generation
* Ensure pins are not used by other peripherals  
* For wake-up functionality, interrupts must be capable of waking the system

**Example Single Interrupt Configuration:**
```dts
interrupts = <26 IRQ_TYPE_EDGE_RISING>;
interrupt-names = "INT1";
/* Configure Kconfig to map both features to INT1 or disable advanced features*/
```

### 2.5 Alternative I2C Addresses

SMI330 supports two I2C addresses based on SDO pin state:
```dts
/* Default address (SDO connected to GND) */
reg = <0x68>;

/* Alternative address (SDO connected to VDDIO) */
reg = <0x69>;
```

---
## 3. In-Tree Integration
We recommend to cross-compile the kernel on your host-machine.

### 3.1 Prerequisites
**Kernel ≥6.6 (recommended)** with: `CONFIG_IIO`, `CONFIG_IIO_BUFFER`, `CONFIG_IIO_TRIGGERED_BUFFER`, `CONFIG_REGMAP`, `CONFIG_I2C` and/or `CONFIG_SPI`, `CONFIG_OF`, `CONFIG_GPIOLIB`.  
**Environment:** Linux environment (native or VM).  
**Hardware:** SMI330 on I2C or SPI; ≥1 interrupt (recommended); VDD 1.71–3.63 V, VDDIO 1.08–3.63 V.

**Step 1: Install Toolchain and dependencies**
```bash
sudo apt install crossbuild-essential-armhf # (for arm)
sudo apt install crossbuild-essential-arm64 # (for arm64)
sudo apt install git bc bison flex libssl-dev make libc6-dev libncurses5-dev
```

**Step 2: Clone Linux kernel**
```bash
git clone --depth=1 --branch <branch_name> https://github.com/raspberrypi/linux
```

### 3.2 Integration

**Step 1: Copy Driver Files**
```bash
# Copy the entire smi330 directory to the kernel tree
cp -r drivers/iio/imu/smi330 <kernel_source>/drivers/iio/imu/
```

**Step 2: Update Kernel Configuration**

Edit `<kernel_source>/drivers/iio/imu/Kconfig` and add:
```kconfig
source "drivers/iio/imu/smi330/Kconfig"
```

Edit `<kernel_source>/drivers/iio/imu/Makefile` and add:
```makefile
obj-y += smi330/
```

**Step 3: Configure Kernel Build**
```bash
cd <kernel_source>
make ARCH=<arch> CROSS_COMPILE=<toolchain>- <defconfig>
make ARCH=<arch> CROSS_COMPILE=<toolchain>- menuconfig

# Navigate to: Device Drivers -> Industrial I/O support -> Inertial measurement units
# Enable:
#   <*> Bosch SMI330 I2C driver (if using I2C)
#   <*> Bosch SMI330 SPI driver (if using SPI)
#   (the core option SMI330 is selected automatically)
#   Map data interrupt (NONE / INT1 / INT2) and
#   Map advanced features interrupt (NONE / INT1 / INT2) according to your hardware setup
```

**Step 4: Build and Install**
```bash
# Build kernel, modules, and device trees
make -j$(nproc) ARCH=<arch> CROSS_COMPILE=<toolchain>- Image modules dtbs

# Install to target system
make ARCH=<arch> CROSS_COMPILE=<toolchain>- INSTALL_MOD_PATH=<target_rootfs> modules_install
# Copy Image and dtb files to target system
```

---
## 4. Runtime Interface & Operation

The SMI330 driver provides a comprehensive IIO (Industrial I/O) interface for sensor configuration and data access.

### 4.1 Basic Sensor Channels

**Raw Data Channels:**
```bash
# Accelerometer raw values (16-bit signed)
/sys/bus/iio/devices/iio:deviceX/in_accel_x_raw
/sys/bus/iio/devices/iio:deviceX/in_accel_y_raw  
/sys/bus/iio/devices/iio:deviceX/in_accel_z_raw

# Gyroscope raw values (16-bit signed)
/sys/bus/iio/devices/iio:deviceX/in_anglvel_x_raw
/sys/bus/iio/devices/iio:deviceX/in_anglvel_y_raw
/sys/bus/iio/devices/iio:deviceX/in_anglvel_z_raw

# Temperature raw value
/sys/bus/iio/devices/iio:deviceX/in_temp_raw
```

**Scale & Offset:**
```bash
# Conversion factors (in_temp_* read-only; writing in_accel_scale / in_anglvel_scale selects the range, see 4.2)
/sys/bus/iio/devices/iio:deviceX/in_accel_scale      # m/s^2/LSB
/sys/bus/iio/devices/iio:deviceX/in_anglvel_scale    # rad/s/LSB
/sys/bus/iio/devices/iio:deviceX/in_temp_scale       # m°C/LSB
/sys/bus/iio/devices/iio:deviceX/in_temp_offset      # Temperature offset
```

**Data Conversion:**
```
Acceleration [m/s^2] = in_accel_x_raw * in_accel_scale
Angular Rate [rad/s] = in_anglvel_x_raw * in_anglvel_scale
Temperature [m°C] = (in_temp_raw + in_temp_offset) * in_temp_scale
```

### 4.2 Sensor Configuration

**Power Mode Control:**
```bash
# Enable/configure power modes (0=Suspend, 3=Low Power, 4=Normal, 7=Performance)
echo 4 > /sys/bus/iio/devices/iio:deviceX/in_accel_en
echo 4 > /sys/bus/iio/devices/iio:deviceX/in_anglvel_en
```

**Sampling Frequency (ODR):**
```bash
# Set sampling frequency (Hz)
echo 100 > /sys/bus/iio/devices/iio:deviceX/in_accel_sampling_frequency
echo 100 > /sys/bus/iio/devices/iio:deviceX/in_anglvel_sampling_frequency

# Supported values in Hz: 0.78125, 1.5625, 3.125, 6.25, 12.5, 25, 50, 100, 200, 400, 800, 1600, 3200, 6400
```

The frequency is read with six decimal places, e.g. `12.500000` or `400.000000`, also for `in_sampling_frequency_available` (shared by both sensors) and `events/alt_acc_odr` / `events/alt_gyr_odr`. Write it with or without decimal places, e.g. `12.5` or `400`. Normal and performance mode need at least 12.5 Hz, low power mode allows at most 400 Hz and an averaging (oversampling ratio) below 6400 Hz / ODR, e.g. at most 8 at 400 Hz; other combinations return `EINVAL`. **ABI change:** earlier versions used the integers `0`, `1`, `3`, `6` and `12` for the rates below 25 Hz; these now return `EINVAL`.

**Measurement Ranges:**
```bash
# Configure accelerometer range via scale
echo 0.002394202 > /sys/bus/iio/devices/iio:deviceX/in_accel_scale  # ±8g equivalent
# Available scales: 0.000598550 (±2g), 0.001197101 (±4g), 0.002394202 (±8g), 0.004788403 (±16g)

# Configure gyroscope range via scale  
echo 0.000133158 > /sys/bus/iio/devices/iio:deviceX/in_anglvel_scale  # ±250°/s equivalent
# Available scales: 0.000066579 (±125°/s), 0.000133158 (±250°/s), 0.000266316 (±500°/s), 0.000532632 (±1000°/s), 0.001065264 (±2000°/s)
```

**Oversampling/Averaging:**
```bash
# Set oversampling ratio for noise reduction (1, 2, 4, 8, 16, 32, 64)
echo 8 > /sys/bus/iio/devices/iio:deviceX/in_accel_oversampling_ratio
echo 8 > /sys/bus/iio/devices/iio:deviceX/in_anglvel_oversampling_ratio
```

**Low-Pass Filtering:**
```bash
# Set low-pass filter -3dB frequency as divider of ODR (2 = ODR/2, 4 = ODR/4)
echo 2 > /sys/bus/iio/devices/iio:deviceX/in_accel_filter_low_pass_3db_frequency
echo 2 > /sys/bus/iio/devices/iio:deviceX/in_anglvel_filter_low_pass_3db_frequency
```

### 4.3 Buffer and Streaming Operations

The driver supports two buffered acquisition modes. The mode is selected by the trigger assignment at the time the buffer is enabled:

| Mode | Selected by | Interrupt |
|------|-------------|-----------|
| Data-ready (default) | Trigger `smi330-trigger` assigned (default after probe) | One interrupt per sample |
| Hardware FIFO | No trigger assigned | One interrupt per batch (FIFO watermark or FIFO full) |

Both modes in the table require the data interrupt to be mapped to INT1 or INT2 in Kconfig (`CONFIG_SMI330_IRQ_DATA_INT1` / `CONFIG_SMI330_IRQ_DATA_INT2`) and a matching `interrupt-names` entry in the device tree. With `CONFIG_SMI330_IRQ_DATA_NONE`, direct sysfs reads and buffered acquisition using an external trigger (for example an IIO hrtimer trigger) are available. Enabling a buffer without a trigger fails with `-EINVAL`; hardware FIFO acquisition requires a data interrupt.

The FIFO watermark is **not** a Kconfig option. It is configured at runtime through the standard IIO attribute `buffer0/watermark`.

**ODR and channels (both modes):** The buffer carries accelerometer XYZ, gyroscope XYZ or both, plus the optional timestamp; when only some axes are enabled, the IIO core forwards just those.
* **One sensor buffered:** any ODR. Only this sensor is stored in the FIFO, and in data-ready mode only its data-ready interrupt is used, so the samples arrive at its own ODR.
* **Both sensors buffered:** the accelerometer and gyroscope ODRs must be equal; otherwise enabling the buffer fails with `-EINVAL` (dmesg: `Accelerometer and gyroscope ODR differ`). With different ODRs the sensor would fill the slower sensor with dummy samples. If auto-operation is enabled, the resulting alternative configuration must also keep both sensors running at equal ODRs.
* Writing `in_accel_sampling_frequency` or `in_anglvel_sampling_frequency` while the buffer is enabled returns `-EBUSY`.
* Writing `events/alt_acc_mode`, `events/alt_gyr_mode`, `events/alt_acc_odr`, `events/alt_gyr_odr` or `events/control_auto_op_mode` while the buffer is enabled also returns `-EBUSY`.
* Startup and configuration changes can still produce FIFO dummy frames (`0x7F01` for accelerometer X or `0x7F02` for gyroscope X, followed by `0x8000` for Y and Z). These are forwarded unchanged; applications must recognize them before converting raw values to physical units.

**Data-Ready Mode:**
```bash
# Assign data-ready trigger (already assigned after probe)
cat /sys/bus/iio/devices/triggerX/name > /sys/bus/iio/devices/iio:deviceX/trigger/current_trigger

# Configure software buffer
echo 256 > /sys/bus/iio/devices/iio:deviceX/buffer0/length
echo 64 > /sys/bus/iio/devices/iio:deviceX/buffer0/watermark      # Reader wake-up threshold (samples)

# Enable channels for buffered acquisition
echo 1 > /sys/bus/iio/devices/iio:deviceX/scan_elements/in_accel_x_en
echo 1 > /sys/bus/iio/devices/iio:deviceX/scan_elements/in_accel_y_en
echo 1 > /sys/bus/iio/devices/iio:deviceX/scan_elements/in_accel_z_en
echo 1 > /sys/bus/iio/devices/iio:deviceX/scan_elements/in_timestamp_en

# Enable buffer, then read samples from /dev/iio:deviceX
echo 1 > /sys/bus/iio/devices/iio:deviceX/buffer0/enable
```

**Hardware FIFO Mode with Watermark:**
```bash
# 1. Configure the sensors first: ODR cannot be changed while the FIFO is active
echo 4 > /sys/bus/iio/devices/iio:deviceX/in_accel_en             # Normal mode; Low Power mode (3) is not supported with FIFO
echo 4 > /sys/bus/iio/devices/iio:deviceX/in_anglvel_en
echo 100 > /sys/bus/iio/devices/iio:deviceX/in_accel_sampling_frequency
echo 100 > /sys/bus/iio/devices/iio:deviceX/in_anglvel_sampling_frequency

# 2. Remove the trigger to select hardware FIFO mode
echo "" > /sys/bus/iio/devices/iio:deviceX/trigger/current_trigger

# 3. Set the buffer length first, then the watermark (in samples)
echo 1024 > /sys/bus/iio/devices/iio:deviceX/buffer0/length
echo 50 > /sys/bus/iio/devices/iio:deviceX/buffer0/watermark      # Interrupt every 50 samples = every 0.5 s at 100 Hz

# 4. Enable channels
echo 1 > /sys/bus/iio/devices/iio:deviceX/scan_elements/in_accel_x_en
echo 1 > /sys/bus/iio/devices/iio:deviceX/scan_elements/in_accel_y_en
echo 1 > /sys/bus/iio/devices/iio:deviceX/scan_elements/in_accel_z_en
echo 1 > /sys/bus/iio/devices/iio:deviceX/scan_elements/in_anglvel_x_en
echo 1 > /sys/bus/iio/devices/iio:deviceX/scan_elements/in_anglvel_y_en
echo 1 > /sys/bus/iio/devices/iio:deviceX/scan_elements/in_anglvel_z_en
echo 1 > /sys/bus/iio/devices/iio:deviceX/scan_elements/in_timestamp_en

# 5. Enable buffer: FIFO and watermark are programmed into the sensor now
echo 1 > /sys/bus/iio/devices/iio:deviceX/buffer0/enable
cat /sys/bus/iio/devices/iio:deviceX/buffer0/hwfifo_enabled       # 1 = hardware FIFO mode active

# Read samples from /dev/iio:deviceX ...

# 6. Stop
echo 0 > /sys/bus/iio/devices/iio:deviceX/buffer0/enable
```

When using the kernel tool `iio_generic_buffer`, remove the trigger first (step 2) and pass `-g` and a buffer length of at least the watermark (`-l`). `-g` only keeps the tool from assigning a trigger; it does not remove the trigger the driver assigns at probe. The tool rewrites `buffer0/length` (default 128), and the IIO core limits the watermark to the buffer length:
```bash
echo "" > /sys/bus/iio/devices/iio:deviceX/trigger/current_trigger
iio_generic_buffer -n smi330 -g -a -l 1024 -c 10
```

**FIFO Watermark Rules:**
* **Unit:** `buffer0/watermark` is given in samples. One FIFO sample holds XYZ of each buffered sensor: 3 words (6 bytes) for one sensor, 6 words (12 bytes) for accelerometer and gyroscope. The driver programs `words per sample × watermark` 16-bit words into the sensor.
* **Range:** 1 to 167 samples with both sensors, 1 to 335 samples with one sensor (at most 1005 of the 1024 FIFO words, leaving a reserve). A larger watermark is split into equal batches that add up to it, e.g. 500 samples of one sensor → 2 × 250, 168 with both sensors → 2 × 84. The software buffer then reaches its watermark, and `poll()` returns, at an interrupt, within the requested latency. Read `buffer0/hwfifo_watermark` directly in samples (the batch size). The software buffer watermark keeps the requested value.
* **Order:** `watermark` must not exceed `buffer0/length` (`-EINVAL`). Reducing `length` below the watermark also reduces the watermark.
* **When applied:** The watermark is written to the sensor when the buffer is enabled. Writing it while the buffer is enabled returns `-EBUSY`; disable the buffer first.
* **Default:** 1 sample, i.e. one interrupt per sample. A larger watermark reduces interrupt and bus load; latency = watermark / ODR.
* **Batch size:** On each interrupt the driver reads all samples present in the FIFO, so a batch can contain slightly more samples than the watermark.
* **Flush:** A read that finds fewer samples in the software buffer than requested moves the samples already in the FIFO to the buffer (`hwfifo_flush_to_buffer`), e.g. the non-blocking read of an Android flush. A blocking `read()` or `poll()` still waits for the watermark.
* **Full software buffer:** The driver gives up a sample only when the software buffer has taken it. If an interrupt or a read delivers more samples than the software buffer has room for, the samples that do not fit stay in the driver. They are moved, in order and with their original timestamps, as the application reads; the driver tries again every 10 ms. The FIFO is not read until they are moved, and its interrupts are paused meanwhile, so that a level-triggered interrupt does not fire continuously. An application that reads too slowly therefore loses samples only when the FIFO overflows.
* **Power mode:** Enabling the buffer fails with `-EINVAL` (dmesg: `Fifo can't be enabled in low power mode`) if the accelerometer or gyroscope is in Low Power mode (3).
* **ODR:** With both sensors buffered, their ODRs must be equal; sampling frequency writes return `-EBUSY` while the buffer is enabled (see *ODR and channels* above).
* **Timestamps:** The FIFO does not store timestamps; per-sample timestamps are interpolated between interrupt timestamps.

**Hardware FIFO Status (read-only, under `buffer0/`):**

| Attribute | Description |
|-----------|-------------|
| `hwfifo_enabled` | `1` when hardware FIFO mode is active |
| `hwfifo_watermark` | Last successfully programmed watermark (batch size) in samples; 0 before programming or after explicit soft reset |
| `hwfifo_fill_level` | Current FIFO fill level in 16-bit words |
| `hwfifo_watermark_min` / `hwfifo_watermark_max` | Sample limits: minimum 1, maximum 167 with both sensors or 335 with one sensor |

`hwfifo_watermark_max` follows the channels selected in `scan_elements` (167 if no sensor is selected). `hwfifo_watermark` keeps the value programmed at the last buffer enable, so after changing the channels it can exceed the new maximum until the buffer is enabled again. **ABI change:** earlier versions reported `hwfifo_watermark*` in 16-bit words.

### 4.4 Advanced Features (interrupt required)

Motion and tilt events and the auto-operation mode need the advanced features interrupt (Kconfig, see 2.4). Self-test, self-calibration and soft reset work without interrupt.

**Motion Detection Events:**
```bash
# Enable any-motion detection on specific axes
echo 1 > /sys/bus/iio/devices/iio:deviceX/events/in_accel_x_roc_rising_en
echo 1 > /sys/bus/iio/devices/iio:deviceX/events/in_accel_y_roc_rising_en
echo 1 > /sys/bus/iio/devices/iio:deviceX/events/in_accel_z_roc_rising_en

# Configure any-motion parameters
echo 156 > /sys/bus/iio/devices/iio:deviceX/events/roc_rising_value      # Threshold
echo 0 > /sys/bus/iio/devices/iio:deviceX/events/roc_rising_period       # Duration
echo 0 > /sys/bus/iio/devices/iio:deviceX/events/roc_rising_timeout      # Wait time

# Enable no-motion detection  
echo 1 > /sys/bus/iio/devices/iio:deviceX/events/in_accel_x_roc_falling_en

# Enable tilt detection
echo 1 > /sys/bus/iio/devices/iio:deviceX/events/in_accel_change_either_en
echo 48 > /sys/bus/iio/devices/iio:deviceX/events/change_either_value     # Minimum tilt angle
```

**Accelerometer requirements:** the advanced features work on accelerometer data, so they only detect events while the accelerometer is running:

| Accelerometer mode | Any-motion / no-motion | Tilt |
|---|---|---|
| Suspend (`in_accel_en` = 0) | No events | No events |
| Low power (3) | ODR ≥ 12.5 Hz | ODR ≥ 50 Hz |
| Normal (4) / performance (7) | Any ODR | Any ODR |

The events can be configured and enabled in any order relative to the accelerometer, for example before the accelerometer is started. When an event is enabled while these requirements are not met, the driver still enables it and logs a kernel warning ("Event enabled while the accelerometer is suspended" or "Event enabled with an accelerometer ODR too low for low power mode"). The driver checks only when an event is enabled: changing the accelerometer mode or ODR afterwards is not checked. With the auto-operation mode change, the same requirements apply to the alternative accelerometer configuration (`alt_acc_mode`, `alt_acc_odr`) while it is active.

**Self-Test and Calibration:**
```bash
# Writing 1 (as root) runs the test and returns when it has finished;
# reading returns the result of the last completed run
echo 1 > /sys/bus/iio/devices/iio:deviceX/self_test_acc
cat /sys/bus/iio/devices/iio:deviceX/self_test_acc
echo 1 > /sys/bus/iio/devices/iio:deviceX/self_test_gyro
cat /sys/bus/iio/devices/iio:deviceX/self_test_gyro

# Execute gyroscope self-calibration
echo 1 > /sys/bus/iio/devices/iio:deviceX/self_cal
cat /sys/bus/iio/devices/iio:deviceX/self_cal

# WARNING: Self-calibration results are lost after a soft-reset or power cycle.
# Re-run self-calibration after any reset to restore calibration.

# Perform soft reset
echo 1 > /sys/bus/iio/devices/iio:deviceX/soft_reset
```

Reading `self_test_acc`, `self_test_gyro` or `self_cal` returns `not_run`, `passed` or `failed` and does not access the device; a soft reset sets the results back to `not_run`. The write succeeds when the test ran, whether it passed or not, so always read the result. The write fails, and keeps the previous result, only if the test could not run or complete: `EINVAL` for a value other than `1`, `EBUSY` while the buffer is enabled, or the error of a failed device access. **ABI change:** earlier versions ran the test on read; write `1` first. Writing `soft_reset` also returns `EBUSY` while the buffer is enabled.

**Auto-Operation Mode** (attributes under `events/`, available when the advanced features interrupt is mapped):
```bash
# Enable auto-operation mode (0=accel, 1=gyro, 2=both, 3=disable)
echo 2 > /sys/bus/iio/devices/iio:deviceX/events/control_auto_op_mode

# Configure switching conditions
echo 3 > /sys/bus/iio/devices/iio:deviceX/events/set_auto_op_mode_cond  # Switch to alt on no-motion

# Configure alternative sensor settings
echo 3 > /sys/bus/iio/devices/iio:deviceX/events/alt_acc_mode     # Low power mode
echo 25 > /sys/bus/iio/devices/iio:deviceX/events/alt_acc_odr     # 25 Hz ODR
echo 4 > /sys/bus/iio/devices/iio:deviceX/events/alt_acc_avg_num  # 4x averaging

# Check current configuration status
cat /sys/bus/iio/devices/iio:deviceX/events/alt_status
```

---
## 5. Verification & Testing

### 5.1 Driver Loading Verification

**Step 1: Check Module Loading**
```bash
# Verify module is loaded
lsmod | grep smi330
# smi330_spi             16384  0
# smi330_core            32768  1 smi330_spi
```

**Step 2: IIO Device Detection**
```bash
# Find IIO device
ls /sys/bus/iio/devices/
# iio:device0  trigger0

# Verify it's SMI330
cat /sys/bus/iio/devices/iio:device0/name
# smi330
```

### 5.2 Functional Testing

**Basic Data Reading:**
```bash
# Enable sensors in normal mode
echo 4 > /sys/bus/iio/devices/iio:device0/in_accel_en
echo 4 > /sys/bus/iio/devices/iio:device0/in_anglvel_en

# Set reasonable ODR
echo 100 > /sys/bus/iio/devices/iio:device0/in_accel_sampling_frequency
echo 100 > /sys/bus/iio/devices/iio:device0/in_anglvel_sampling_frequency

# Read raw values multiple times
for i in {1..5}; do
    echo "Reading $i:"
    cat /sys/bus/iio/devices/iio:device0/in_accel_x_raw
    cat /sys/bus/iio/devices/iio:device0/in_accel_y_raw
    cat /sys/bus/iio/devices/iio:device0/in_accel_z_raw
    sleep 1
done
```

**Interrupt Verification (if configured):**
```bash
# Check interrupt registration
cat /proc/interrupts | grep smi330
#  26:         42          0   GPIO  26 Edge      smi330
#  20:          0          0   GPIO  20 Edge      smi330

# Check interrupt counters during data acquisition
watch "cat /proc/interrupts | grep smi330"
```

**Buffer Mode Testing:**
```bash
# Use kernel IIO tools (if available); the driver's data-ready trigger is used
./iio_generic_buffer -n smi330 -a -l 100 -c 10

# Or enable buffer manually
echo 1 > /sys/bus/iio/devices/iio:device0/scan_elements/in_accel_x_en
echo 1 > /sys/bus/iio/devices/iio:device0/scan_elements/in_accel_y_en
echo 1 > /sys/bus/iio/devices/iio:device0/scan_elements/in_accel_z_en
echo 1 > /sys/bus/iio/devices/iio:device0/scan_elements/in_timestamp_en
echo 1 > /sys/bus/iio/devices/iio:device0/buffer0/enable

# Read buffer data
hexdump -C /dev/iio:device0 | head -20
```

**Event Testing (if advanced features enabled):**
```bash
# Enable any-motion detection
echo 4 > /sys/bus/iio/devices/iio:device0/in_accel_en
echo 1 > /sys/bus/iio/devices/iio:device0/events/in_accel_x_roc_rising_en

# Monitor events
./iio_event_monitor smi330 &

# Generate motion to trigger events
# Should see event messages when sensor is moved
```

### 5.3 Troubleshooting Common Issues (Quick Hints)

**Issue: No IIO device appears**
```bash
# Check dmesg for probe errors
dmesg | grep -E "(smi330|iio|spi|i2c|regmap)"

# Verify device tree loading
grep -rl "bosch,smi330" /proc/device-tree/ 2>/dev/null || echo "No DT node found"

# Check bus controllers
ls /sys/class/spi_master/  # For SPI
ls /sys/class/i2c-dev/     # For I2C
```

**Issue: All sensor readings are zero**
```bash
# Check power mode (should not be 0=suspend)
cat /sys/bus/iio/devices/iio:device0/in_accel_en
cat /sys/bus/iio/devices/iio:device0/in_anglvel_en

# Verify ODR is set
cat /sys/bus/iio/devices/iio:device0/in_accel_sampling_frequency
cat /sys/bus/iio/devices/iio:device0/in_anglvel_sampling_frequency

# Check for device errors
dmesg | tail -20 | grep -i error
```

**Issue: Interrupts not working**
```bash
# Verify GPIO interrupt configuration
cat /sys/kernel/debug/gpio | grep -A5 -B5 "26\|20"  # Replace with your GPIO numbers

# Check interrupt flags
cat /proc/interrupts | grep smi330

# Verify edge configuration in device tree matches hardware
```

**Issue: FIFO overruns / missing samples**
```bash
# Buffer must be disabled to change these settings
echo 0 > /sys/bus/iio/devices/iio:device0/buffer0/enable

# Increase software buffer size
echo 1024 > /sys/bus/iio/devices/iio:device0/buffer0/length

# Reduce ODR or increase watermark (a FIFO batch holds at most 167 samples with both sensors, see 4.3)
echo 50 > /sys/bus/iio/devices/iio:device0/in_accel_sampling_frequency
echo 50 > /sys/bus/iio/devices/iio:device0/in_anglvel_sampling_frequency
echo 100 > /sys/bus/iio/devices/iio:device0/buffer0/watermark

echo 1 > /sys/bus/iio/devices/iio:device0/buffer0/enable
```

Samples that arrive during a readout stay in the FIFO and are read with the next interrupt. If, after a readout, the FIFO is still at or above the watermark, the next watermark interrupt would not come; the driver then flushes the FIFO, and these samples are lost. This indicates that interrupt latency or bus time is too long for the selected ODR. Use a larger watermark, a lower ODR, a higher I2C clock (400 kHz or more) or SPI.

---
## 6. Known Limitations

**Hardware Limitations:**
* **FIFO Timestamp:** Hardware FIFO does not store timestamps; software timestamps added during readout

**Driver Implementation Limitations:**
* **Power Mode Constraints:** Low Power mode limited to ODR ≤400 Hz; higher rates require Normal/Performance mode
* **Auto-Operation Dependency:** Requires proper advanced feature interrupt configuration
* **Event Limitations:** Motion and tilt detection run with the accelerometer in Low Power (at least 12.5 Hz, tilt 50 Hz, see 4.4), Normal or Performance mode (with `wakeup-source`, the driver keeps the accelerometer in Low Power mode at 100 Hz during system suspend to detect motion)

**Platform-Specific Considerations:**
* **Interrupt Sharing:** Cannot share interrupt lines with other devices
* **GPIO Limitations:** Some platforms may not support both edge types or open-drain configuration
* **Bus Arbitration:** High-frequency operation may impact other devices on shared I2C/SPI bus
* **Real-time Constraints:** Very high data rates (>3200 Hz) may require real-time kernel and careful system tuning
* **Qualcomm geni SPI and hibernation:** The freeze callback of the geni SPI controller returns `-EBUSY` while its runtime-PM autosuspend timer (250 ms by default) runs after the last SPI transfer, so hibernation can fail right after the SMI330 suspend. The fix belongs in the controller driver, whose freeze callback should force runtime suspend. As a local workaround, a delay of 250 to 300 ms at the end of the SMI330 suspend callback lets the controller reach runtime suspend first.

---
## 7. Documentation & Support Resources

### 7.1 Technical Documentation

**Driver Documentation:**
* **Device Tree:** Section 2 of this document - supported properties and examples
* **Sysfs Interface:** Section 4 of this document - sysfs attributes and their usage
* **Release Guide:** This document - Integration and operation guide

**Online Resources:**
* **Linux IIO Documentation:** `Documentation/driver-api/iio/` in kernel source
* **IIO ABI Documentation:** `Documentation/ABI/testing/sysfs-bus-iio`

**Hardware Documentation:**
* **Product Information:** https://www.bosch-semiconductors.com/products/mems-sensors/adas/smi330/
* **Datasheet:** Available through Bosch technical support channels
* **Application Notes:** Check Bosch developer resources for integration guides

### 7.2 Related Driver Projects

**Linux IIO Examples:**
* **IIO Tools:** `tools/iio/` in kernel source tree
* **IIO Utilities:** Various distributions provide `iio-utils` packages
* **Example Applications:** Available in kernel documentation
