
# TPS544x28 Family Linux PMBus Driver
## PMBus Register Map

- Document Version: 0.1
- Status: Preliminary
- Target Kernel: Linux v6.12
- Driver Name: tps544x28

## 1. Overview

This document defines the PMBus register map and
implementation requirements for the TPS544x28
family Linux PMBus driver.

The driver is intended to support device monitoring,
configuration, protection settings, fault management,
and supported PMBus read/write operations through
the Linux PMBus framework.

## 2. Supported Devices

| Device | Driver | Support Status |
|---|---|---|
| TPS544B28 | tps544x28 | Primary reference device |
| TPS544A28 | tps544x28 | Pending verification |
| TPS544628 | tps544x28 | Pending verification |

All three devices are intended to share a common
driver implementation.

Device-specific differences shall be handled through
individual device capability definitions.

## 3. Reference Documents

- TPS544B28 Datasheet:
  https://www.ti.com/lit/ds/symlink/tps544b28.pdf
- PMBus Specification
- SMBus Specification
- Linux Kernel v6.12
- Linux PMBus Core Documentation
- Linux Hardware Monitoring Documentation
- SQ24860 Linux Driver (pending review)

## 4. Register Access Definitions

| Access | Description |
|---|---|
| R | Read-only |
| W | Write-only |
| RW | Read and write |

| Transaction | Description |
|---|---|
| Send Byte | Command without data payload |
| Byte | SMBus byte data transaction |
| Word | SMBus word data transaction |
| Block | SMBus block data transaction |
| TBD | Pending verification |

## 5. PMBus Command Map

### 5.1 System Control

| Address | Command | Access | Transaction |
|---|---|---|---|
| 0x01 | OPERATION | RW | Byte |
| 0x02 | ON_OFF_CONFIG | RW | Byte |
| 0x03 | CLEAR_FAULTS | W | Send Byte |
| 0x10 | WRITE_PROTECT | RW | Byte |
| 0x15 | STORE_USER_ALL | W | Send Byte |
| 0x16 | RESTORE_USER_ALL | W | Send Byte |
| 0x19 | CAPABILITY | R | Byte |

### 5.2 Output Voltage Configuration

| Address | Command | Access | Transaction |
|---|---|---|---|
| 0x20 | VOUT_MODE | R | Byte |
| 0x21 | VOUT_COMMAND | RW | Word |
| 0x25 | VOUT_MARGIN_HIGH | RW | Word |
| 0x26 | VOUT_MARGIN_LOW | RW | Word |
| 0x27 | VOUT_TRANSITION_RATE | RW | Word |
| 0x29 | VOUT_SCALE_LOOP | R | Word |

### 5.3 Switching Frequency and Protection

| Address | Command | Access | Transaction |
|---|---|---|---|
| 0x33 | FREQUENCY_SWITCH | RW | Word |
| 0x41 | VOUT_OV_FAULT_RESPONSE | RW | TBD |
| 0x45 | VOUT_UV_FAULT_RESPONSE | RW | Byte |
| 0x46 | IOUT_OC_FAULT_LIMIT | RW | Word |

### 5.4 Power Sequencing

| Address | Command | Access | Transaction |
|---|---|---|---|
| 0x60 | TON_DELAY | RW | Word |
| 0x61 | TON_RISE | RW | Word |
| 0x64 | TOFF_DELAY | RW | Word |
| 0x65 | TOFF_FALL | R | Word |

### 5.5 Fault Status

| Address | Command | Access | Transaction |
|---|---|---|---|
| 0x78 | STATUS_BYTE | R | Byte |
| 0x79 | STATUS_WORD | R | Word |
| 0x7E | STATUS_CML | R | Byte |
| 0x80 | STATUS_MFR_SPECIFIC | R | Byte |

### 5.6 Telemetry

| Address | Command | Access | Transaction |
|---|---|---|---|
| 0x8B | READ_VOUT | R | Word |
| 0x8C | READ_IOUT | R | Word |
| 0x8D | READ_TEMP1 | R | Word |

### 5.7 Device Identification

| Address | Command | Access | Transaction |
|---|---|---|---|
| 0x98 | PMBUS_REVISION | R | Byte |
| 0x99 | MFR_ID | R | Block |
| 0x9A | MFR_MODEL | R | Block |
| 0x9B | MFR_REVISION | RW | Block |
| 0xAD | IC_DEVICE_ID | R | Block |
| 0xAE | IC_DEVICE_REV | R | Block |

### 5.8 Manufacturer-Specific Commands

| Address | Command | Access | Transaction |
|---|---|---|---|
| 0xD1 | SYS_CFG_USER1 | RW | Byte |
| 0xD2 | PASSKEY | RW | Block |
| 0xD4 | COMP | RW | Byte |
| 0xD5 | VBOOT | RW | Byte |
| 0xD9 | NVM_CHECKSUM | R | Word |
| 0xFC | FUSION_ID0 | R | Word |
| 0xFD | FUSION_ID1 | R | Block |

## 6. PMBus Data Formats

### 6.1 Preliminary Format Definitions

| Command | Format | Exponent | Unit |
|---|---|---|---|
| VOUT_COMMAND | ULINEAR16 | -10 | V |
| READ_VOUT | ULINEAR16 | -10 | V |
| VOUT_MARGIN_HIGH | Relative | -10 | Ratio |
| VOUT_MARGIN_LOW | Relative | -10 | Ratio |
| READ_IOUT | LINEAR11 | -5 | A |
| READ_TEMP1 | LINEAR11 | 0 | degC |
| VOUT_TRANSITION_RATE | LINEAR11 | -3 | mV/us |
| VOUT_SCALE_LOOP | LINEAR11 | -3 | V/V |
| FREQUENCY_SWITCH | Device-specific | TBD | kHz |
| IOUT_OC_FAULT_LIMIT | TBD | TBD | A |
| TON_DELAY | TBD | TBD | ms |
| TON_RISE | TBD | TBD | ms |
| TOFF_DELAY | TBD | TBD | ms |
| TOFF_FALL | TBD | TBD | ms |

### 6.2 LINEAR11 Format

The LINEAR11 format consists of a signed 5-bit
exponent and a signed 11-bit mantissa.

- Bits [15:11]: Signed exponent
- Bits [10:0]: Signed mantissa

Conversion formula:

    Value = Mantissa * 2^Exponent

Both the exponent and mantissa use two's complement
representation.

### 6.3 ULINEAR16 Format

The ULINEAR16 format consists of an unsigned
16-bit mantissa and an externally defined exponent.

Conversion formula:

    Value = Raw_Data * 2^Exponent

The driver shall obtain or validate the exponent
according to the device-specific VOUT_MODE definition.

### 6.4 Relative Voltage Format

Relative voltage commands shall be handled separately
from absolute output voltage commands.

The driver shall not interpret a relative margin
setting as an absolute output voltage.

The reference voltage and conversion behavior shall
be verified against the device datasheet.

## 7. Telemetry Conversion

### 7.1 Output Voltage

Command: READ_VOUT (0x8B)

Preliminary format:

    ULINEAR16
    Exponent = -10

Conversion:

    Voltage = Raw_Data / 1024

Resolution:

    0.9765625 mV/LSB

The driver shall verify whether READ_VOUT represents
the actual output voltage or the feedback voltage
under each supported feedback configuration.

### 7.2 Output Current

Command: READ_IOUT (0x8C)

Preliminary format:

    LINEAR11
    Expected exponent = -5

Conversion:

    Current = Mantissa * 2^Exponent

Expected resolution:

    31.25 mA/LSB

The exponent shall be decoded from the received word
rather than assumed to be constant.

### 7.3 Temperature

Command: READ_TEMP1 (0x8D)

Preliminary format:

    LINEAR11
    Expected exponent = 0

Conversion:

    Temperature = Mantissa * 2^Exponent

Expected resolution:

    1 degree Celsius/LSB

Negative temperature values shall be supported.

## 8. Output Voltage Scaling

The TPS544x28 family may support different output
voltage sensing configurations.

For an external feedback divider:

    VOUT = VFB * (1 + Rtop / Rbottom)

The driver shall determine whether board-specific
scaling information is required.

If the actual output voltage cannot be determined
from device registers, the driver shall not assume
an arbitrary feedback divider ratio.

Board-specific voltage limits and scaling parameters
shall be considered before enabling voltage writes.

## 9. Linux Driver Implementation

### 9.1 Driver Framework

The driver shall be implemented using the Linux
PMBus core framework.

Target source file:

    drivers/hwmon/pmbus/tps544x28.c

The implementation shall reuse existing PMBus core
functions wherever applicable.

### 9.2 Device Identification

The driver shall support the following devices:

- TPS544B28
- TPS544A28
- TPS544628

#### 9.2.1 Model Identification

The driver shall use MFR_MODEL (0x9A) to identify
the connected device during probe.

MFR_MODEL shall be accessed using an SMBus Block
Read transaction.

| Device | Command | Model ID | Block Length |
|---|---|---|---|
| TPS544B28 | 0x9A | 0x544B2800 | 4 |
| TPS544A28 | 0x9A | 0x544A2800 | 4 |
| TPS544628 | 0x9A | 0x54462800 | 4 |

#### 9.2.2 Device Detection Flow

1. Check SMBus adapter functionality.
2. Read MFR_MODEL (0x9A).
3. Validate the returned block length.
4. Compare the returned model identifier.
5. Select the corresponding device configuration.
6. Initialize device-specific capabilities.
7. Register the device with the Linux PMBus core.

#### 9.2.3 Device-Specific Configuration

Each supported device shall have its own capability
definition where necessary, including:

- Supported PMBus commands
- Output current rating
- Overcurrent protection limits
- Register access permissions
- Writable register ranges
- Telemetry data formats
- NVM configuration

Common functionality shall be shared across all
TPS544x28 family devices.

#### 9.2.4 Error Handling

- Propagate SMBus communication errors.
- Reject invalid block lengths.
- Return -ENODEV for unsupported model identifiers.
- Do not perform configuration writes during
  device identification.

The exact model identifiers and block lengths shall be verified for each supported device.

### 9.3 Read Operations

The driver shall support applicable read operations
through the Linux PMBus framework.

The initial monitoring implementation shall include:

- Output voltage
- Output current
- Temperature
- Fault status
- Device identification
- Supported configuration readback

Device-specific read callbacks shall be implemented
only when required.

### 9.4 Write Operations

The driver shall support applicable writable PMBus
commands according to the device specification.

The intended write functionality includes:

- Output enable and disable
- Output voltage configuration
- Voltage margin configuration
- Switching frequency configuration
- Overcurrent protection configuration
- Fault response configuration
- Power sequencing configuration
- Fault clearing
- Write protection
- Supported manufacturer-specific configuration
- Explicit NVM store and restore operations

Device-specific write callbacks shall validate
commands and values before transmission.

The final userspace interface shall follow applicable
Linux hwmon, regulator, and PMBus conventions.

Not every writable PMBus command is necessarily
exposed as a standard Linux userspace attribute.

## 10. Proposed Linux Interface Mapping

| Function | Proposed Interface |
|---|---|
| Output voltage monitoring | hwmon |
| Output current monitoring | hwmon |
| Temperature monitoring | hwmon |
| Fault monitoring | PMBus core / hwmon |
| Output enable control | Regulator framework |
| Output voltage control | Regulator framework |
| Overcurrent limit | PMBus core where supported |
| Voltage margin configuration | TBD |
| Switching frequency configuration | TBD |
| Power sequencing configuration | TBD |
| Manufacturer-specific configuration | TBD |
| NVM programming | Explicit controlled operation |

The final interface design shall be reviewed for
Linux kernel upstream compatibility.

## 11. Write Safety Requirements

The driver shall:

1. Avoid unintended configuration writes during probe.
2. Validate command access permissions.
3. Validate the transaction type.
4. Validate writable data ranges.
5. Preserve reserved bits where required.
6. Respect device write protection.
7. Reject unsupported commands.
8. Reject unsupported device-specific settings.
9. Avoid automatic NVM programming.
10. Propagate SMBus communication errors.
11. Prevent unsafe concurrent register access.
12. Respect board-specific voltage and current limits.
13. Avoid automatic fault clearing unless required
    by a verified framework operation.
14. Avoid exposing unrestricted raw register writes
    through unsupported kernel interfaces.

## 12. Nonvolatile Memory Management

NVM operations shall be performed only through
explicit and validated requests.

Relevant commands include:

- STORE_USER_ALL (0x15)
- RESTORE_USER_ALL (0x16)
- WRITE_PROTECT (0x10)
- PASSKEY (0xD2)
- NVM_CHECKSUM (0xD9)

The following items require verification:

- Supported NVM registers
- Write protection behavior
- Password requirements
- NVM programming duration
- NVM endurance
- Required operating conditions
- Output state requirements
- Checksum calculation and verification
- Power-cycle behavior
- Restore operation behavior

NVM programming shall not be performed automatically
during device initialization or driver probe.

## 13. Device Compatibility Matrix

| Feature | TPS544B28 | TPS544A28 | TPS544628 |
|---|---|---|---|
| PMBus command map | Draft | TBD | TBD |
| Device identification | TBD | TBD | TBD |
| VOUT_MODE | TBD | TBD | TBD |
| Voltage telemetry | Draft | TBD | TBD |
| Current telemetry | Draft | TBD | TBD |
| Temperature telemetry | Draft | TBD | TBD |
| Output voltage control | Draft | TBD | TBD |
| Output enable control | Draft | TBD | TBD |
| Switching frequency | TBD | TBD | TBD |
| Overcurrent protection | TBD | TBD | TBD |
| Fault response | TBD | TBD | TBD |
| Power sequencing | TBD | TBD | TBD |
| Manufacturer commands | TBD | TBD | TBD |
| NVM support | TBD | TBD | TBD |

## 14. Open Technical Issues

### 14.1 VOUT_MODE

- Verify the reported VOUT_MODE value.
- Verify relative voltage mode behavior.
- Verify Linux v6.12 PMBus core compatibility.
- Determine whether a device-specific callback
  is required.

### 14.2 Output Voltage Scaling

- Verify internal feedback scaling.
- Verify external feedback scaling.
- Verify READ_VOUT behavior.
- Verify VOUT_COMMAND behavior.
- Define board-specific scaling requirements.

### 14.3 Switching Frequency

- Verify supported frequency settings.
- Verify raw register encoding.
- Verify frequency rounding behavior.
- Determine whether a lookup table is required.

### 14.4 Register Definition Discrepancies

- Verify the transaction type of command 0x41.
- Verify NVM support for command 0x27.
- Verify NVM support for command 0x29.
- Verify the default value of VOUT_MARGIN_HIGH.
- Verify all writable ranges.
- Verify reserved bit definitions.

### 14.5 Family Compatibility

- Review TPS544A28 datasheet.
- Review TPS544628 datasheet.
- Verify device identification values.
- Compare supported PMBus commands.
- Compare data formats.
- Compare protection limits.
- Compare NVM behavior.

### 14.6 Linux Kernel Compatibility

- Review Linux v6.12 PMBus core.
- Review PMBus read callbacks.
- Review PMBus write callbacks.
- Review regulator framework integration.
- Review SQ24860 driver implementation.
- Confirm the target BMC kernel version.

## 15. Validation Plan

### 15.1 Software Validation

- Kernel module compilation
- Compiler warning review
- Static code analysis
- LINEAR11 conversion tests
- ULINEAR16 conversion tests
- Relative voltage conversion tests
- Register access validation
- Writable range validation
- Unsupported command handling
- SMBus error handling

### 15.2 Hardware Validation

- Device detection
- Device identification
- Output voltage telemetry
- Output current telemetry
- Temperature telemetry
- Output enable and disable
- Output voltage adjustment
- Voltage margin adjustment
- Switching frequency adjustment
- Overcurrent protection configuration
- Fault detection
- Fault clearing
- Power sequencing configuration
- Write protection
- NVM store and restore
- NVM checksum verification
- Power-cycle verification

Hardware validation shall be performed on each
supported device before declaring full family support.

## 16. Development Status

| Milestone | Status |
|---|---|
| Development environment | Complete |
| Linux kernel source | Complete |
| Project structure | Complete |
| Preliminary register map | Draft |
| Detailed register definitions | Pending |
| Family compatibility review | Pending |
| PMBus core API review | Pending |
| Driver read implementation | Pending |
| Driver write implementation | Pending |
| Kernel module compilation | Pending |
| Hardware validation | Pending |
| Upstream submission | Pending |

## 17. Revision History

| Version | Description |
|---|---|
| 0.1 | Initial preliminary register map and driver requirements |

## 18. Disclaimer

This document is a preliminary engineering reference.

Register definitions, transaction types, data formats,
default values, writable ranges, and device-specific
behavior must be verified against the applicable
device datasheet before implementation.

This document shall not be used as a validated
production programming specification until software
and hardware validation have been completed.
