# TPS544x28 Linux Driver

Development version — private engineering review only. Not hardware validated or ready for production deployment.

## 1. Overview

Standalone Linux I2C/SMBus hwmon driver for TI TPS544628 (6 A), TPS544A28 (12 A), and TPS544B28 (20 A). The driver exposes physical-unit configuration interfaces, telemetry, and hexadecimal register diagnostics. It is not integrated with the Linux PMBus core. The command map contains 41 entries. The implementation uses device-specific OCP tables and shared function tables for other settings.

## 2. Repository layout

```text
TPS544x28-linux-driver/
├── README.md
└── driver/
    ├── Makefile
    └── tps544x28.c
```

Keep restricted datasheets and development material private. Review disclosure permissions before upstream submission.

## 3. Build and static analysis

For Ubuntu 24.04 with the development kernel 6.8.0-1070-azure:

```bash
sudo apt install build-essential kmod sparse linux-headers-$(uname -r)
cd driver
make KDIR=/usr/src/linux-headers-$(uname -r) clean
make KDIR=/usr/src/linux-headers-$(uname -r) W=1 C=2
modinfo ./tps544x28.ko
```

The Makefile must build `obj-m += tps544x28.o` using the kernel external-module build system. Use matching kernel headers. Missing BTF generation due to unavailable vmlinux is not itself a compilation failure. Build success does not establish electrical correctness. Do not load the module in Codespaces merely to test hardware access.

## 4. Hardware binding (lab only)

Use a verified I2C bus and 7-bit device address on a dedicated test board. Do not bind if another driver owns the device. Example placeholders below must be replaced with actual board values. Load read-only first:

```bash
sudo insmod ./tps544x28.ko
# Set BUS and ADDR to verified board values before executing:
printf 'tps544x28 %s\n' "$ADDR" | sudo tee /sys/bus/i2c/devices/i2c-$BUS/new_device
for h in /sys/class/hwmon/hwmon*; do
    printf '%s: ' "$h"; cat "$h/name"
done
# Set H to the matching hwmon directory, checking its device symlink.
```

Probe reads MFR_MODEL (0x9A) and requires a four-byte response matching `54 46 28 00`, `54 4a 28 00`, or `54 4b 28 00` respectively. It also requires VOUT_MODE (0x20) = 0x96. These are implementation assumptions requiring hardware verification. Probe does not write configuration. I2C aliases: tps544x28, tps544628, tps544a28, tps544b28. OF match strings: ti,tps544628, ti,tps544a28, ti,tps544b28 (no validated binding schema supplied).

## 5. Permissions and safety

`allow_config_writes` defaults to false; configuration writes require this parameter and CAP_SYS_RAWIO. CLEAR_FAULTS requires CAP_SYS_RAWIO but is exempt from the parameter. `internal_feedback` defaults to false and is a load-time assertion, not automatic board detection. Do not enable it without verifying the feedback topology. Most custom attributes are root-only. Use `sudo tee` rather than `sudo echo ... > file`.

The examples below document the interface, not approved hardware test settings. Verify board limits, datasheet encoding, output state, and load before enabling writes. No automatic rollback or write readback is implemented. Configuration writes can alter live power rails.

## 6. Telemetry and OCP

| Attribute (relative to H) | Command | Unit | Access |
|---|---|---|---|
| in1_input | 0x8B | mV | R |
| curr1_input | 0x8C | mA | R |
| temp1_input | 0x8D | millidegrees Celsius | R |
| curr1_crit | 0x46 | mA | RW |
| curr1_crit_alarm | 0x78 bit 4 | 0/1 | R |
| registers/iout_oc_fault_limit_available | 0x46 | mA | R |

Check the actual hwmon filenames on the target kernel. READ_VOUT may report FB voltage in external-feedback mode. OCP is nominal low-side valley current, not average load trip current.

| Device | Available OCP settings (mA) | Selected decimal codes |
|---|---|---|
| TPS544628 | 4000, 5000, 6000, 7000 | 4, 5, 9, 12 |
| TPS544A28 | 4000, 7000, 10000, 13000 | 4, 5, 9, 12 |
| TPS544B28 | 4000, 7000, 10000, 13000, 15000, 18000, 21000 | 4, 5, 9, 12, 14, 17, 20 |

```bash
sudo cat "$H/registers/iout_oc_fault_limit_available"
# TPS544B28 example only, after write authorization and board review:
echo 18000 | sudo tee "$H/curr1_crit"
sudo cat "$H/curr1_crit"
```

## 7. Function interface

All paths in this table are under `$H/functions/`. Inputs are decimal integers, not hexadecimal. Listed options describe the current code, not independently verified silicon behavior. Except where noted, each table-driven attribute has a matching `_available` file. Unsupported values return EINVAL. The table-driven writer uses a mutex-protected read-modify-write and a writable mask; bits outside the writable mask are cleared, not preserved.

| Attribute | Register | Access | Values / units |
|---|---|---|---|
| switching_frequency_hz | 0x33 | RW | 500000, 600000, 800000, 1000000, 1200000, 1400000 Hz |
| voltage_slew_uv_per_us | 0x27 | RW | 1625, 3250, 6500, 13000 µV/µs |
| turn_on_delay_us | 0x60 | RW | 50, 1000 µs |
| soft_start_us | 0x61 | RW | 500, 1000, 2000, 4000 µs |
| turn_off_delay_us | 0x64 | RW | 0, 1000 µs |
| soft_stop_us | 0x65 | R | 500, 1000, 2000, 4000 µs; no available file |
| boot_voltage_mv | 0xD5 | R | DAC target table; not necessarily rail voltage |
| forced_ccm | 0xD1 bit 6 | RW | 0/1 |
| large_lc_mode | 0xD1 bit 2 | RW | 0/1 |
| fixed_ov_fault_enable | 0xD1 bit 0 | RW | 0/1 |
| nrsa_low | 0xD1 bit 1 | R | 0/1 |
| compensation_ramp | 0xD4 bits 1:0 | RW | 1, 2, 3, 4 |
| sumcomp_override_low | 0xD4 bit 3 | RW | 0/1 |
| sumcomp_override_high | 0xD4 bit 4 | RW | 0/1 |
| output_enable | 0x01 bit 7 | RW | 0/1; actual output depends on configuration and pins |
| soft_off | 0x01 bit 6 | RW | 0/1 |
| require_start_command | 0x02 bit 4 | RW | 0/1 |
| respond_to_operation | 0x02 bit 3 | RW | 0/1 |
| respond_to_control_pin | 0x02 bit 2 | RW | 0/1 |
| control_pin_immediate_off | 0x02 bit 0 | RW | 0/1 |
| write_protection_mode | 0x10 bits 7:5 | RW | 0, 1, 2, 4 (field codes, not raw bytes) |
| output_voltage_mv | 0x21 | RW | mV; conditional, no available file |
| margin_high_basis_points | 0x25 | RW | 0 to 625; no available file |
| margin_low_basis_points | 0x26 | RW | -625 to -1; quantization may reject near-zero values; no available file |

### Switching frequency example

```bash
sudo cat "$H/functions/switching_frequency_hz_available"
# Only after authorization and hardware review:
echo 500000 | sudo tee "$H/functions/switching_frequency_hz"
sudo cat "$H/functions/switching_frequency_hz"
sudo cat "$H/registers/frequency_switch"
```

The current table maps 500000 Hz to decimal 4 (0x0004). Other selected codes: 600 kHz = 5, 800 kHz = 6, 1000 kHz = 8, 1200 kHz = 9, 1400 kHz = 11. The driver rejects unsupported frequencies rather than rounding.

### Voltage and margin limitations

VOUT_MODE is relative. The current implementation computes VOUT_COMMAND as round(mV × 1024 / 1000) and checks VOUT_SCALE_LOOP low-nibble-dependent limits. Writes require internal_feedback=true and a requested range of 350–5500 mV, further restricted by the scale code. This conversion is provisional and must not be treated as a verified absolute rail-voltage control. External divider support is absent. Margin uses basis points (100 = 1%), with an implementation-imposed ±6.25% limit and quantization. Margin-low signed rounding needs review. Readback does not verify the actual rail voltage.

## 8. Raw register diagnostics

Under `$H/registers/`, byte and word reads are hexadecimal; block reads are space-separated hexadecimal bytes. All ordinary raw attributes are read-only. The three send-byte commands accept `1` as a trigger, not a register payload.

| Command | Attribute | Read format | Access |
|---|---|---|---|
| 0x01 | operation | BYTE | R |
| 0x02 | on_off_config | BYTE | R |
| 0x03 | clear_faults | NONE | Trigger |
| 0x10 | write_protect | BYTE | R |
| 0x15 | store_user_all | NONE | Trigger |
| 0x16 | restore_user_all | NONE | Trigger |
| 0x19 | capability | BYTE | R |
| 0x20 | vout_mode | BYTE | R |
| 0x21 | vout_command | WORD | R |
| 0x25 | vout_margin_high | WORD | R |
| 0x26 | vout_margin_low | WORD | R |
| 0x27 | vout_transition_rate | WORD | R |
| 0x29 | vout_scale_loop | WORD | R |
| 0x33 | frequency_switch | WORD | R |
| 0x41 | vout_ov_fault_response | BYTE | R |
| 0x45 | vout_uv_fault_response | BYTE | R |
| 0x46 | iout_oc_fault_limit | WORD | R |
| 0x60 | ton_delay | WORD | R |
| 0x61 | ton_rise | WORD | R |
| 0x64 | toff_delay | WORD | R |
| 0x65 | toff_fall | WORD | R |
| 0x78 | status_byte | BYTE | R |
| 0x79 | status_word | WORD | R |
| 0x7E | status_cml | BYTE | R |
| 0x80 | status_mfr_specific | BYTE | R |
| 0x8B | read_vout | WORD | R |
| 0x8C | read_iout | WORD | R |
| 0x8D | read_temp1 | WORD | R |
| 0x98 | pmbus_revision | BYTE | R |
| 0x99 | mfr_id | BLOCK | R |
| 0x9A | mfr_model | BLOCK | R |
| 0x9B | mfr_revision | BLOCK | R |
| 0xAD | ic_device_id | BLOCK | R |
| 0xAE | ic_device_rev | BLOCK | R |
| 0xD1 | sys_cfg_user1 | BYTE | R |
| 0xD2 | passkey | BLOCK | R |
| 0xD4 | comp | BYTE | R |
| 0xD5 | vboot | BYTE | R |
| 0xD9 | nvm_checksum | WORD | R |
| 0xFC | fusion_id0 | WORD | R |
| 0xFD | fusion_id1 | BLOCK | R |

## 9. Fault and NVM operations

`registers/clear_faults`, `registers/store_user_all`, and `registers/restore_user_all` are write-only triggers. Store and restore require STATUS_BYTE bit 6 to be set (driver's OFF check); store waits 150 ms after a successful send. This is not a complete NVM safety procedure: completion polling, endurance management, address-change handling, and post-restore validation are absent. Do not exercise NVM commands until the procedure is reviewed against the device documentation. Clearing faults can remove diagnostic evidence.

## 10. Validation checklist and known gaps

- [ ] Build the exact source revision on the target kernel with W=1 and sparse C=2.
- [ ] Verify all three MFR_MODEL responses and VOUT_MODE.
- [ ] Compare every function encoding and alias against each datasheet; test encode/decode round trips and invalid values.
- [ ] Verify telemetry against instruments, including external feedback and current scaling.
- [ ] Review reserved-bit handling, compensation override priority, voltage and margin arithmetic, and hardware write protection.
- [ ] Verify read-only behavior and permissions; then test approved volatile writes on a controlled lab board.
- [ ] Review NVM operations separately before testing permanent changes.

Missing or incomplete: writable VBOOT and NRSA, decoded OV/UV fault response, PASSKEY operations, address configuration, external feedback conversion, comprehensive status decoding, automated unit tests, and PMBus core integration. The 41-command map does not imply full function coverage. No independent datasheet verification or hardware validation is claimed by this README.

## 11. Reference documents

Source comments identify SLVSHZ5 (August 2026), SLVSHP9 (July 2026), and SLVSHP8A (June 2026). Use authorized copies for verification. The C source declares GPL-2.0-only; upstream readiness and disclosure clearance remain separate review items.

