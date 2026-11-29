// SPDX-License-Identifier: GPL-2.0-only
/* TPS544628 / TPS544A28 / TPS544B28 PMBus hwmon driver.
 * Command map: SLVSHZ5 Aug 2026 table 7-2; SLVSHP9 July 2026
 * and SLVSHP8A June 2026 table 8-2. Raw values use hexadecimal.
 * Standalone hwmon implementation: VOUT_MODE is relative (0x96),
 * while READ_VOUT is absolute. Do not treat VOUT_COMMAND as a
 * generic absolute-voltage regulator control.
 */
#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/hwmon.h>
#include <linux/hwmon-sysfs.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/capability.h>
#include <linux/bitops.h>
#include <linux/math64.h>

enum transfer { NONE, BYTE, WORD, BLOCK, SEND };
struct reg_desc { u8 cmd, rd, wr, rlen, wlen; };
static const struct reg_desc regs[] = {
	{ 0x01, BYTE, BYTE, 0, 0 }, /* OPERATION */
	{ 0x02, BYTE, BYTE, 0, 0 }, /* ON_OFF_CONFIG */
	{ 0x03, NONE, SEND, 0, 0 }, /* CLEAR_FAULTS */
	{ 0x10, BYTE, BYTE, 0, 0 }, /* WRITE_PROTECT */
	{ 0x15, NONE, SEND, 0, 0 }, /* STORE_USER_ALL */
	{ 0x16, NONE, SEND, 0, 0 }, /* RESTORE_USER_ALL */
	{ 0x19, BYTE, NONE, 0, 0 }, /* CAPABILITY */
	{ 0x20, BYTE, NONE, 0, 0 }, /* VOUT_MODE */
	{ 0x21, WORD, WORD, 0, 0 }, /* VOUT_COMMAND */
	{ 0x25, WORD, WORD, 0, 0 }, /* VOUT_MARGIN_HIGH */
	{ 0x26, WORD, WORD, 0, 0 }, /* VOUT_MARGIN_LOW */
	{ 0x27, WORD, WORD, 0, 0 }, /* VOUT_TRANSITION_RATE */
	{ 0x29, WORD, NONE, 0, 0 }, /* VOUT_SCALE_LOOP */
	{ 0x33, WORD, WORD, 0, 0 }, /* FREQUENCY_SWITCH */
	{ 0x41, BYTE, BYTE, 0, 0 }, /* VOUT_OV_FAULT_RESPONSE */
	{ 0x45, BYTE, BYTE, 0, 0 }, /* VOUT_UV_FAULT_RESPONSE */
	{ 0x46, WORD, WORD, 0, 0 }, /* IOUT_OC_FAULT_LIMIT */
	{ 0x60, WORD, WORD, 0, 0 }, /* TON_DELAY */
	{ 0x61, WORD, WORD, 0, 0 }, /* TON_RISE */
	{ 0x64, WORD, WORD, 0, 0 }, /* TOFF_DELAY */
	{ 0x65, WORD, NONE, 0, 0 }, /* TOFF_FALL */
	{ 0x78, BYTE, NONE, 0, 0 }, /* STATUS_BYTE */
	{ 0x79, WORD, NONE, 0, 0 }, /* STATUS_WORD */
	{ 0x7E, BYTE, NONE, 0, 0 }, /* STATUS_CML */
	{ 0x80, BYTE, NONE, 0, 0 }, /* STATUS_MFR_SPECIFIC */
	{ 0x8B, WORD, NONE, 0, 0 }, /* READ_VOUT */
	{ 0x8C, WORD, NONE, 0, 0 }, /* READ_IOUT */
	{ 0x8D, WORD, NONE, 0, 0 }, /* READ_TEMP1 */
	{ 0x98, BYTE, NONE, 0, 0 }, /* PMBUS_REVISION */
	{ 0x99, BLOCK, NONE, 2, 0 }, /* MFR_ID */
	{ 0x9A, BLOCK, NONE, 4, 0 }, /* MFR_MODEL */
	{ 0x9B, BLOCK, BLOCK, 1, 1 }, /* MFR_REVISION */
	{ 0xAD, BLOCK, NONE, 6, 0 }, /* IC_DEVICE_ID */
	{ 0xAE, BLOCK, NONE, 1, 0 }, /* IC_DEVICE_REV */
	{ 0xD1, BYTE, BYTE, 0, 0 }, /* SYS_CFG_USER1 */
	{ 0xD2, BLOCK, BLOCK, 3, 1 }, /* PASSKEY */
	{ 0xD4, BYTE, BYTE, 0, 0 }, /* COMP */
	{ 0xD5, BYTE, BYTE, 0, 0 }, /* VBOOT */
	{ 0xD9, WORD, NONE, 0, 0 }, /* NVM_CHECKSUM */
	{ 0xFC, WORD, NONE, 0, 0 }, /* FUSION_ID0 */
	{ 0xFD, BLOCK, NONE, 6, 0 }, /* FUSION_ID1 */
};
enum tps544x28_chip_id{
    TPS544B28,
    TPS544A28,
    TPS544628,
};
struct tps_data {
    struct i2c_client *client;
    struct mutex lock;
    enum tps544x28_chip_id chip_id;
 };

static ssize_t raw_show(struct device *dev, struct device_attribute *attr, char *buf)
{
 struct tps_data *d = dev_get_drvdata(dev);
 const struct reg_desc *r = &regs[to_sensor_dev_attr(attr)->index];
 u8 b[I2C_SMBUS_BLOCK_MAX];
 int ret, i, pos = 0;
 mutex_lock(&d->lock);
 switch (r->rd) {
 case BYTE: ret = i2c_smbus_read_byte_data(d->client, r->cmd); break;
 case WORD: ret = i2c_smbus_read_word_data(d->client, r->cmd); break;
 case BLOCK: ret = i2c_smbus_read_block_data(d->client, r->cmd, b); break;
 default: ret = -EOPNOTSUPP;
 }
 mutex_unlock(&d->lock);
 if (ret < 0) return ret;
 if (r->rd != BLOCK) return sysfs_emit(buf, "0x%0*x\n", r->rd == BYTE ? 2 : 4, ret);
 if (ret != r->rlen) return -EPROTO;
 for (i = 0; i < ret; i++) pos += sysfs_emit_at(buf, pos, "%s%02x", i ? " " : "", b[i]);
 return pos + sysfs_emit_at(buf, pos, "\n");
}

/* Raw configuration is privileged and opt-in; never write during probe. */
static bool allow_config_writes;
module_param(allow_config_writes, bool, 0600);
MODULE_PARM_DESC(allow_config_writes, "Enable privileged raw configuration writes");
static ssize_t raw_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
 struct tps_data *d = dev_get_drvdata(dev);
 const struct reg_desc *r = &regs[to_sensor_dev_attr(attr)->index];
 unsigned int v;
 u8 b;
 int ret;
 if (!capable(CAP_SYS_RAWIO)) return -EPERM;
 if (!allow_config_writes && r->cmd != 0x03) return -EPERM;
 ret = kstrtouint(buf, 16, &v);
 if (ret) return ret;
 if ((r->wr == SEND && v != 1) || (r->wr == WORD && v > 0xffff) ||
     ((r->wr == BYTE || r->wr == BLOCK) && v > 0xff)) return -ERANGE;
 b = v;
 mutex_lock(&d->lock);
 switch (r->wr) {
 case SEND: ret = i2c_smbus_write_byte(d->client, r->cmd); break;
 case BYTE: ret = i2c_smbus_write_byte_data(d->client, r->cmd, b); break;
 case WORD: ret = i2c_smbus_write_word_data(d->client, r->cmd, v); break;
 case BLOCK: ret = i2c_smbus_write_block_data(d->client, r->cmd, r->wlen, &b); break;
 default: ret = -EOPNOTSUPP;
 }
 mutex_unlock(&d->lock);
 return ret < 0 ? ret : count;
}
#define RAW_ATTR(name, idx, mode, show, store) \
 static SENSOR_DEVICE_ATTR(name, mode, show, store, idx)
RAW_ATTR(operation, 0, 0600, raw_show, raw_store);
RAW_ATTR(on_off_config, 1, 0600, raw_show, raw_store);
RAW_ATTR(clear_faults, 2, 0200, NULL, raw_store);
RAW_ATTR(write_protect, 3, 0600, raw_show, raw_store);
RAW_ATTR(store_user_all, 4, 0200, NULL, raw_store);
RAW_ATTR(restore_user_all, 5, 0200, NULL, raw_store);
RAW_ATTR(capability, 6, 0400, raw_show, NULL);
RAW_ATTR(vout_mode, 7, 0400, raw_show, NULL);
RAW_ATTR(vout_command, 8, 0600, raw_show, raw_store);
RAW_ATTR(vout_margin_high, 9, 0600, raw_show, raw_store);
RAW_ATTR(vout_margin_low, 10, 0600, raw_show, raw_store);
RAW_ATTR(vout_transition_rate, 11, 0600, raw_show, raw_store);
RAW_ATTR(vout_scale_loop, 12, 0400, raw_show, NULL);
RAW_ATTR(frequency_switch, 13, 0600, raw_show, raw_store);
RAW_ATTR(vout_ov_fault_response, 14, 0600, raw_show, raw_store);
RAW_ATTR(vout_uv_fault_response, 15, 0600, raw_show, raw_store);
RAW_ATTR(iout_oc_fault_limit, 16, 0600, raw_show, raw_store);
RAW_ATTR(ton_delay, 17, 0600, raw_show, raw_store);
RAW_ATTR(ton_rise, 18, 0600, raw_show, raw_store);
RAW_ATTR(toff_delay, 19, 0600, raw_show, raw_store);
RAW_ATTR(toff_fall, 20, 0400, raw_show, NULL);
RAW_ATTR(status_byte, 21, 0400, raw_show, NULL);
RAW_ATTR(status_word, 22, 0400, raw_show, NULL);
RAW_ATTR(status_cml, 23, 0400, raw_show, NULL);
RAW_ATTR(status_mfr_specific, 24, 0400, raw_show, NULL);
RAW_ATTR(read_vout, 25, 0400, raw_show, NULL);
RAW_ATTR(read_iout, 26, 0400, raw_show, NULL);
RAW_ATTR(read_temp1, 27, 0400, raw_show, NULL);
RAW_ATTR(pmbus_revision, 28, 0400, raw_show, NULL);
RAW_ATTR(mfr_id, 29, 0400, raw_show, NULL);
RAW_ATTR(mfr_model, 30, 0400, raw_show, NULL);
RAW_ATTR(mfr_revision, 31, 0600, raw_show, raw_store);
RAW_ATTR(ic_device_id, 32, 0400, raw_show, NULL);
RAW_ATTR(ic_device_rev, 33, 0400, raw_show, NULL);
RAW_ATTR(sys_cfg_user1, 34, 0600, raw_show, raw_store);
RAW_ATTR(passkey, 35, 0600, raw_show, raw_store);
RAW_ATTR(comp, 36, 0600, raw_show, raw_store);
RAW_ATTR(vboot, 37, 0600, raw_show, raw_store);
RAW_ATTR(nvm_checksum, 38, 0400, raw_show, NULL);
RAW_ATTR(fusion_id0, 39, 0400, raw_show, NULL);
RAW_ATTR(fusion_id1, 40, 0400, raw_show, NULL);
static struct attribute *raw_attrs[] = {
	&sensor_dev_attr_operation.dev_attr.attr,
	&sensor_dev_attr_on_off_config.dev_attr.attr,
	&sensor_dev_attr_clear_faults.dev_attr.attr,
	&sensor_dev_attr_write_protect.dev_attr.attr,
	&sensor_dev_attr_store_user_all.dev_attr.attr,
	&sensor_dev_attr_restore_user_all.dev_attr.attr,
	&sensor_dev_attr_capability.dev_attr.attr,
	&sensor_dev_attr_vout_mode.dev_attr.attr,
	&sensor_dev_attr_vout_command.dev_attr.attr,
	&sensor_dev_attr_vout_margin_high.dev_attr.attr,
	&sensor_dev_attr_vout_margin_low.dev_attr.attr,
	&sensor_dev_attr_vout_transition_rate.dev_attr.attr,
	&sensor_dev_attr_vout_scale_loop.dev_attr.attr,
	&sensor_dev_attr_frequency_switch.dev_attr.attr,
	&sensor_dev_attr_vout_ov_fault_response.dev_attr.attr,
	&sensor_dev_attr_vout_uv_fault_response.dev_attr.attr,
	&sensor_dev_attr_iout_oc_fault_limit.dev_attr.attr,
	&sensor_dev_attr_ton_delay.dev_attr.attr,
	&sensor_dev_attr_ton_rise.dev_attr.attr,
	&sensor_dev_attr_toff_delay.dev_attr.attr,
	&sensor_dev_attr_toff_fall.dev_attr.attr,
	&sensor_dev_attr_status_byte.dev_attr.attr,
	&sensor_dev_attr_status_word.dev_attr.attr,
	&sensor_dev_attr_status_cml.dev_attr.attr,
	&sensor_dev_attr_status_mfr_specific.dev_attr.attr,
	&sensor_dev_attr_read_vout.dev_attr.attr,
	&sensor_dev_attr_read_iout.dev_attr.attr,
	&sensor_dev_attr_read_temp1.dev_attr.attr,
	&sensor_dev_attr_pmbus_revision.dev_attr.attr,
	&sensor_dev_attr_mfr_id.dev_attr.attr,
	&sensor_dev_attr_mfr_model.dev_attr.attr,
	&sensor_dev_attr_mfr_revision.dev_attr.attr,
	&sensor_dev_attr_ic_device_id.dev_attr.attr,
	&sensor_dev_attr_ic_device_rev.dev_attr.attr,
	&sensor_dev_attr_sys_cfg_user1.dev_attr.attr,
	&sensor_dev_attr_passkey.dev_attr.attr,
	&sensor_dev_attr_comp.dev_attr.attr,
	&sensor_dev_attr_vboot.dev_attr.attr,
	&sensor_dev_attr_nvm_checksum.dev_attr.attr,
	&sensor_dev_attr_fusion_id0.dev_attr.attr,
	&sensor_dev_attr_fusion_id1.dev_attr.attr,
	NULL
};
static const struct attribute_group raw_group = { .name = "registers", .attrs = raw_attrs };
static const struct attribute_group *extra_groups[] = { &raw_group, NULL };

static long scale_milli(int mantissa, int exponent)
{
 s64 v = (s64)mantissa * 1000;
 if (exponent >= 0) return v * (1LL << exponent);
 return div_s64(v, 1 << -exponent);
}
static umode_t tps_visible(const void *data, enum hwmon_sensor_types type, u32 attr, int channel)
{
 return 0444;
}
static int tps_read(struct device *dev, enum hwmon_sensor_types type, u32 attr, int channel, long *val)
{
 struct tps_data *d = dev_get_drvdata(dev);
 int cmd, ret;
 switch (type) {
 case hwmon_in: cmd = 0x8b; break;
 case hwmon_curr: cmd = 0x8c; break;
 case hwmon_temp: cmd = 0x8d; break;
 default: return -EOPNOTSUPP;
 }
 mutex_lock(&d->lock);
 ret = i2c_smbus_read_word_data(d->client, cmd);
 mutex_unlock(&d->lock);
 if (ret < 0) return ret;
 /* READ_VOUT reports FB voltage when external feedback is selected. */
 if (type == hwmon_in) *val = scale_milli(ret & 0x1fff, -10);
 else *val = scale_milli(sign_extend32(ret & 0x7ff, 10), sign_extend32(ret >> 11, 4));
 return 0;
}
static const struct hwmon_ops tps_ops = { .is_visible = tps_visible, .read = tps_read };
static const struct hwmon_channel_info * const tps_info[] = {
 HWMON_CHANNEL_INFO(in, HWMON_I_INPUT),
 HWMON_CHANNEL_INFO(curr, HWMON_C_INPUT),
 HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT),
 NULL
};
static const struct hwmon_chip_info tps_chip = { .ops = &tps_ops, .info = tps_info };
static int tps_probe(struct i2c_client *client)
{
 struct tps_data *d;
 struct device *hwmon;
 const char *name;
 u8 id[I2C_SMBUS_BLOCK_MAX];
 int ret;
 if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE | I2C_FUNC_SMBUS_BYTE_DATA | I2C_FUNC_SMBUS_WORD_DATA | I2C_FUNC_SMBUS_BLOCK_DATA)) return -EOPNOTSUPP;
 ret = i2c_smbus_read_block_data(client, 0x9a, id);
 if (ret < 0) return ret;
 if (ret != 4 || id[0] != 0x54 || id[2] != 0x28 || id[3] != 0) return -ENODEV;
 switch (id[1]) {
 case 0x46: 
    name = "tps544628";
    d->chip_id = TPS544628; 
    break;
 case 0x4a: 
    name = "tps544a28"; 
    d->chip_id = TPS544A28;
    break;
 case 0x4b: 
    name = "tps544b28";
    d->chip_id = TPS544B28;
    break;
 default: return -ENODEV;
 }
 dev_info(&client->dev, "Detected device: %s\n", name);
 ret = i2c_smbus_read_byte_data(client, 0x20);
 if (ret < 0) return ret;
 if (ret != 0x96) return -EOPNOTSUPP;
 d = devm_kzalloc(&client->dev, sizeof(*d), GFP_KERNEL);
 if (!d) return -ENOMEM;
 d->client = client;
 mutex_init(&d->lock);
 hwmon = devm_hwmon_device_register_with_info(&client->dev, name, d, &tps_chip, extra_groups);
 return PTR_ERR_OR_ZERO(hwmon);
}
static const struct i2c_device_id tps_ids[] = {
 { "tps544x28", 0 }, { "tps544628", 0 }, { "tps544a28", 0 }, { "tps544b28", 0 }, { }
};
MODULE_DEVICE_TABLE(i2c, tps_ids);
static const struct of_device_id tps_of_match[] = {
 { .compatible = "ti,tps544628" }, { .compatible = "ti,tps544a28" }, { .compatible = "ti,tps544b28" }, { }
};
MODULE_DEVICE_TABLE(of, tps_of_match);
static struct i2c_driver tps_driver = {
 .driver = { .name = "tps544x28", .of_match_table = tps_of_match },
 .probe = tps_probe, .id_table = tps_ids,
};
module_i2c_driver(tps_driver);
MODULE_DESCRIPTION("TI TPS544x28 PMBus hwmon driver");
MODULE_LICENSE("GPL");
