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
#include <linux/delay.h>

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
enum tps544x28_chip_id { TPS544628, TPS544A28, TPS544B28 };
struct tps_data {
 struct i2c_client *client;
 struct mutex lock;
 enum tps544x28_chip_id chip_id;
};

#define TPS_OCL_CMD 0x46
#define TPS_OCL_MASK 0x1f

/* Inclusive upper code and nominal low-side valley limit in amperes.
 * SLVSHZ5 Table 7-24; SLVSHP9 and SLVSHP8A Table 8-24.
 */
static const u8 ocl_upper[] = { 4, 8, 11, 13, 16, 19, 31 };
static const u8 ocl_amps[][7] = {
 [TPS544628] = { 4, 5, 6, 7, 7, 7, 7 },
 [TPS544A28] = { 4, 7, 10, 13, 13, 13, 13 },
 [TPS544B28] = { 4, 7, 10, 13, 15, 18, 21 },
};

static long tps_ocl_decode(enum tps544x28_chip_id chip, unsigned int word)
{
 unsigned int i, code = word & TPS_OCL_MASK;

 for (i = 0; i < ARRAY_SIZE(ocl_upper); i++)
  if (code <= ocl_upper[i])
   return ocl_amps[chip][i] * 1000L;
 return -EINVAL;
}

/* Select a code inside the device-specific enumeration range. */
static int tps_ocl_encode(enum tps544x28_chip_id chip, long ma)
{
 unsigned int i;

 for (i = 0; i < ARRAY_SIZE(ocl_upper); i++)
  if (ma == ocl_amps[chip][i] * 1000L)
   return i ? ocl_upper[i - 1] + 1 : 4;
 return -EINVAL;
}

static ssize_t iout_oc_fault_limit_available_show(struct device *dev,
                  struct device_attribute *attr, char *buf)
{
 struct tps_data *d = dev_get_drvdata(dev);
 unsigned int i;
 int pos = 0;

 for (i = 0; i < ARRAY_SIZE(ocl_upper); i++) {
  if (i && ocl_amps[d->chip_id][i] == ocl_amps[d->chip_id][i - 1])
   continue;
  pos += sysfs_emit_at(buf, pos, "%s%u", pos ? " " : "",
           ocl_amps[d->chip_id][i] * 1000U);
 }
 return pos + sysfs_emit_at(buf, pos, "\n");
}
static DEVICE_ATTR_RO(iout_oc_fault_limit_available);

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
 if (r->wr != SEND) return -EOPNOTSUPP;
 if (!capable(CAP_SYS_RAWIO)) return -EPERM;
 if (!allow_config_writes && r->cmd != 0x03) return -EPERM;
 ret = kstrtouint(buf, 16, &v);
 if (ret) return ret;
 if ((r->wr == SEND && v != 1) || (r->wr == WORD && v > 0xffff) ||
     ((r->wr == BYTE || r->wr == BLOCK) && v > 0xff)) return -ERANGE;
 /* Reject writes to read-only/reserved bits; all 32 low-bit codes
  * are valid aliases on each device, but decode differently.
  */
 if (r->cmd == TPS_OCL_CMD && (v & ~TPS_OCL_MASK)) return -ERANGE;
 b = v;
 mutex_lock(&d->lock);
 switch (r->wr) {
 case SEND:
  if (r->cmd == 0x15 || r->cmd == 0x16) {
   ret = i2c_smbus_read_byte_data(d->client, 0x78);
   if (ret < 0) break;
   if (!(ret & BIT(6))) { ret = -EBUSY; break; }
  }
  ret = i2c_smbus_write_byte(d->client, r->cmd);
  if (!ret && r->cmd == 0x15) msleep(150);
  break;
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
RAW_ATTR(operation, 0, 0400, raw_show, NULL);
RAW_ATTR(on_off_config, 1, 0400, raw_show, NULL);
RAW_ATTR(clear_faults, 2, 0200, NULL, raw_store);
RAW_ATTR(write_protect, 3, 0400, raw_show, NULL);
RAW_ATTR(store_user_all, 4, 0200, NULL, raw_store);
RAW_ATTR(restore_user_all, 5, 0200, NULL, raw_store);
RAW_ATTR(capability, 6, 0400, raw_show, NULL);
RAW_ATTR(vout_mode, 7, 0400, raw_show, NULL);
RAW_ATTR(vout_command, 8, 0400, raw_show, NULL);
RAW_ATTR(vout_margin_high, 9, 0400, raw_show, NULL);
RAW_ATTR(vout_margin_low, 10, 0400, raw_show, NULL);
RAW_ATTR(vout_transition_rate, 11, 0400, raw_show, NULL);
RAW_ATTR(vout_scale_loop, 12, 0400, raw_show, NULL);
RAW_ATTR(frequency_switch, 13, 0400, raw_show, NULL);
RAW_ATTR(vout_ov_fault_response, 14, 0400, raw_show, NULL);
RAW_ATTR(vout_uv_fault_response, 15, 0400, raw_show, NULL);
RAW_ATTR(iout_oc_fault_limit, 16, 0400, raw_show, NULL);
RAW_ATTR(ton_delay, 17, 0400, raw_show, NULL);
RAW_ATTR(ton_rise, 18, 0400, raw_show, NULL);
RAW_ATTR(toff_delay, 19, 0400, raw_show, NULL);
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
RAW_ATTR(mfr_revision, 31, 0400, raw_show, NULL);
RAW_ATTR(ic_device_id, 32, 0400, raw_show, NULL);
RAW_ATTR(ic_device_rev, 33, 0400, raw_show, NULL);
RAW_ATTR(sys_cfg_user1, 34, 0400, raw_show, NULL);
RAW_ATTR(passkey, 35, 0400, raw_show, NULL);
RAW_ATTR(comp, 36, 0400, raw_show, NULL);
RAW_ATTR(vboot, 37, 0400, raw_show, NULL);
RAW_ATTR(nvm_checksum, 38, 0400, raw_show, NULL);
RAW_ATTR(fusion_id0, 39, 0400, raw_show, NULL);
RAW_ATTR(fusion_id1, 40, 0400, raw_show, NULL);
static struct attribute *raw_attrs[] = {
 &dev_attr_iout_oc_fault_limit_available.attr,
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

/* Function interface: decimal physical units, not raw register values.
 * Tables 7/8-17,20,24,25,27,28,43,45,48 in the three datasheets.
 */
struct tps_option { long value; u8 upper, code; };
static const struct tps_option freq[] = {
 {500000,4,4},{600000,5,5},{800000,6,6},{1000000,8,8},
 {1200000,9,9},{1400000,15,11},
};
static const struct tps_option slew[] = {
 {1625,19,13},{3250,38,26},{6500,77,52},{13000,127,104},
};
static const struct tps_option rise[] = {
 {500,1,1},{1000,3,2},{2000,7,4},{4000,15,8},
};
static const struct tps_option ondelay[] = {{50,0,0},{1000,1,1}};
static const struct tps_option offdelay[] = {{0,0,0},{1000,1,1}};
static const struct tps_option boot[] = {
{400,0,0},{450,1,1},{500,2,2},{550,3,3},{600,4,4},{650,5,5},{700,6,6},{750,7,7},{800,8,8},{850,9,9},{900,10,10},{950,11,11},{1000,12,12},{1050,13,13},{1100,14,14},{1150,15,15},{1200,16,16},{1250,17,17},{1300,18,18},{1500,19,19},{1600,20,20},{1700,21,21},{1800,22,22},{2000,23,23},{2250,24,24},{2500,25,25},{2750,26,26},{3000,27,27},{3300,28,28},{3600,29,29},{4500,30,30},{5000,31,31}
};
static const struct tps_option boolean[] = {{0,0,0},{1,1,1}};
static const struct tps_option protect[] = {{0,0,0},{1,1,1},{2,2,2},{4,4,4}};
static const struct tps_option ramp[] = {{1,0,0},{2,1,1},{3,2,2},{4,3,3}};
struct tps_function { u8 cmd, shift; u16 mask, writable; bool word; const struct tps_option *opts; unsigned int n; };
#define F(cmd,shift,mask,wr,word,table) {cmd,shift,mask,wr,word,table,ARRAY_SIZE(table)}
static const struct tps_function functions[] = {
 F(0x33,0,15,15,true,freq), F(0x27,0,127,127,true,slew),
 F(0x60,0,1,1,true,ondelay), F(0x61,0,15,15,true,rise),
 F(0x64,0,1,1,true,offdelay), F(0x65,0,15,0,true,rise),
 F(0xd5,0,31,31,false,boot), F(0xd1,6,1,0x77,false,boolean),
 F(0xd1,2,1,0x77,false,boolean), F(0xd1,0,1,0x77,false,boolean),
 F(0xd4,0,3,0x1b,false,ramp), F(0xd1,1,1,0x77,false,boolean),
 F(0x01,7,1,0xfc,false,boolean), F(0x01,6,1,0xfc,false,boolean),
 F(0x02,4,1,0x1d,false,boolean), F(0x02,3,1,0x1d,false,boolean),
 F(0x02,2,1,0x1d,false,boolean), F(0x02,0,1,0x1d,false,boolean),
 F(0x10,5,7,0xe0,false,protect), F(0xd4,3,1,0x1b,false,boolean), F(0xd4,4,1,0x1b,false,boolean),
};
static ssize_t function_show(struct device *dev, struct device_attribute *attr, char *buf)
{
 struct tps_data *d = dev_get_drvdata(dev);
 const struct tps_function *f = &functions[to_sensor_dev_attr(attr)->index];
 int ret; unsigned int i, code;
 mutex_lock(&d->lock);
 ret = f->word ? i2c_smbus_read_word_data(d->client,f->cmd) : i2c_smbus_read_byte_data(d->client,f->cmd);
 mutex_unlock(&d->lock);
 if (ret < 0) return ret;
 code = (ret >> f->shift) & f->mask;
 if (f->opts == protect && code != 0 && code != 1 && code != 2 && code != 4) return -EINVAL;
 for (i=0;i<f->n;i++) if (code <= f->opts[i].upper) return sysfs_emit(buf,"%ld\n",f->opts[i].value);
 return -EINVAL;
}
static ssize_t function_available(struct device *dev, struct device_attribute *attr, char *buf)
{
 const struct tps_function *f = &functions[to_sensor_dev_attr(attr)->index];
 unsigned int i; int pos=0;
 for(i=0;i<f->n;i++) pos += sysfs_emit_at(buf,pos,"%s%ld",i?" ":"",f->opts[i].value);
 return pos + sysfs_emit_at(buf,pos,"\n");
}
static ssize_t function_store(struct device *dev, struct device_attribute *attr,const char *buf,size_t count)
{
 struct tps_data *d = dev_get_drvdata(dev);
 const struct tps_function *f = &functions[to_sensor_dev_attr(attr)->index];
 long val; unsigned int i, word; int ret;
 if (!allow_config_writes || !capable(CAP_SYS_RAWIO)) return -EPERM;
 ret=kstrtol(buf,10,&val); if(ret) return ret;
 for(i=0;i<f->n;i++) if(val==f->opts[i].value) break;
 if(i==f->n || !f->writable) return -EINVAL;
 mutex_lock(&d->lock);
 ret=f->word ? i2c_smbus_read_word_data(d->client,f->cmd) : i2c_smbus_read_byte_data(d->client,f->cmd);
 if(ret<0) goto out;
 word=(ret & f->writable & ~(f->mask << f->shift)) | (f->opts[i].code << f->shift);
 ret=f->word ? i2c_smbus_write_word_data(d->client,f->cmd,word) : i2c_smbus_write_byte_data(d->client,f->cmd,word);
 out: mutex_unlock(&d->lock); return ret<0?ret:count;
}
#define FUNC(name,idx) \
 static SENSOR_DEVICE_ATTR(name,0600,function_show,function_store,idx); \
 static SENSOR_DEVICE_ATTR(name##_available,0400,function_available,NULL,idx)
FUNC(switching_frequency_hz,0);
FUNC(voltage_slew_uv_per_us,1);
FUNC(turn_on_delay_us,2);
FUNC(soft_start_us,3);
FUNC(turn_off_delay_us,4);
static SENSOR_DEVICE_ATTR(soft_stop_us,0400,function_show,NULL,5);
static SENSOR_DEVICE_ATTR(boot_voltage_mv,0400,function_show,NULL,6);
static SENSOR_DEVICE_ATTR(boot_voltage_mv_available,0400,function_available,NULL,6);
FUNC(forced_ccm,7);
FUNC(large_lc_mode,8);
FUNC(fixed_ov_fault_enable,9);
FUNC(compensation_ramp,10);
static SENSOR_DEVICE_ATTR(nrsa_low,0400,function_show,NULL,11);
static SENSOR_DEVICE_ATTR(nrsa_low_available,0400,function_available,NULL,11);
FUNC(output_enable,12);
FUNC(soft_off,13);
FUNC(require_start_command,14);
FUNC(respond_to_operation,15);
FUNC(respond_to_control_pin,16);
FUNC(control_pin_immediate_off,17);
FUNC(write_protection_mode,18);
FUNC(sumcomp_override_low,19);
FUNC(sumcomp_override_high,20);
static bool internal_feedback;
module_param(internal_feedback, bool, 0400);
static ssize_t voltage_show(struct device *dev, struct device_attribute *attr, char *buf)
{
 struct tps_data *d = dev_get_drvdata(dev);
 int cmd = to_sensor_dev_attr(attr)->index, ret;
 mutex_lock(&d->lock);
 ret = i2c_smbus_read_word_data(d->client, cmd);
 mutex_unlock(&d->lock);
 if (ret < 0) return ret;
 if (cmd == 0x21) return sysfs_emit(buf, "%d\n", DIV_ROUND_CLOSEST((ret & 0x1fff)*1000,1024));
 return sysfs_emit(buf, "%d\n", DIV_ROUND_CLOSEST(((ret & (cmd == 0x25 ? 0x7ff : 0x3ff))-1024)*10000,1024));
}
static ssize_t voltage_store(struct device *dev, struct device_attribute *attr,const char *buf,size_t count)
{
 struct tps_data *d = dev_get_drvdata(dev);
 int cmd = to_sensor_dev_attr(attr)->index, ret, code, lo, hi;
 long val;
 if (!allow_config_writes || !capable(CAP_SYS_RAWIO)) return -EPERM;
 ret = kstrtol(buf,10,&val); if (ret) return ret;
 mutex_lock(&d->lock);
 if (cmd == 0x21) {
  if (!internal_feedback || val < 350 || val > 5500) { ret=-ERANGE; goto out; }
  ret=i2c_smbus_read_word_data(d->client,0x29); if(ret<0) goto out;
  switch(ret & 15) {case 8: lo=359;hi=922;break;case 4:lo=512;hi=1844;break;case 2:lo=1434;hi=3687;break;case 1:lo=2868;hi=5632;break;default:ret=-EINVAL;goto out;}
  code=DIV_ROUND_CLOSEST(val*1024,1000);
  if(code<lo || code>hi){ret=-ERANGE;goto out;}
 } else {
  if ((cmd==0x25 && (val<0 || val>625)) || (cmd==0x26 && (val>=0 || val< -625))) {ret=-ERANGE;goto out;}
  code=1024+DIV_ROUND_CLOSEST(val*1024,10000L);
  if(cmd==0x26 && code>=1024){ret=-ERANGE;goto out;}
 }
 ret=i2c_smbus_write_word_data(d->client,cmd,code);
 out: mutex_unlock(&d->lock);return ret<0?ret:count;
}
static SENSOR_DEVICE_ATTR(output_voltage_mv,0600,voltage_show,voltage_store,0x21);
static SENSOR_DEVICE_ATTR(margin_high_basis_points,0600,voltage_show,voltage_store,0x25);
static SENSOR_DEVICE_ATTR(margin_low_basis_points,0600,voltage_show,voltage_store,0x26);
static struct attribute *function_attrs[] = {
 &sensor_dev_attr_output_voltage_mv.dev_attr.attr,
 &sensor_dev_attr_margin_high_basis_points.dev_attr.attr,
 &sensor_dev_attr_margin_low_basis_points.dev_attr.attr,
 &sensor_dev_attr_write_protection_mode.dev_attr.attr,
 &sensor_dev_attr_write_protection_mode_available.dev_attr.attr,
 &sensor_dev_attr_sumcomp_override_low.dev_attr.attr,
 &sensor_dev_attr_sumcomp_override_low_available.dev_attr.attr,
 &sensor_dev_attr_sumcomp_override_high.dev_attr.attr,
 &sensor_dev_attr_sumcomp_override_high_available.dev_attr.attr,
 &sensor_dev_attr_switching_frequency_hz.dev_attr.attr,
 &sensor_dev_attr_switching_frequency_hz_available.dev_attr.attr,
 &sensor_dev_attr_voltage_slew_uv_per_us.dev_attr.attr,
 &sensor_dev_attr_voltage_slew_uv_per_us_available.dev_attr.attr,
 &sensor_dev_attr_turn_on_delay_us.dev_attr.attr,
 &sensor_dev_attr_turn_on_delay_us_available.dev_attr.attr,
 &sensor_dev_attr_soft_start_us.dev_attr.attr,
 &sensor_dev_attr_soft_start_us_available.dev_attr.attr,
 &sensor_dev_attr_turn_off_delay_us.dev_attr.attr,
 &sensor_dev_attr_turn_off_delay_us_available.dev_attr.attr,
 &sensor_dev_attr_soft_stop_us.dev_attr.attr,
 &sensor_dev_attr_boot_voltage_mv.dev_attr.attr,
 &sensor_dev_attr_boot_voltage_mv_available.dev_attr.attr,
 &sensor_dev_attr_forced_ccm.dev_attr.attr,
 &sensor_dev_attr_forced_ccm_available.dev_attr.attr,
 &sensor_dev_attr_large_lc_mode.dev_attr.attr,
 &sensor_dev_attr_large_lc_mode_available.dev_attr.attr,
 &sensor_dev_attr_fixed_ov_fault_enable.dev_attr.attr,
 &sensor_dev_attr_fixed_ov_fault_enable_available.dev_attr.attr,
 &sensor_dev_attr_compensation_ramp.dev_attr.attr,
 &sensor_dev_attr_compensation_ramp_available.dev_attr.attr,
 &sensor_dev_attr_nrsa_low.dev_attr.attr,
 &sensor_dev_attr_nrsa_low_available.dev_attr.attr,
 &sensor_dev_attr_output_enable.dev_attr.attr,
 &sensor_dev_attr_output_enable_available.dev_attr.attr,
 &sensor_dev_attr_soft_off.dev_attr.attr,
 &sensor_dev_attr_soft_off_available.dev_attr.attr,
 &sensor_dev_attr_require_start_command.dev_attr.attr,
 &sensor_dev_attr_require_start_command_available.dev_attr.attr,
 &sensor_dev_attr_respond_to_operation.dev_attr.attr,
 &sensor_dev_attr_respond_to_operation_available.dev_attr.attr,
 &sensor_dev_attr_respond_to_control_pin.dev_attr.attr,
 &sensor_dev_attr_respond_to_control_pin_available.dev_attr.attr,
 &sensor_dev_attr_control_pin_immediate_off.dev_attr.attr,
 &sensor_dev_attr_control_pin_immediate_off_available.dev_attr.attr,
 NULL
};
static const struct attribute_group function_group = { .name="functions", .attrs=function_attrs };

static const struct attribute_group *extra_groups[] = { &raw_group, &function_group, NULL };

static long scale_milli(int mantissa, int exponent)
{
 s64 v = (s64)mantissa * 1000;
 if (exponent >= 0) return v * (1LL << exponent);
 return div_s64(v, 1 << -exponent);
}
static umode_t tps_visible(const void *data, enum hwmon_sensor_types type, u32 attr, int channel)
{
 if (type == hwmon_curr && attr == hwmon_curr_crit) return 0644;
 return 0444;
}
static int tps_read(struct device *dev, enum hwmon_sensor_types type, u32 attr, int channel, long *val)
{
 struct tps_data *d = dev_get_drvdata(dev);
 int cmd, ret;
 switch (type) {
 case hwmon_in: cmd = 0x8b; break;
 case hwmon_curr:
  if (attr == hwmon_curr_crit) cmd = TPS_OCL_CMD;
  else if (attr == hwmon_curr_crit_alarm) cmd = 0x78;
  else if (attr == hwmon_curr_input) cmd = 0x8c;
  else return -EOPNOTSUPP;
  break;
 case hwmon_temp: cmd = 0x8d; break;
 default: return -EOPNOTSUPP;
 }
 mutex_lock(&d->lock);
 ret = cmd == 0x78 ? i2c_smbus_read_byte_data(d->client, cmd) :
       i2c_smbus_read_word_data(d->client, cmd);
 mutex_unlock(&d->lock);
 if (ret < 0) return ret;
 if (cmd == TPS_OCL_CMD) {
  *val = tps_ocl_decode(d->chip_id, ret);
  return 0;
 }
 if (cmd == 0x78) {
  *val = !!(ret & BIT(4)); /* Positive OCF, latched until cleared. */
  return 0;
 }
 /* READ_VOUT reports FB voltage when external feedback is selected. */
 if (type == hwmon_in) *val = scale_milli(ret & 0x1fff, -10);
 else *val = scale_milli(sign_extend32(ret & 0x7ff, 10), sign_extend32(ret >> 11, 4));
 return 0;
}
static int tps_write(struct device *dev, enum hwmon_sensor_types type,
       u32 attr, int channel, long val)
{
 struct tps_data *d = dev_get_drvdata(dev);
 int code, ret;

 if (type != hwmon_curr || attr != hwmon_curr_crit || channel)
  return -EOPNOTSUPP;
 if (!capable(CAP_SYS_RAWIO) || !allow_config_writes)
  return -EPERM;
 code = tps_ocl_encode(d->chip_id, val);
 if (code < 0) return code;
 mutex_lock(&d->lock);
 ret = i2c_smbus_write_word_data(d->client, TPS_OCL_CMD, code);
 mutex_unlock(&d->lock);
 return ret;
}
static const struct hwmon_ops tps_ops = {
 .is_visible = tps_visible, .read = tps_read, .write = tps_write
};
static const struct hwmon_channel_info * const tps_info[] = {
 HWMON_CHANNEL_INFO(in, HWMON_I_INPUT),
 HWMON_CHANNEL_INFO(curr, HWMON_C_INPUT | HWMON_C_CRIT | HWMON_C_CRIT_ALARM),
 HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT),
 NULL
};
static const struct hwmon_chip_info tps_chip = { .ops = &tps_ops, .info = tps_info };
static int tps_probe(struct i2c_client *client)
{
 struct tps_data *d;
 struct device *hwmon;
 const char *name;
 enum tps544x28_chip_id chip_id;
 u8 id[I2C_SMBUS_BLOCK_MAX];
 int ret;
 if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE | I2C_FUNC_SMBUS_BYTE_DATA | I2C_FUNC_SMBUS_WORD_DATA | I2C_FUNC_SMBUS_BLOCK_DATA)) return -EOPNOTSUPP;
 ret = i2c_smbus_read_block_data(client, 0x9a, id);
 if (ret < 0) return ret;
 if (ret != 4 || id[0] != 0x54 || id[2] != 0x28 || id[3] != 0) return -ENODEV;
 switch (id[1]) {
 case 0x46: name = "tps544628"; chip_id = TPS544628; break;
 case 0x4a: name = "tps544a28"; chip_id = TPS544A28; break;
 case 0x4b: name = "tps544b28"; chip_id = TPS544B28; break;
 default: return -ENODEV;
 }
 ret = i2c_smbus_read_byte_data(client, 0x20);
 if (ret < 0) return ret;
 if (ret != 0x96) return -EOPNOTSUPP;
 d = devm_kzalloc(&client->dev, sizeof(*d), GFP_KERNEL);
 if (!d) return -ENOMEM;
 d->client = client;
 d->chip_id = chip_id;
 dev_info(&client->dev, "Detected device: %s\n", name);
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
