// SPDX-License-Identifier: GPL-2.0
/*
 * AW96103 capacitive proximity sensors on the Acer M3.
 * Register protocol from the Awinic AW96103 V1.5 datasheet.
 */

#include <linux/unaligned.h>
#include <linux/aw9610x.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#include "aw96103-default-config.h"

#define AW_REG_SCANCTRL		0x0000
#define AW_REG_AFE_OFFSET	0x0014
#define AW_REG_STATUS		0x0090
#define AW_REG_SAT_STATUS	0x0094
#define AW_REG_BASELINE_FILTER	0x00a8
#define AW_REG_DIFF		0x0240
#define AW_REG_REVISION		0x0410
#define AW_REG_COMMAND		0xf008
#define AW_REG_IRQ_SOURCE	0xf080
#define AW_REG_IRQ_ENABLE	0xf084
#define AW_REG_OSC_CONTROL	0xff00
#define AW_REG_RESET		0xff0c
#define AW_REG_CHIP_ID		0xff10

#define AW_OSC_ENABLE		1
#define AW_IRQ_INITIALIZED	BIT(0)
#define AW_IRQ_NEAR_FAR		(BIT(1) | BIT(2))
#define AW_IRQ_SATURATION	BIT(7)
#define AW_PROX_SHIFT		24
#define AW_CHIP_ID		0xa961
#define AW_CHIPID_FAILED	201
#define AW_REVISION_A		0x03000b00
#define AW_SENSOR_COUNT		3
#define AW_CHANNEL_COUNT	3
#define AW_CHIP_ID_ATTEMPTS	3
#define AW_I2C_ATTEMPTS		5

#define AW_SCAN_CHANNELS	GENMASK(5, 0)
#define AW_SCAN_AOT_SHIFT	8
#define AW_DIAG_CHANNEL_COUNT	6
#define AW_AFE_STRIDE		0x14
#define AW_DIFF_FRAC_BITS	10
#define AW_AFE_COARSE_FF	900
#define AW_AFE_FINE_FF		13
#define AW_BASELINE_STRIDE	0x3c
#define AW_FILTER_SATURATION	GENMASK(8, 2)
#define AW_FILTER_VALUE_MASK	GENMASK(29, 0)

#define AW_FW_START_DELAY_MS	5000
#define AW_FW_HEADER_SIZE	60
#define AW_FW_RECORDS_OFFSET	(AW_FW_HEADER_SIZE + sizeof(u32))
#define AW_FW_RECORD_SIZE	6
#define AW_FW_HEADER_VERSION	0x01000000

enum aw96103_mode {
	AW_MODE_OFF,
	AW_MODE_ACTIVE,
	AW_MODE_SLEEP,
	AW_MODE_DEEP_SLEEP,
};

struct aw96103 {
	struct delayed_work config_work;
	struct completion firmware_done;
	struct mutex config_lock;
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input[AW_CHANNEL_COUNT];
	char firmware_name[sizeof("aw9610x_0.bin")];
	u32 channels;
	u32 sensor;
	u32 baseline[AW_DIAG_CHANNEL_COUNT];
	unsigned long saturation_channels;
	bool saturation_pending;
	bool saturation_enabled;
	bool using_firmware;
	int irq;
	unsigned int near;
	enum aw96103_mode mode;
};

static int aw96103_read_channels(struct aw96103 *chip, unsigned int reg,
				  unsigned int stride, unsigned int *values)
{
	unsigned int i;
	int ret = -ENODEV;

	mutex_lock(&chip->config_lock);
	if (chip->mode != AW_MODE_OFF) {
		for (i = 0; i < AW_DIAG_CHANNEL_COUNT; i++) {
			ret = regmap_read(chip->regmap, reg + i * stride, &values[i]);
			if (ret)
				break;
		}
	}
	mutex_unlock(&chip->config_lock);

	return ret;
}

static ssize_t aw9610x_diff_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct aw96103 *chip = dev_get_drvdata(dev);
	unsigned int values[AW_DIAG_CHANNEL_COUNT], i;
	ssize_t len = 0;
	int ret;

	ret = aw96103_read_channels(chip, AW_REG_DIFF, sizeof(u32), values);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(values); i++)
		len += scnprintf(buf + len, PAGE_SIZE - len, "DIFF_CH%u = %d\n",
				 i, (s32)values[i] / (1 << AW_DIFF_FRAC_BITS));

	return len;
}

static ssize_t aw9610x_parasitic_data_show(struct device *dev,
					 struct device_attribute *attr, char *buf)
{
	struct aw96103 *chip = dev_get_drvdata(dev);
	unsigned int values[AW_DIAG_CHANNEL_COUNT], i, capacitance;
	ssize_t len = 0;
	int ret;

	ret = aw96103_read_channels(chip, AW_REG_AFE_OFFSET, AW_AFE_STRIDE, values);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(values); i++) {
		capacitance = (values[i] >> 24) * AW_AFE_COARSE_FF +
			((values[i] >> 16) & 0xff) * AW_AFE_FINE_FF;
		len += scnprintf(buf + len, PAGE_SIZE - len,
				 "PARASITIC_DATA_CH%u = %u.%u pf\n",
				 i, capacitance / 1000, capacitance % 1000);
	}

	return len;
}

static ssize_t aw9610x_chip_info_get(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct aw96103 *chip = dev_get_drvdata(dev);
	unsigned int id, irq_enable, revision;
	int ret = -ENODEV;

	mutex_lock(&chip->config_lock);
	if (chip->mode != AW_MODE_OFF) {
		ret = regmap_read(chip->regmap, AW_REG_CHIP_ID, &id);
		if (!ret)
			ret = regmap_read(chip->regmap, AW_REG_IRQ_ENABLE, &irq_enable);
		if (!ret)
			ret = regmap_read(chip->regmap, AW_REG_REVISION, &revision);
	}
	mutex_unlock(&chip->config_lock);
	if (ret)
		return ret;

	/* Keep the stock factory interface's version string. */
	return scnprintf(buf, PAGE_SIZE,
			 "sar%u , driver version v1.1.0\n"
			 "The driver supports UI\n"
			 "chipid is 0x%08x\n"
			 "REG_HOSTIRQEN is 0x%08x\n"
			 "chip_name:%s bin_prase_chip_name:AW96103\n",
			 chip->sensor, id, irq_enable,
			 revision == AW_REVISION_A ? "AW9610XA" : "AW9610X");
}

static ssize_t aw9610x_aot_cali_set(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct aw96103 *chip = dev_get_drvdata(dev);
	unsigned int trigger, scanctl;
	int ret;

	ret = kstrtouint(buf, 10, &trigger);
	if (ret)
		return ret;
	if (!trigger)
		return count;

	mutex_lock(&chip->config_lock);
	ret = chip->mode != AW_MODE_OFF ?
		regmap_read(chip->regmap, AW_REG_SCANCTRL, &scanctl) : -ENODEV;
	if (!ret) {
		unsigned int mask = AW_SCAN_CHANNELS << AW_SCAN_AOT_SHIFT;
		unsigned int channels = scanctl & AW_SCAN_CHANNELS;

		/* Rewrite the command bits even if an earlier tune is pending. */
		ret = regmap_write(chip->regmap, AW_REG_SCANCTRL,
				   (scanctl & ~mask) | (channels << AW_SCAN_AOT_SHIFT));
	}
	mutex_unlock(&chip->config_lock);

	if (ret)
		return ret;

	return count;
}

static int aw96103_set_mode(struct aw96103 *chip, enum aw96103_mode mode)
{
	unsigned int value;
	int ret;

	lockdep_assert_held(&chip->config_lock);

	if (chip->mode == AW_MODE_OFF)
		return -ENODEV;
	if (chip->mode == mode)
		return 0;

	if (mode == AW_MODE_DEEP_SLEEP) {
		ret = regmap_read(chip->regmap, AW_REG_REVISION, &value);
		if (ret)
			return ret;
		if (value != AW_REVISION_A)
			return -EOPNOTSUPP;
	}
	if (chip->mode == AW_MODE_DEEP_SLEEP) {
		ret = regmap_write(chip->regmap, AW_REG_OSC_CONTROL, AW_OSC_ENABLE);
		if (ret)
			return ret;
	}

	if (chip->mode == AW_MODE_ACTIVE) {
		disable_irq(chip->irq);
		ret = regmap_read(chip->regmap, AW_REG_IRQ_SOURCE, &value);
		if (ret)
			goto enable;
	}

	ret = regmap_write(chip->regmap, AW_REG_COMMAND, mode);
	if (ret)
		goto enable;

	chip->mode = mode;
enable:
	if (chip->mode == AW_MODE_ACTIVE)
		enable_irq(chip->irq);
	return ret;
}

static ssize_t aw9610x_operation_mode_get(struct device *dev,
					 struct device_attribute *attr,
					 char *buf)
{
	struct aw96103 *chip = dev_get_drvdata(dev);
	static const char *const names[] = {
		[AW_MODE_OFF] = "Unconfirmed",
		[AW_MODE_ACTIVE] = "Active",
		[AW_MODE_SLEEP] = "Sleep",
		[AW_MODE_DEEP_SLEEP] = "DeepSleep",
	};
	enum aw96103_mode mode;

	mutex_lock(&chip->config_lock);
	mode = chip->mode;
	mutex_unlock(&chip->config_lock);
	return scnprintf(buf, PAGE_SIZE, "operation mode: %s\n", names[mode]);
}

static ssize_t aw9610x_operation_mode_set(struct device *dev,
					 struct device_attribute *attr,
					 const char *buf, size_t count)
{
	struct aw96103 *chip = dev_get_drvdata(dev);
	unsigned int mode;
	int ret;

	ret = kstrtouint(buf, 10, &mode);
	if (ret)
		return ret;
	if (mode < AW_MODE_ACTIVE || mode > AW_MODE_DEEP_SLEEP)
		return -EINVAL;

	mutex_lock(&chip->config_lock);
	ret = aw96103_set_mode(chip, mode);
	mutex_unlock(&chip->config_lock);
	return ret ?: count;
}

/*
 * The IRQ thread owns the saved filters during scanning. A sysfs write
 * holds config_lock and drains that thread before changing the filters.
 */
static int aw9610x_saturat_release_handle(struct aw96103 *chip,
					 unsigned int near,
					 bool scan_saturation)
{
	unsigned int channel, saturated = 0, saved;
	int ret;

	if (scan_saturation) {
		ret = regmap_read(chip->regmap, AW_REG_SAT_STATUS, &saturated);
		if (ret)
			return ret;
	}

	for (channel = 0; channel < AW_DIAG_CHANNEL_COUNT; channel++) {
		unsigned int reg = AW_REG_BASELINE_FILTER +
				   channel * AW_BASELINE_STRIDE;
		unsigned long bit = BIT(channel);

		if (saturated & bit) {
			if (chip->saturation_channels & bit)
				continue;

			ret = regmap_read(chip->regmap, reg, &saved);
			if (ret)
				return ret;
			ret = regmap_write(chip->regmap, reg,
					   (saved | AW_FILTER_SATURATION) &
					   AW_FILTER_VALUE_MASK);
			if (ret)
				return ret;

			chip->baseline[channel] = saved;
			chip->saturation_channels |= bit;
		} else if ((chip->saturation_channels & bit) && !(near & bit)) {
			ret = regmap_write(chip->regmap, reg, chip->baseline[channel]);
			if (ret)
				return ret;
			chip->saturation_channels &= ~bit;
		}
	}

	return 0;
}

static ssize_t aw9610x_get_satu(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct aw96103 *chip = dev_get_drvdata(dev);
	bool enabled;

	mutex_lock(&chip->config_lock);
	enabled = chip->saturation_enabled;
	mutex_unlock(&chip->config_lock);

	return scnprintf(buf, PAGE_SIZE, "satu_ralease function %s! the flag = %d\n",
			 enabled ? "is supporting" : "unsupport", enabled);
}

static ssize_t aw9610x_set_satu(struct device *dev,
			       struct device_attribute *attr, const char *buf,
			       size_t count)
{
	struct aw96103 *chip = dev_get_drvdata(dev);
	unsigned int enable, revision, status;
	bool active;
	int ret;

	ret = kstrtouint(buf, 10, &enable);
	if (ret)
		return ret;

	mutex_lock(&chip->config_lock);
	if (chip->mode == AW_MODE_OFF) {
		ret = -ENODEV;
		goto unlock;
	}
	active = chip->mode == AW_MODE_ACTIVE;
	if (enable) {
		if (chip->mode == AW_MODE_DEEP_SLEEP)
			goto unlock;
		ret = regmap_read(chip->regmap, AW_REG_REVISION, &revision);
		if (ret)
			goto unlock;
		enable = revision != AW_REVISION_A;
	}

	if (active)
		disable_irq(chip->irq);
	if (enable && active && chip->saturation_pending) {
		chip->saturation_enabled = true;
		ret = regmap_read(chip->regmap, AW_REG_STATUS, &status);
		if (!ret)
			ret = aw9610x_saturat_release_handle(chip,
							    status >> AW_PROX_SHIFT,
							    true);
		chip->saturation_pending = ret != 0;
	} else if (!enable && chip->saturation_channels) {
		ret = aw9610x_saturat_release_handle(chip, 0, false);
	}
	if (!ret)
		chip->saturation_enabled = enable;
	if (active)
		enable_irq(chip->irq);
unlock:
	mutex_unlock(&chip->config_lock);
	return ret ?: count;
}

static DEVICE_ATTR(diff, 0664, aw9610x_diff_show, NULL);
static DEVICE_ATTR(parasitic_data, 0664, aw9610x_parasitic_data_show, NULL);
static DEVICE_ATTR(chip_info, 0664, aw9610x_chip_info_get, NULL);
static DEVICE_ATTR(aot_cali, 0664, NULL, aw9610x_aot_cali_set);
static DEVICE_ATTR(operation_mode, 0644, aw9610x_operation_mode_get,
		   aw9610x_operation_mode_set);
static DEVICE_ATTR(satu, 0644, aw9610x_get_satu, aw9610x_set_satu);

static struct attribute *aw96103_attrs[] = {
	&dev_attr_diff.attr,
	&dev_attr_parasitic_data.attr,
	&dev_attr_chip_info.attr,
	&dev_attr_aot_cali.attr,
	&dev_attr_operation_mode.attr,
	&dev_attr_satu.attr,
	NULL
};
static const struct attribute_group aw96103_group = {
	.attrs = aw96103_attrs,
};

static void aw96103_report_channels(struct aw96103 *chip, unsigned int status)
{
	unsigned int channel, near, changed;

	near = (status >> AW_PROX_SHIFT) & chip->channels;
	changed = near ^ chip->near;
	chip->near = near;

	for (channel = 0; channel < AW_CHANNEL_COUNT; channel++) {
		bool detected = near & BIT(channel);

		if (!(changed & BIT(channel)))
			continue;

		input_report_abs(chip->input[channel], ABS_DISTANCE, detected);
		input_sync(chip->input[channel]);
		sar_report(chip->sensor, channel, detected);
	}
}

static irqreturn_t aw96103_irq(int irq, void *data)
{
	struct aw96103 *chip = data;
	unsigned int source, status;
	int ret;

	/* Reading the source register clears the interrupt latch. */
	ret = regmap_read(chip->regmap, AW_REG_IRQ_SOURCE, &source);
	if (!ret)
		ret = regmap_read(chip->regmap, AW_REG_STATUS, &status);
	if (ret) {
		dev_err_ratelimited(chip->dev, "proximity read failed: %d\n", ret);
		return IRQ_HANDLED;
	}
	chip->saturation_pending |= !!(source & AW_IRQ_SATURATION);
	if (chip->saturation_enabled) {
		ret = aw9610x_saturat_release_handle(chip, status >> AW_PROX_SHIFT,
						    chip->saturation_pending);
		if (!ret)
			chip->saturation_pending = false;
		if (ret)
			dev_err_ratelimited(chip->dev, "baseline recovery failed: %d\n", ret);
	}
	aw96103_report_channels(chip, status);
	return IRQ_HANDLED;
}

static int aw96103_register_inputs(struct aw96103 *chip)
{
	unsigned int channel;
	struct input_dev *input;
	int ret;

	for (channel = 0; channel < AW_CHANNEL_COUNT; channel++) {
		if (!(chip->channels & BIT(channel)))
			continue;
		input = devm_input_allocate_device(chip->dev);
		if (!input)
			return -ENOMEM;
		input->name = devm_kasprintf(chip->dev, GFP_KERNEL,
					    "aw_sar%u_ch%u", chip->sensor,
					    channel);
		if (!input->name)
			return -ENOMEM;
		input->id.bustype = BUS_I2C;
		input_set_capability(input, EV_KEY, KEY_F1);
		input_set_abs_params(input, ABS_DISTANCE, -1, 100, 0, 0);
		ret = input_register_device(input);
		if (ret)
			return ret;
		chip->input[channel] = input;
	}
	return 0;
}

static int aw96103_validate_firmware(const struct firmware *fw, u16 address)
{
	const u8 *data = fw->data;
	u32 checksum = 0;
	size_t i;

	if (fw->size < AW_FW_RECORDS_OFFSET ||
	    get_unaligned_le32(data + 4) != AW_FW_HEADER_VERSION ||
	    get_unaligned_le32(data + 8) != 0 || /* register table */
	    get_unaligned_le32(data + 12) != 1 ||
	    get_unaligned_le32(data + 16) != fw->size - AW_FW_HEADER_SIZE ||
	    memcmp(data + 24, "AW96103", 8) ||
	    get_unaligned_le32(data + 32) != 2 ||
	    get_unaligned_le32(data + 36) != 4 ||
	    get_unaligned_le32(data + 40) != address ||
	    (fw->size - AW_FW_RECORDS_OFFSET) % AW_FW_RECORD_SIZE ||
	    get_unaligned_le32(data + AW_FW_HEADER_SIZE) !=
			(fw->size - AW_FW_RECORDS_OFFSET) / AW_FW_RECORD_SIZE)
		return -EINVAL;

	for (i = sizeof(checksum); i < fw->size; i++)
		checksum += data[i];
	return checksum == get_unaligned_le32(data) ? 0 : -EBADMSG;
}

static int aw96103_write_firmware_table(struct aw96103 *chip,
				       const struct firmware *fw,
				       unsigned int *irq_enable)
{
	size_t i;
	int ret;

	for (i = AW_FW_RECORDS_OFFSET; i < fw->size; i += AW_FW_RECORD_SIZE) {
		u16 reg = get_unaligned_le16(fw->data + i);
		u32 value = get_unaligned_le32(fw->data + i + 2);

		if (reg == AW_REG_IRQ_ENABLE) {
			*irq_enable = value;
			continue;
		}
		/* Reset and scan timing are controlled by the driver. */
		if (reg == AW_REG_RESET || reg == AW_REG_COMMAND)
			continue;
		ret = regmap_write(chip->regmap, reg, value);
		if (ret)
			return ret;
	}
	return 0;
}

static int aw96103_write_default_table(struct aw96103 *chip,
				      unsigned int *irq_enable)
{
	size_t i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(aw9610x_reg_default); i++) {
		u32 reg = aw9610x_reg_default[i][0];
		u32 value = aw9610x_reg_default[i][1];

		ret = regmap_write(chip->regmap, reg, value);
		if (ret)
			return ret;
		/* Stock applies the mask in the default table and after scan start. */
		if (reg == AW_REG_IRQ_ENABLE)
			*irq_enable = value;
	}
	return 0;
}

static int aw96103_configure(struct aw96103 *chip, const struct firmware *fw)
{
	unsigned int status, irq_enable = 0;
	int ret;

	/* The board wires all three nRST inputs together. Reset over I2C. */
	ret = regmap_write(chip->regmap, AW_REG_RESET, 0);
	if (ret)
		return ret;
	usleep_range(20000, 22000);
	ret = regmap_read_poll_timeout(chip->regmap, AW_REG_IRQ_SOURCE, status,
				       status & AW_IRQ_INITIALIZED, 2000, 30000);
	if (ret)
		return ret;

	ret = regmap_write(chip->regmap, AW_REG_IRQ_ENABLE, 0);
	if (ret)
		return ret;

	ret = fw ? aw96103_write_firmware_table(chip, fw, &irq_enable)
		 : aw96103_write_default_table(chip, &irq_enable);
	if (ret)
		return ret;
	if ((irq_enable & AW_IRQ_NEAR_FAR) != AW_IRQ_NEAR_FAR)
		return -EINVAL;

	ret = devm_request_threaded_irq(chip->dev, chip->irq, NULL, aw96103_irq,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					dev_name(chip->dev), chip);
	if (ret)
		return ret;

	/* Stock starts the scan before restoring the saved IRQ mask. */
	ret = regmap_write(chip->regmap, AW_REG_COMMAND, AW_MODE_ACTIVE);
	return ret ?: regmap_write(chip->regmap, AW_REG_IRQ_ENABLE, irq_enable);
}

static void aw96103_stop_scan(struct aw96103 *chip)
{
	regmap_write(chip->regmap, AW_REG_IRQ_ENABLE, 0);
	regmap_write(chip->regmap, AW_REG_COMMAND, AW_MODE_SLEEP);
}

static void aw96103_config_loaded(const struct firmware *fw, void *data)
{
	struct aw96103 *chip = data;
	void *resources;
	int ret;

	if (chip->using_firmware) {
		ret = fw ? aw96103_validate_firmware(fw, to_i2c_client(chip->dev)->addr)
			 : -ENOENT;
		if (ret)
			goto done;
	}

	resources = devres_open_group(chip->dev, NULL, GFP_KERNEL);
	if (!resources) {
		ret = -ENOMEM;
		goto done;
	}

	ret = aw96103_configure(chip, fw);
	if (ret) {
		aw96103_stop_scan(chip);
		devres_release_group(chip->dev, resources);
	} else {
		mutex_lock(&chip->config_lock);
		chip->mode = AW_MODE_ACTIVE;
		mutex_unlock(&chip->config_lock);
		devres_remove_group(chip->dev, resources);
		if (devm_device_add_group(chip->dev, &aw96103_group))
			dev_warn(chip->dev, "cannot register sensor attributes\n");
	}
done:
	release_firmware(fw);
	if (ret)
		dev_err(chip->dev, "cannot initialize with %s: %d\n",
			chip->using_firmware ? chip->firmware_name : "default table",
			ret);
	complete_all(&chip->firmware_done);
}

static void aw9610x_cfg_work_routine(struct work_struct *work)
{
	struct aw96103 *chip = container_of(to_delayed_work(work),
					   struct aw96103, config_work);
	int ret;

	if (!chip->using_firmware) {
		aw96103_config_loaded(NULL, chip);
		return;
	}

	ret = request_firmware_nowait(THIS_MODULE, true, chip->firmware_name,
				      chip->dev, GFP_KERNEL, chip,
				      aw96103_config_loaded);
	if (ret) {
		dev_err(chip->dev, "cannot request %s: %d\n",
			chip->firmware_name, ret);
		complete_all(&chip->firmware_done);
	}
}

static int aw96103_i2c_transfer(struct i2c_client *client,
			       struct i2c_msg *msgs, int count)
{
	int attempt, ret;

	/* The stock device retries each negative result up to five attempts. */
	for (attempt = 0; attempt < AW_I2C_ATTEMPTS; attempt++) {
		ret = i2c_transfer(client->adapter, msgs, count);
		if (ret >= 0)
			return ret == count ? 0 : -EIO;
	}
	return ret;
}

static int aw9610x_i2c_write(void *context, const void *data, size_t count)
{
	struct i2c_client *client = context;
	struct i2c_msg msg = {
		.addr = client->addr,
		.flags = client->flags & I2C_M_TEN,
		.len = count,
		.buf = (void *)data,
	};

	return aw96103_i2c_transfer(client, &msg, 1);
}

static int aw9610x_i2c_read(void *context, const void *reg, size_t reg_size,
			   void *value, size_t value_size)
{
	struct i2c_client *client = context;
	struct i2c_msg msgs[] = {
		{
			.addr = client->addr,
			.flags = client->flags & I2C_M_TEN,
			.len = reg_size,
			.buf = (void *)reg,
		}, {
			.addr = client->addr,
			.flags = (client->flags & I2C_M_TEN) | I2C_M_RD,
			.len = value_size,
			.buf = value,
		},
	};

	return aw96103_i2c_transfer(client, msgs, ARRAY_SIZE(msgs));
}

static const struct regmap_bus aw96103_regmap_bus = {
	.write = aw9610x_i2c_write,
	.read = aw9610x_i2c_read,
};

static const struct regmap_config aw96103_regmap_config = {
	.reg_bits = 16,
	.val_bits = 32,
	.reg_format_endian = REGMAP_ENDIAN_BIG,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = 0xfffc,
	.reg_stride = 4,
};

static int aw96103_read_chip_id(struct aw96103 *chip)
{
	unsigned int id, attempt;
	int ret = -ENODEV;

	for (attempt = 0; attempt < AW_CHIP_ID_ATTEMPTS; attempt++) {
		ret = regmap_read(chip->regmap, AW_REG_CHIP_ID, &id);
		if (!ret)
			return (id >> 16) == AW_CHIP_ID ? 0 : -ENODEV;
		usleep_range(2000, 3000);
	}
	return ret;
}

static int aw96103_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct gpio_desc *irq_pin;
	struct aw96103 *chip;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;
	chip->dev = dev;
	init_completion(&chip->firmware_done);
	mutex_init(&chip->config_lock);

	if (of_property_read_u32(dev->of_node, "sar-num", &chip->sensor) ||
	    chip->sensor >= AW_SENSOR_COUNT ||
	    of_property_read_u32(dev->of_node, "channel_use_flag",
				 &chip->channels) ||
	    !chip->channels || (chip->channels & ~GENMASK(AW_CHANNEL_COUNT - 1, 0)))
		return -EINVAL;

	chip->regmap = devm_regmap_init(dev, &aw96103_regmap_bus, client,
				      &aw96103_regmap_config);
	if (IS_ERR(chip->regmap))
		return PTR_ERR(chip->regmap);

	ret = aw96103_read_chip_id(chip);
	if (ret) {
		dev_err(dev, "AW96103 chip identification failed: %d\n", ret);
		return -AW_CHIPID_FAILED;
	}
	if (of_property_read_bool(dev->of_node, "aw9610x,using-satu")) {
		unsigned int revision;

		ret = regmap_read(chip->regmap, AW_REG_REVISION, &revision);
		if (ret)
			return ret;
		chip->saturation_enabled = revision != AW_REVISION_A;
	}

	chip->irq = client->irq;
	if (chip->irq <= 0) {
		irq_pin = devm_gpiod_get(dev, "irq", GPIOD_IN);
		if (IS_ERR(irq_pin))
			return PTR_ERR(irq_pin);
		chip->irq = gpiod_to_irq(irq_pin);
		if (chip->irq <= 0)
			return chip->irq ?: -ENXIO;
	}

	chip->using_firmware = of_property_read_bool(dev->of_node, "aw9610x,using-firmware");
	i2c_set_clientdata(client, chip);
	snprintf(chip->firmware_name, sizeof(chip->firmware_name),
		 "aw9610x_%u.bin", chip->sensor);

	/* Publish the input channels when the sensor binds, as stock does. */
	ret = aw96103_register_inputs(chip);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&chip->config_work, aw9610x_cfg_work_routine);
	schedule_delayed_work(&chip->config_work,
			      msecs_to_jiffies(AW_FW_START_DELAY_MS));
	return 0;
}

static void aw96103_quiesce(struct i2c_client *client, bool shutdown)
{
	struct aw96103 *chip = i2c_get_clientdata(client);
	unsigned int source;

	if (cancel_delayed_work_sync(&chip->config_work))
		complete_all(&chip->firmware_done);
	wait_for_completion(&chip->firmware_done);
	mutex_lock(&chip->config_lock);
	if (chip->mode != AW_MODE_OFF) {
		if (chip->mode == AW_MODE_ACTIVE)
			disable_irq(chip->irq);
		if (chip->mode == AW_MODE_DEEP_SLEEP)
			regmap_write(chip->regmap, AW_REG_OSC_CONTROL, AW_OSC_ENABLE);
		if (shutdown) {
			/* Drain the latched interrupt before putting the chip to sleep. */
			regmap_read(chip->regmap, AW_REG_IRQ_SOURCE, &source);
			if (regmap_write(chip->regmap, AW_REG_COMMAND, AW_MODE_SLEEP))
				regmap_write(chip->regmap, AW_REG_IRQ_ENABLE, 0);
		} else {
			aw96103_stop_scan(chip);
		}
		chip->mode = AW_MODE_OFF;
	}
	mutex_unlock(&chip->config_lock);
}

static void aw9610x_i2c_shutdown(struct i2c_client *client)
{
	aw96103_quiesce(client, true);
}

static void aw96103_remove(struct i2c_client *client)
{
	aw96103_quiesce(client, false);
}

static const struct of_device_id aw96103_of_match[] = {
	{ .compatible = "awinic,aw9610x_sar" },
	{}
};
MODULE_DEVICE_TABLE(of, aw96103_of_match);

static struct i2c_driver aw96103_i2c_driver = {
	.probe = aw96103_probe,
	.remove = aw96103_remove,
	.shutdown = aw9610x_i2c_shutdown,
	.driver = {
		.name = "aw9610x_sar",
		.of_match_table = aw96103_of_match,
	},
};

static int __init aw9610x_i2c_init(void)
{
	return i2c_add_driver(&aw96103_i2c_driver);
}
late_initcall(aw9610x_i2c_init);

static void __exit aw9610x_i2c_exit(void)
{
	i2c_del_driver(&aw96103_i2c_driver);
}
module_exit(aw9610x_i2c_exit);

MODULE_DESCRIPTION("Awinic AW96103 SAR sensors on the Acer M3");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE("aw9610x_0.bin");
MODULE_FIRMWARE("aw9610x_1.bin");
MODULE_FIRMWARE("aw9610x_2.bin");
