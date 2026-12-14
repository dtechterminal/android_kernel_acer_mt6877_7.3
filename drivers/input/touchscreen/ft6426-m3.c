// SPDX-License-Identifier: GPL-2.0

#include <linux/ai_device_check.h>
#include <linux/capability.h>
#include <linux/delay.h>
#include <drm/drm_panel.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/iio/consumer.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/irqdesc.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/tpd_m3.h>
#include <linux/ktime.h>
#include <linux/workqueue.h>

#define FT6426_I2C_ADDR			0x38
#define FT6426_M3_DT_ADDR		0x5d
#define FT6426_REG_WORK_MODE		0x00
#define FT6426_REG_TOUCH_DATA		0x01
#define FT6426_REG_CHARGER_MODE		0x8b
#define FT6426_REG_INT_COUNT		0x8f
#define FT6426_REG_ESD_COUNT		0x91
#define FT6426_REG_CHIP_ID_HIGH		0xa3
#define FT6426_REG_CHIP_ID_LOW		0x9f
#define FT6426_REG_POWER_MODE		0xa5
#define FT6426_REG_FIRMWARE_VERSION	0xa6
#define FT6426_REG_VENDOR_ID		0xa8
#define FT6426_REG_PARAM_VERSION	0xb5
#define FT6426_REG_PARAM_STATUS		0xb6
#define FT6426_REG_GLOVE_MODE		0xc0
#define FT6426_REG_COVER_MODE		0xc1
#define FT6426_REG_GESTURE_MODE		0xd0
#define FT6426_REG_GESTURE_DATA		0xd3
#define FT6426_REG_LCD_INIT_VERSION	0xe4
#define FT6426_POWER_SLEEP		0x03
#define FT6426_CHIP_ID			0x6426
#define FT6426_MAX_CONTACTS		2
#define FT6426_TOUCH_HEADER_SIZE	2
#define FT6426_CONTACT_SIZE		6
#define FT6426_FRAME_SIZE		15
#define FT6426_TOUCH_POINT_SIZE		62
#define FT6426_FIRST_UNUSED_ID		10
#define FT6426_GESTURE_POINTS		6
#define FT6426_GESTURE_SIZE		(2 + 4 * FT6426_GESTURE_POINTS)
#define FT6426_GESTURE_TOUCH_MODE	1
#define FT6426_GESTURE_TOUCH_OFFSET	64
#define FT6426_FACTORY_MODE_MASK	GENMASK(6, 4)
#define FT6426_FACTORY_MODE		0x40
#define FT6426_PRC_PERIOD_MS		200
#define FT6426_PRC_IDLE_MS		100
#define FT6426_ESD_PERIOD_MS		1000
#define FT6426_ESD_IDLE_MS		200
#define FT6426_ESD_ID_ATTEMPTS		3
#define FT6426_ESD_FLOW_LIMIT		5

static const unsigned short ft6426_gesture_keys[] = {
	[0x20] = KEY_LEFT,
	[0x21] = KEY_RIGHT,
	[0x22] = KEY_UP,
	[0x23] = KEY_DOWN,
	[0x24] = KEY_U,
	[0x30] = KEY_O,
	[0x31] = KEY_W,
	[0x32] = KEY_M,
	[0x33] = KEY_E,
	[0x34] = KEY_C,
	[0x41] = KEY_Z,
	[0x44] = KEY_L,
	[0x46] = KEY_S,
	[0x54] = KEY_V,
};

struct ft6426_gesture {
	u8 id;
	u8 points;
	u16 x[FT6426_GESTURE_POINTS];
	u16 y[FT6426_GESTURE_POINTS];
};

enum ft6426_event {
	FT6426_DOWN,
	FT6426_UP,
	FT6426_MOVE,
	FT6426_INVALID,
};

enum ft6426_mode {
	FT6426_GLOVE,
	FT6426_COVER,
	FT6426_CHARGER,
};

static const struct {
	const char *label;
	u8 reg;
} ft6426_modes[] = {
	[FT6426_GLOVE] = { "Glove", FT6426_REG_GLOVE_MODE },
	[FT6426_COVER] = { "Cover", FT6426_REG_COVER_MODE },
	[FT6426_CHARGER] = { "Charger", FT6426_REG_CHARGER_MODE },
};

struct ft6426_contact {
	u16 x;
	u16 y;
	u8 id;
	u8 pressure;
	u8 area;
};

struct ft6426_esdcheck {
	u32 resets;
	u32 io_errors;
	u32 bad_ids;
	u8 flow;
	u8 flow_holds;
};

struct ft6426 {
	struct i2c_client *bus_client;
	struct device *dev;
	struct input_dev *input;
	struct regulator *supply;
	struct device *board_dev;
	struct gpio_desc *reset;
	struct ft6426_contact last_contact;
	struct drm_panel_follower panel_follower;
	struct work_struct panel_id_work;
	/* r7o: the touch wake after the panel's prepare, off the modeset path. */
	struct work_struct display_on_work;
	struct delayed_work esd_work;
	struct delayed_work prc_work;
	struct mutex power_lock;
	struct mutex gesture_lock;
	struct mutex report_lock;
	struct ft6426_gesture gesture;
	struct ft6426_esdcheck esd;
	u8 touch_point[FT6426_TOUCH_POINT_SIZE];
	u32 size[2];
	unsigned long modes;
	unsigned long last_irq;
	int irq;
	int log_level;
	u8 gesture_bmode;
	bool irq_masked;
	bool gesture_enabled;
	bool gesture_active;
	bool gesture_irq_wake;
	bool powered;
	bool probe_logged;
	unsigned int irq_count;
	bool suspended;
	bool display_off;
	bool device_asleep;
	bool touch_active;
	bool esd_enabled;
	bool prc_enabled;
};

/* The touchscreen and panel share the module ID strap. */
int lcm_id = -1;
static DEFINE_MUTEX(lcm_id_lock);
static struct ft6426 *lcm_id_owner;

static int fts_get_profile_id(struct device *dev)
{
	struct iio_channel *channel;
	int voltage, ret;

	channel = iio_channel_get(dev, "touch-id");
	if (IS_ERR(channel))
		return -1;

	ret = iio_read_channel_processed(channel, &voltage);
	iio_channel_release(channel);
	return ret < 0 ? ret : voltage >= 1000;
}

static void ft6426_update_panel_id(struct work_struct *work)
{
	struct ft6426 *ts = container_of(work, struct ft6426, panel_id_work);
	int id = fts_get_profile_id(ts->dev);

	mutex_lock(&lcm_id_lock);
	lcm_id_owner = ts;
	WRITE_ONCE(lcm_id, id);
	mutex_unlock(&lcm_id_lock);
}

static void ft6426_release_panel_id(void *data)
{
	struct ft6426 *ts = data;

	cancel_work_sync(&ts->panel_id_work);
	mutex_lock(&lcm_id_lock);
	if (lcm_id_owner == ts) {
		lcm_id_owner = NULL;
		WRITE_ONCE(lcm_id, -1);
	}
	mutex_unlock(&lcm_id_lock);
}

/* The stock M3 exposes these mode switches without changing controller state. */
void tpd_switch_single_mode(void)
{
}
EXPORT_SYMBOL(tpd_switch_single_mode);

void tpd_switch_multiple_mode(void)
{
}
EXPORT_SYMBOL(tpd_switch_multiple_mode);

void tpd_switch_sleep_mode(void)
{
}
EXPORT_SYMBOL(tpd_switch_sleep_mode);

void tpd_switch_normal_mode(void)
{
}
EXPORT_SYMBOL(tpd_switch_normal_mode);

/*
 * Lab-only bring-up lines ("m3_touch: ..."): the chip-ID wait, one combined
 * write+read test at the first probe and the first few touch IRQs.
 */
#define ft6426_lab_info(ts, fmt, ...)					\
	do {								\
		if (IS_ENABLED(CONFIG_M3_LAB_TOUCH_LOG))		\
			dev_info((ts)->dev, "m3_touch: " fmt, ##__VA_ARGS__); \
	} while (0)

#define FT6426_LAB_LOG_IRQS		5

/*
 * On MT6877 a combined write+read (repeated start) returned the wrong chip
 * ID, while a register write, STOP and a separate read was correct. Reads use
 * the split form unless touch_wrrd is set.
 */
static bool touch_wrrd;
module_param(touch_wrrd, bool, 0644);
MODULE_PARM_DESC(touch_wrrd, "read registers with one combined write+read (repeated start)");

/*
 * Fallback: read the touch frame one register per transfer. Before the
 * MT6877 I2C clock divider fix, multi-byte reads returned repeated bytes.
 */
static bool touch_byte_mode;
module_param(touch_byte_mode, bool, 0644);
MODULE_PARM_DESC(touch_byte_mode, "read the touch frame one byte per transfer (fallback)");

/* Register write, STOP, then a separate read; no other transfer in between. */
static int ft6426_read_split(struct i2c_adapter *adap, u16 addr, u8 reg,
			     u8 *data, u16 length)
{
	struct i2c_msg write = { .addr = addr, .len = 1, .buf = &reg };
	struct i2c_msg read = {
		.addr = addr, .flags = I2C_M_RD, .len = length, .buf = data,
	};
	int ret;

	i2c_lock_bus(adap, I2C_LOCK_SEGMENT);
	ret = __i2c_transfer(adap, &write, 1);
	if (ret == 1)
		ret = __i2c_transfer(adap, &read, 1);
	i2c_unlock_bus(adap, I2C_LOCK_SEGMENT);
	if (ret < 0)
		return ret;
	return ret == 1 ? 0 : -EIO;
}

/* Register write and read with a repeated start. */
static int ft6426_read_wrrd(struct i2c_adapter *adap, u16 addr, u8 reg,
			    u8 *data, u16 length)
{
	struct i2c_msg messages[] = {
		{ .addr = addr, .len = 1, .buf = &reg },
		{ .addr = addr, .flags = I2C_M_RD, .len = length, .buf = data },
	};
	int ret = i2c_transfer(adap, messages, ARRAY_SIZE(messages));

	if (ret < 0)
		return ret;
	return ret == ARRAY_SIZE(messages) ? 0 : -EIO;
}

static int ft6426_read(struct ft6426 *ts, u8 reg, u8 *data, u16 length)
{
	struct i2c_client *client = ts->bus_client;

	if (READ_ONCE(touch_wrrd))
		return ft6426_read_wrrd(client->adapter, client->addr, reg,
					data, length);
	return ft6426_read_split(client->adapter, client->addr, reg, data,
				 length);
}

static int ft6426_read_bytes(struct ft6426 *ts, u8 reg, u8 *data, u16 length)
{
	u16 i;
	int ret;

	for (i = 0; i < length; i++) {
		ret = ft6426_read(ts, reg + i, data + i, 1);
		if (ret)
			return ret;
	}
	return 0;
}

/* The caller holds report_lock while updating the factory snapshot. */
static int ft6426_read_touch(struct ft6426 *ts, u8 *data, u16 length)
{
	int ret;

	memset(ts->touch_point, 0xff, sizeof(ts->touch_point));
	if (READ_ONCE(touch_byte_mode))
		ret = ft6426_read_bytes(ts, FT6426_REG_TOUCH_DATA, data, length);
	else
		ret = ft6426_read(ts, FT6426_REG_TOUCH_DATA, data, length);
	if (!ret)
		memcpy(ts->touch_point, data,
		       min_t(size_t, length, sizeof(ts->touch_point)));
	return ret;
}

static int ft6426_read_id(struct ft6426 *ts, const char *what, int attempt)
{
	u8 high = 0xee, low = 0xee;
	int ret;

	ret = ft6426_read(ts, FT6426_REG_CHIP_ID_HIGH, &high, 1);
	if (!ret)
		ret = ft6426_read(ts, FT6426_REG_CHIP_ID_LOW, &low, 1);
	if (!ts->probe_logged)
		ft6426_lab_info(ts, "%s %d @%#x ret %d id %02x %02x\n", what,
				attempt, ts->bus_client->addr, ret, high, low);
	if (ret)
		return ret;
	return ((high << 8) | low) == FT6426_CHIP_ID ? 0 : -ENODEV;
}

/* Lab: one chip-ID read as combined write+read, to see whether WRRD works. */
static void ft6426_lab_test_wrrd(struct ft6426 *ts)
{
	struct i2c_client *client = ts->bus_client;
	u8 high = 0xee, low = 0xee;
	int ret;

	if (!IS_ENABLED(CONFIG_M3_LAB_TOUCH_LOG))
		return;
	ret = ft6426_read_wrrd(client->adapter, client->addr,
			       FT6426_REG_CHIP_ID_HIGH, &high, 1);
	if (!ret)
		ret = ft6426_read_wrrd(client->adapter, client->addr,
				       FT6426_REG_CHIP_ID_LOW, &low, 1);
	ft6426_lab_info(ts, "wrrd test ret %d id %02x %02x (%s; reads use %s)\n",
			ret, high, low,
			!ret && ((high << 8) | low) == FT6426_CHIP_ID ?
			"right" : "wrong",
			READ_ONCE(touch_wrrd) ? "wrrd" : "split");
}

static void ft6426_lab_log_state(struct ft6426 *ts)
{
	struct i2c_client *client = ts->bus_client;
	u8 val = 0xee;
	int ret;

	if (!IS_ENABLED(CONFIG_M3_LAB_TOUCH_LOG))
		return;
	ft6426_lab_info(ts, "supply enabled %d uV %d reset raw %d\n",
			regulator_is_enabled(ts->supply),
			regulator_get_voltage(ts->supply),
			gpiod_get_raw_value_cansleep(ts->reset));
	ret = ft6426_read_split(client->adapter, FT6426_M3_DT_ADDR,
				FT6426_REG_CHIP_ID_HIGH, &val, 1);
	ft6426_lab_info(ts, "@0x5d a3 ret %d val %02x\n", ret, val);
	val = 0xee;
	ret = ft6426_read(ts, FT6426_REG_FIRMWARE_VERSION, &val, 1);
	ft6426_lab_info(ts, "@%#x a6 ret %d val %02x\n", client->addr, ret,
			val);
}

/*
 * As stock: poll the chip ID every 200 ms for up to 1 s after the 200 ms
 * reset delay, then switch an I2C-HID image to standard mode (EB AA 09) and
 * read again.
 */
static int ft6426_wait_ready(struct ft6426 *ts)
{
	u8 hid[3] = { 0xeb, 0xaa, 0x09 };
	u8 back[3] = { 0xee, 0xee, 0xee };
	struct i2c_msg write = {
		.addr = ts->bus_client->addr, .len = sizeof(hid), .buf = hid,
	};
	struct i2c_msg read = {
		.addr = ts->bus_client->addr, .flags = I2C_M_RD,
		.len = sizeof(back), .buf = back,
	};
	int attempt, ret;

	for (attempt = 0; attempt < 5; attempt++) {
		ret = ft6426_read_id(ts, "id", attempt);
		if (!ret)
			goto ready;
		if (attempt < 4)
			msleep(200);
	}

	ret = i2c_transfer(ts->bus_client->adapter, &write, 1);
	msleep(10);
	if (ret == 1)
		ret = i2c_transfer(ts->bus_client->adapter, &read, 1);
	ft6426_lab_info(ts, "hid2std ret %d back %02x %02x %02x\n", ret,
			back[0], back[1], back[2]);
	for (attempt = 0; attempt < 3; attempt++) {
		ret = ft6426_read_id(ts, "hid-id", attempt);
		if (!ret)
			goto ready;
		msleep(200);
	}
	if (!ts->probe_logged)
		ft6426_lab_log_state(ts);
	ts->probe_logged = true;
	dev_err(ts->dev, "no FT6426 at %#x: %d\n", ts->bus_client->addr, ret);
	return ret;

ready:
	if (!ts->probe_logged) {
		ft6426_lab_info(ts, "FT6426 ready at %#x\n",
				ts->bus_client->addr);
		ft6426_lab_test_wrrd(ts);
	}
	ts->probe_logged = true;
	return 0;
}

static int ft6426_power_on(struct ft6426 *ts)
{
	int ret;

	/* The legacy DT specifies GPIO flags of zero for this active-low pin. */
	gpiod_set_raw_value_cansleep(ts->reset, 0);
	if (!ts->powered) {
		ret = regulator_enable(ts->supply);
		if (ret)
			return ret;
		ts->powered = true;
	}
	usleep_range(1000, 2000);
	gpiod_set_raw_value_cansleep(ts->reset, 1);
	msleep(200);

	return ft6426_wait_ready(ts);
}

static void ft6426_power_off(void *data)
{
	struct ft6426 *ts = data;
	int ret;

	gpiod_set_raw_value_cansleep(ts->reset, 0);
	if (!ts->powered)
		return;

	ret = regulator_disable(ts->supply);
	if (ret) {
		dev_warn(&ts->input->dev, "could not disable touch supply: %d\n",
			 ret);
		return;
	}
	ts->powered = false;
}

static int ft6426_decode(const u8 *data, struct ft6426_contact *contact)
{
	unsigned int expected = data[1] & 0x0f;
	unsigned int seen = 0;
	int i, count = 0;

	if (data[1] >> 4 || expected > FT6426_MAX_CONTACTS)
		return -EPROTO;

	for (i = 0; i < FT6426_MAX_CONTACTS; i++) {
		const u8 *point = data + FT6426_TOUCH_HEADER_SIZE +
				  i * FT6426_CONTACT_SIZE;
		unsigned int id = point[2] >> 4;
		unsigned int event = point[0] >> 6;

		if (id >= FT6426_FIRST_UNUSED_ID)
			break;
		if (id >= FT6426_MAX_CONTACTS || event == FT6426_INVALID ||
		    (seen & BIT(id)))
			return -EPROTO;
		seen |= BIT(id);
		if (event == FT6426_UP)
			continue;

		contact[count].id = id;
		contact[count].x = (point[0] & 0x0f) << 8 | point[1];
		contact[count].y = (point[2] & 0x0f) << 8 | point[3];
		contact[count].pressure = point[4] ?: 63;
		contact[count].area = point[5] ?: 9;
		count++;
	}

	if (count != expected)
		return -EPROTO;

	return count;
}

static void ft6426_release(struct ft6426 *ts)
{
	if (!ts->touch_active)
		return;

	tpd_em_log_store(ts->last_contact.x, ts->last_contact.y, 0, false);
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	ts->touch_active = false;
}

static int fts_gesture_readdata(struct ft6426 *ts)
{
	u8 frame[FT6426_GESTURE_TOUCH_OFFSET + FT6426_GESTURE_SIZE];
	struct ft6426_gesture *gesture = &ts->gesture;
	const u8 *payload = frame;
	unsigned int key = KEY_RESERVED;
	u8 mode;
	int i, ret;

	mutex_lock(&ts->gesture_lock);
	ret = ft6426_read(ts, FT6426_REG_GESTURE_MODE, &mode, 1);
	if (ret)
		goto out;
	if (mode != 1) {
		ret = -EAGAIN;
		goto out;
	}

	if (ts->gesture_bmode == FT6426_GESTURE_TOUCH_MODE) {
		ret = ft6426_read_touch(ts, frame, sizeof(frame));
		payload += FT6426_GESTURE_TOUCH_OFFSET;
	} else {
		ret = ft6426_read(ts, FT6426_REG_GESTURE_DATA, frame,
				  FT6426_GESTURE_SIZE);
	}
	if (ret)
		goto out;

	gesture->id = payload[0];
	gesture->points = payload[1];
	for (i = 0; i < FT6426_GESTURE_POINTS; i++) {
		const u8 *point = &payload[2 + 4 * i];

		gesture->x[i] = ((point[0] & 0x0f) << 8) | point[1];
		gesture->y[i] = ((point[2] & 0x0f) << 8) | point[3];
	}
	if (gesture->id < ARRAY_SIZE(ft6426_gesture_keys))
		key = ft6426_gesture_keys[gesture->id];

out:
	mutex_unlock(&ts->gesture_lock);
	if (key != KEY_RESERVED) {
		input_report_key(ts->input, key, 1);
		input_sync(ts->input);
		input_report_key(ts->input, key, 0);
		input_sync(ts->input);
	}
	return ret;
}

static void fts_prc_queue_work(struct ft6426 *ts)
{
	if (ts->prc_enabled)
		schedule_delayed_work(&ts->prc_work,
				      msecs_to_jiffies(FT6426_PRC_PERIOD_MS));
}

static void fts_prc_func(struct work_struct *work)
{
	struct ft6426 *ts = container_of(to_delayed_work(work), struct ft6426,
					 prc_work);

	mutex_lock(&ts->power_lock);
	mutex_lock(&ts->report_lock);
	if (ts->prc_enabled && !ts->suspended) {
		if (time_after(jiffies, ts->last_irq +
			       msecs_to_jiffies(FT6426_PRC_IDLE_MS)))
			ft6426_release(ts);
		else
			fts_prc_queue_work(ts);
	}
	mutex_unlock(&ts->report_lock);
	mutex_unlock(&ts->power_lock);
}

static void ft6426_lab_log_touch(struct ft6426 *ts, unsigned int n,
				 const u8 *frame, int ret, int count,
				 const struct ft6426_contact *contacts)
{
	char rep[3 * 16 * FT6426_MAX_CONTACTS + 16] = "";
	int i, len = 0;

	if (!IS_ENABLED(CONFIG_M3_LAB_TOUCH_LOG) || n > FT6426_LAB_LOG_IRQS)
		return;
	for (i = 0; i < count; i++)
		len += scnprintf(rep + len, sizeof(rep) - len, " %u,%u,%u",
				 contacts[i].x, contacts[i].y, contacts[i].id);
	ft6426_lab_info(ts, "irq %u raw %*ph ret %d points %d%s\n", n,
			FT6426_FRAME_SIZE, frame, ret, count, rep);
}

static void ft6426_report_touch(struct ft6426 *ts, unsigned int n)
{
	struct ft6426_contact contacts[FT6426_MAX_CONTACTS];
	u8 frame[FT6426_FRAME_SIZE];
	int i, count, ret, log_level;

	memset(frame, 0xee, sizeof(frame));
	ret = ft6426_read_touch(ts, frame, sizeof(frame));
	count = ret ?: ft6426_decode(frame, contacts);
	ft6426_lab_log_touch(ts, n, frame, ret, count, contacts);
	if (count < 0) {
		dev_dbg_ratelimited(&ts->input->dev, "invalid touch frame: %d\n",
				    count);
		ft6426_release(ts);
		return;
	}

	log_level = READ_ONCE(ts->log_level);
	if (tpd_em_log_enabled() || log_level >= 2 ||
	    (log_level == 1 && ts->touch_active != (count != 0)))
		dev_info_ratelimited(&ts->input->dev, "%d active contacts\n",
				     count);

	if (!count) {
		ft6426_release(ts);
		return;
	}

	for (i = 0; i < count; i++) {
		const struct ft6426_contact *contact = &contacts[i];

		tpd_em_log_store(contact->x, contact->y, contact->pressure, true);
		input_mt_slot(ts->input, contact->id);
		input_mt_report_slot_state(ts->input, MT_TOOL_FINGER, true);
		input_report_abs(ts->input, ABS_MT_PRESSURE, contact->pressure);
		input_report_abs(ts->input, ABS_MT_TOUCH_MAJOR, contact->area);
		input_report_abs(ts->input, ABS_MT_POSITION_X, contact->x);
		input_report_abs(ts->input, ABS_MT_POSITION_Y, contact->y);
	}
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
	ts->last_contact = contacts[count - 1];
	ts->touch_active = true;
}

static irqreturn_t fts_irq_handler(int irq, void *data)
{
	struct ft6426 *ts = data;
	unsigned int n;
	int ret;

	mutex_lock(&ts->report_lock);
	n = ++ts->irq_count;
	if (ts->gesture_active) {
		if (n <= FT6426_LAB_LOG_IRQS)
			ft6426_lab_info(ts, "irq %u gesture path (enabled %d suspended %d)\n",
					n, READ_ONCE(ts->gesture_enabled),
					ts->suspended);
		if (!READ_ONCE(ts->gesture_enabled))
			goto out;
		ret = fts_gesture_readdata(ts);
		if (ret)
			dev_dbg_ratelimited(&ts->input->dev,
					    "gesture read failed: %d\n", ret);
		goto out;
	}

	WRITE_ONCE(ts->last_irq, jiffies);
	fts_prc_queue_work(ts);
	ft6426_report_touch(ts, n);
out:
	mutex_unlock(&ts->report_lock);
	return IRQ_HANDLED;
}

static void fts_ex_mode_recovery(struct ft6426 *ts)
{
	unsigned int mode;
	int ret;

	for (mode = 0; mode < ARRAY_SIZE(ft6426_modes); mode++) {
		if (!(ts->modes & BIT(mode)))
			continue;

		ret = i2c_smbus_write_byte_data(ts->bus_client,
					       ft6426_modes[mode].reg, 1);
		if (ret)
			dev_warn(&ts->bus_client->dev,
				 "could not restore %s mode: %d\n",
				 ft6426_modes[mode].label, ret);
	}
}

static int fts_tp_state_recovery(struct ft6426 *ts)
{
	int ret;

	ret = ft6426_power_on(ts);
	if (!ret)
		fts_ex_mode_recovery(ts);

	return ret;
}

static bool ft6426_esd_chip_ready(struct ft6426 *ts)
{
	int attempt, ret;
	u8 id;

	for (attempt = 0; attempt < FT6426_ESD_ID_ATTEMPTS; attempt++) {
		ret = ft6426_read(ts, FT6426_REG_CHIP_ID_HIGH, &id, 1);
		if (ret)
			ts->esd.io_errors++;
		else if (id != (FT6426_CHIP_ID >> 8))
			ts->esd.bad_ids++;
		else
			return true;
		msleep(10);
	}

	return false;
}

static bool ft6426_esd_fault(struct ft6426 *ts)
{
	int ret;
	u8 value;

	if (time_before(jiffies, READ_ONCE(ts->last_irq) +
			msecs_to_jiffies(FT6426_ESD_IDLE_MS)))
		return false;

	ret = ft6426_read(ts, FT6426_REG_WORK_MODE, &value, 1);
	if (ret)
		ts->esd.io_errors++;
	else if ((value & FT6426_FACTORY_MODE_MASK) == FT6426_FACTORY_MODE)
		return false;

	if (!ft6426_esd_chip_ready(ts))
		return true;

	ret = ft6426_read(ts, FT6426_REG_ESD_COUNT, &value, 1);
	if (ret) {
		ts->esd.io_errors++;
		return false;
	}

	if (value == ts->esd.flow)
		ts->esd.flow_holds++;
	else
		ts->esd.flow_holds = 0;
	ts->esd.flow = value;

	return ts->esd.flow_holds >= FT6426_ESD_FLOW_LIMIT;
}

static int ft6426_reset_and_restore(struct ft6426 *ts)
{
	int ret;

	lockdep_assert_held(&ts->power_lock);

	disable_irq(ts->irq);
	cancel_delayed_work(&ts->prc_work);
	ft6426_release(ts);
	ts->esd.flow_holds = 0;
	ret = fts_tp_state_recovery(ts);
	enable_irq(ts->irq);
	return ret;
}

static void fts_esdcheck_tp_reset(struct ft6426 *ts)
{
	int ret;

	ts->esd.resets++;
	dev_warn_ratelimited(&ts->input->dev,
			     "touch watchdog reset %u (I2C errors %u, bad IDs %u)\n",
			     ts->esd.resets, ts->esd.io_errors, ts->esd.bad_ids);

	ret = ft6426_reset_and_restore(ts);
	if (ret)
		dev_warn_ratelimited(&ts->input->dev, "touch recovery failed: %d\n",
				     ret);
}

static void esdcheck_func(struct work_struct *work)
{
	struct ft6426 *ts = container_of(to_delayed_work(work), struct ft6426,
					 esd_work);

	mutex_lock(&ts->power_lock);
	if (ts->esd_enabled && !ts->suspended) {
		if (ft6426_esd_fault(ts))
			fts_esdcheck_tp_reset(ts);
		schedule_delayed_work(&ts->esd_work,
				      msecs_to_jiffies(FT6426_ESD_PERIOD_MS));
	}
	mutex_unlock(&ts->power_lock);
}

static void fts_esdcheck_switch(struct ft6426 *ts, bool enable)
{
	if (!enable) {
		cancel_delayed_work(&ts->esd_work);
		return;
	}
	ts->esd.flow = 0;
	ts->esd.flow_holds = 0;
	schedule_delayed_work(&ts->esd_work, msecs_to_jiffies(FT6426_ESD_PERIOD_MS));
}

static void ft6426_stop_watchdogs(void *data)
{
	struct ft6426 *ts = data;

	mutex_lock(&ts->power_lock);
	ts->esd_enabled = false;
	mutex_lock(&ts->report_lock);
	ts->prc_enabled = false;
	mutex_unlock(&ts->report_lock);
	mutex_unlock(&ts->power_lock);
	cancel_delayed_work_sync(&ts->esd_work);
	cancel_delayed_work_sync(&ts->prc_work);
}

static int fts_gesture_recovery(struct ft6426 *ts)
{
	static const u8 registers[] = { 0xd1, 0xd2, 0xd5, 0xd6, 0xd7, 0xd8 };
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(registers); i++) {
		ret = i2c_smbus_write_byte_data(ts->bus_client, registers[i], 0xff);
		if (ret)
			return ret;
	}
	return 0;
}

static int ft6426_set_gesture_mode(struct ft6426 *ts, bool enabled)
{
	int attempt, ret;
	u8 mode;

	for (attempt = 0; attempt < 5; attempt++) {
		if (enabled) {
			ret = fts_gesture_recovery(ts);
			if (ret)
				continue;
		}
		ret = i2c_smbus_write_byte_data(ts->bus_client,
					       FT6426_REG_GESTURE_MODE, enabled);
		if (ret)
			continue;
		msleep(1);
		ret = ft6426_read(ts, FT6426_REG_GESTURE_MODE, &mode, 1);
		if (!ret && mode == enabled)
			return 0;
	}

	return ret ?: -EIO;
}

static int fts_gesture_suspend(struct ft6426 *ts)
{
	int ret;

	ret = ft6426_set_gesture_mode(ts, true);
	if (ret)
		return ret;

	if (!ts->gesture_irq_wake) {
		ret = enable_irq_wake(ts->irq);
		if (!ret)
			ts->gesture_irq_wake = true;
		else
			dev_dbg(&ts->input->dev, "gesture IRQ wake unavailable: %d\n",
				ret);
	}
	ts->gesture_active = true;
	return 0;
}

static void ft6426_disable_gesture_wake(void *data)
{
	struct ft6426 *ts = data;

	if (ts->gesture_irq_wake && !disable_irq_wake(ts->irq))
		ts->gesture_irq_wake = false;
}

static int fts_gesture_resume(struct ft6426 *ts)
{
	int ret;

	ft6426_disable_gesture_wake(ts);
	ts->gesture_active = false;
	ret = ft6426_power_on(ts);
	if (ret)
		return ret;

	ret = ft6426_set_gesture_mode(ts, false);
	if (!ret)
		return 0;

	dev_warn(&ts->input->dev, "gesture exit failed: %d, resetting\n", ret);
	return ft6426_power_on(ts);
}

static int ft6426_update_power(struct ft6426 *ts)
{
	bool suspend = ts->display_off || ts->device_asleep;
	int ret;

	if (suspend == ts->suspended)
		return 0;

	if (suspend) {
		disable_irq(ts->irq);
		fts_esdcheck_switch(ts, false);
		cancel_delayed_work(&ts->prc_work);
		ft6426_release(ts);
		if (ts->gesture_enabled) {
			ret = fts_gesture_suspend(ts);
			if (!ret) {
				ts->suspended = true;
				enable_irq(ts->irq);
				return 0;
			}
			dev_warn(&ts->input->dev, "gesture suspend failed: %d\n", ret);
		}
		ret = i2c_smbus_write_byte_data(ts->bus_client,
					       FT6426_REG_POWER_MODE,
					       FT6426_POWER_SLEEP);
		if (ret)
			dev_dbg(&ts->input->dev, "sleep command failed: %d\n", ret);
		ft6426_power_off(ts);
	} else {
		bool was_gesture = ts->gesture_active;

		if (was_gesture) {
			disable_irq(ts->irq);
			ret = fts_gesture_resume(ts);
		} else {
			ret = ft6426_power_on(ts);
		}
		if (ret) {
			ft6426_power_off(ts);
			return ret;
		}
		fts_ex_mode_recovery(ts);
		enable_irq(ts->irq);
	}
	ts->suspended = suspend;
	if (!suspend && ts->esd_enabled)
		fts_esdcheck_switch(ts, true);

	return 0;
}

static int ft6426_set_display_off(struct drm_panel_follower *follower,
                                  bool off)
{
	struct ft6426 *ts = container_of(follower, struct ft6426, panel_follower);
	int ret;

	mutex_lock(&ts->power_lock);
	ts->display_off = off;
	ret = ft6426_update_power(ts);
	mutex_unlock(&ts->power_lock);

	return ret;
}

static void ft6426_display_on_work(struct work_struct *work)
{
	struct ft6426 *ts = container_of(work, struct ft6426, display_on_work);
	ktime_t start = ktime_get();
	int ret;

	ret = ft6426_set_display_off(&ts->panel_follower, false);
	dev_info(&ts->input->dev, "touch on after panel prepare: %d in %lld ms\n", ret,
		 ktime_ms_delta(ktime_get(), start));
}

/*
 * r7o: drm_panel_prepare() calls this inside the display modeset. The touch
 * wake is a reset, msleep(200) and the chip-ID read (~208 ms on the phone),
 * so it runs from a work item and the modeset does not wait for it. The
 * work only changes state under power_lock; unpreparing and system suspend
 * flush it first, so the order of display on/off is kept.
 */
static int ft6426_panel_prepared(struct drm_panel_follower *follower)
{
	struct ft6426 *ts = container_of(follower, struct ft6426, panel_follower);

	queue_work(system_highpri_wq, &ts->display_on_work);
	return 0;
}

static int ft6426_panel_unpreparing(struct drm_panel_follower *follower)
{
	struct ft6426 *ts = container_of(follower, struct ft6426, panel_follower);

	flush_work(&ts->display_on_work);
	return ft6426_set_display_off(follower, true);
}

static void ft6426_cancel_display_on(void *data)
{
	struct ft6426 *ts = data;

	cancel_work_sync(&ts->display_on_work);
}

static const struct drm_panel_follower_funcs ft6426_panel_ops = {
	.panel_prepared = ft6426_panel_prepared,
	.panel_unpreparing = ft6426_panel_unpreparing,
};

static void ft6426_remove_follower(void *data)
{
	drm_panel_remove_follower(data);
}

static int __maybe_unused tpd_suspend(struct device *dev)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	int ret;

	/* A queued touch wake runs (and finds the system going down) first. */
	if (ts->display_on_work.func)
		flush_work(&ts->display_on_work);
	mutex_lock(&ts->power_lock);
	ts->device_asleep = true;
	ret = ft6426_update_power(ts);
	mutex_unlock(&ts->power_lock);

	return ret;
}

static int __maybe_unused tpd_resume(struct device *dev)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&ts->power_lock);
	ts->device_asleep = false;
	ret = ft6426_update_power(ts);
	mutex_unlock(&ts->power_lock);

	return ret;
}

static SIMPLE_DEV_PM_OPS(ft6426_pm_ops, tpd_suspend, tpd_resume);

static void ft6426_unregister_dummy(void *data)
{
	i2c_unregister_device(data);
}

static void ft6426_put_supply(void *data)
{
	regulator_put(data);
}

static void ft6426_put_board(void *data)
{
	put_device(data);
}

static void ft6426_put_irq_pins(void *data)
{
	pinctrl_put(data);
}

static int ft6426_select_irq_pins(struct device *dev, struct device *board)
{
	const char *state = "state_eint_as_int";
	struct pinctrl *pins;

	if (of_property_match_string(board->of_node, "pinctrl-names", state) < 0)
		return 0;

	pins = pinctrl_get_select(board, state);
	if (IS_ERR(pins)) {
		dev_info(dev, "m3_touch: %s: %ld\n", state, PTR_ERR(pins));
		return PTR_ERR(pins);
	}

	return devm_add_action_or_reset(dev, ft6426_put_irq_pins, pins);
}

static int ft6426_read_board(struct i2c_client *client, struct ft6426 *ts)
{
	struct device *dev = &client->dev;
	struct platform_device *board;
	struct device_node *node;
	int ret;

	node = of_find_compatible_node(NULL, NULL, "mediatek,touch");
	if (!node)
		return -ENODEV;
	board = of_find_device_by_node(node);
	of_node_put(node);
	if (!board)
		return -EPROBE_DEFER;

	ret = devm_add_action_or_reset(dev, ft6426_put_board, &board->dev);
	if (ret)
		return ret;
	ts->board_dev = &board->dev;

	ret = of_property_read_u32_array(board->dev.of_node, "tpd-resolution",
					 ts->size, ARRAY_SIZE(ts->size));
	if (ret)
		return ret;
	if (!ts->size[0] || !ts->size[1] ||
	    ts->size[0] > 0xfff || ts->size[1] > 0xfff)
		return -EINVAL;

	ts->irq = client->irq ?: of_irq_get(board->dev.of_node, 0);
	if (ts->irq <= 0)
		return ts->irq ?: -EINVAL;

	ts->supply = regulator_get_optional(&board->dev, "vtouch");
	if (IS_ERR(ts->supply))
		return PTR_ERR(ts->supply);
	ret = devm_add_action_or_reset(dev, ft6426_put_supply, ts->supply);
	if (ret)
		return ret;

	if (regulator_count_voltages(ts->supply) > 0)
		return regulator_set_voltage(ts->supply, 2800000, 3300000);

	return 0;
}

static int ft6426_register_input(struct device *dev, struct ft6426 *ts)
{
	struct input_dev *input;
	unsigned int i;
	int ret;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	input->name = "fts_ts";
	input->id.bustype = BUS_I2C;
	input_set_capability(input, EV_KEY, KEY_POWER);
	for (i = 0; i < ARRAY_SIZE(ft6426_gesture_keys); i++)
		if (ft6426_gesture_keys[i])
			input_set_capability(input, EV_KEY, ft6426_gesture_keys[i]);
	input_set_abs_params(input, ABS_MT_POSITION_X, 0, ts->size[0], 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, ts->size[1], 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	ret = input_mt_init_slots(input, FT6426_MAX_CONTACTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;
	ts->input = input;

	ret = devm_add_action_or_reset(dev, ft6426_power_off, ts);
	if (ret)
		return ret;
	ret = ft6426_power_on(ts);
	if (ret) {
		dev_dbg(dev, "could not identify FT6426: %d\n", ret);
		return ret;
	}

	return input_register_device(input);
}

static void fts_register_hardware_info(struct ft6426 *ts)
{
	char name[sizeof("fts_ts_fw[0xff]")];
	u8 firmware;

	if (ft6426_read(ts, FT6426_REG_FIRMWARE_VERSION, &firmware, 1))
		return;

	scnprintf(name, sizeof(name), "fts_ts_fw[0x%x]", firmware);
	ai_set_device_info(AI_DEVICE_TOUCHSCREEN, name, "aiui", "00");
}

static int ft6426_read_status(struct ft6426 *ts, u8 reg, u8 *value)
{
	lockdep_assert_held(&ts->power_lock);
	if (ts->suspended)
		return -EHOSTDOWN;

	return ft6426_read(ts, reg, value, 1);
}

static ssize_t fts_tpfwver_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	u8 version;
	int ret;

	mutex_lock(&ts->power_lock);
	ret = ft6426_read_status(ts, FT6426_REG_FIRMWARE_VERSION, &version);
	mutex_unlock(&ts->power_lock);
	if (ret || !version || version == 0xff)
		return scnprintf(buf, PAGE_SIZE, "get tp fw version fail!\n");

	return scnprintf(buf, PAGE_SIZE, "%02x\n", version);
}

static ssize_t fts_driverinfo_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct ft6426 *ts = dev_get_drvdata(dev);

	/* The two GPIO numbers in this report are legacy TPD pin selectors. */
	return scnprintf(buf, PAGE_SIZE,
			 "Driver Ver:Focaltech V3.4 20211214\n"
			 "Resolution:(0,0)~(%u,%u)\n"
			 "Max Touchs:%u\n"
			 "reset gpio:0,int gpio:1,irq:%d\n"
			 "IC ID:0x%04x\n"
			 "BUS:I2C,addr:0x%x\n",
			 ts->size[0], ts->size[1], FT6426_MAX_CONTACTS,
			 ts->irq, FT6426_CHIP_ID, ts->bus_client->addr);
}

static ssize_t fts_dumpreg_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	static const struct {
		const char *label;
		u8 reg;
	} registers[] = {
		{ "Power Mode", FT6426_REG_POWER_MODE },
		{ "FW Ver", FT6426_REG_FIRMWARE_VERSION },
		{ "LCD Initcode Ver", FT6426_REG_LCD_INIT_VERSION },
		{ "Param Ver", FT6426_REG_PARAM_VERSION },
		{ "Param status", FT6426_REG_PARAM_STATUS },
		{ "Vendor ID", FT6426_REG_VENDOR_ID },
		{ "Gesture Mode", FT6426_REG_GESTURE_MODE },
		{ "charge stat", FT6426_REG_CHARGER_MODE },
		{ "INT count", FT6426_REG_INT_COUNT },
		{ "ESD count", FT6426_REG_ESD_COUNT },
	};
	unsigned int i;
	ssize_t len = 0;
	u8 value;
	int ret = 0;

	mutex_lock(&ts->power_lock);
	for (i = 0; i < ARRAY_SIZE(registers); i++) {
		ret = ft6426_read_status(ts, registers[i].reg, &value);
		if (ret)
			break;
		len += scnprintf(buf + len, PAGE_SIZE - len, "%s:0x%02x\n",
				 registers[i].label, value);
	}
	mutex_unlock(&ts->power_lock);

	return ret ? ret : len;
}

static ssize_t fts_read_only_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	/* These factory attributes expose mode 0644 and reject writes. */
	return -EPERM;
}

static ssize_t fts_tpbuf_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	ssize_t len;
	unsigned int i;

	mutex_lock(&ts->report_lock);
	len = scnprintf(buf, PAGE_SIZE, "touch point buffer:\n");
	for (i = 0; i < sizeof(ts->touch_point); i++)
		len += scnprintf(buf + len, PAGE_SIZE - len, "%02x ",
				 ts->touch_point[i]);
	mutex_unlock(&ts->report_lock);

	return len + scnprintf(buf + len, PAGE_SIZE - len, "\n");
}

static ssize_t fts_gesture_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	bool enabled;
	u8 mode = 0;
	int ret = 0;

	mutex_lock(&ts->power_lock);
	enabled = ts->gesture_enabled;
	if (!ts->suspended || ts->gesture_active)
		ret = ft6426_read(ts, FT6426_REG_GESTURE_MODE, &mode, 1);
	mutex_unlock(&ts->power_lock);
	if (ret)
		return ret;

	return scnprintf(buf, PAGE_SIZE, "Gesture Mode:%s\nReg(0xD0)=%u\n",
			 enabled ? "On" : "Off", mode);
}

static ssize_t fts_gesture_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct ft6426 *ts = dev_get_drvdata(dev);

	if (count && (buf[0] == '0' || buf[0] == '1')) {
		mutex_lock(&ts->power_lock);
		WRITE_ONCE(ts->gesture_enabled, buf[0] == '1');
		mutex_unlock(&ts->power_lock);
	}
	return count;
}

static ssize_t fts_gesture_buf_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	struct ft6426_gesture *gesture = &ts->gesture;
	ssize_t len;
	int i;

	mutex_lock(&ts->gesture_lock);
	len = scnprintf(buf, PAGE_SIZE, "Gesture ID:%u\nGesture PointNum:%u\n"
			"Gesture Points Buffer:\n", gesture->id, gesture->points);
	for (i = 0; i < FT6426_GESTURE_POINTS; i++) {
		len += scnprintf(buf + len, PAGE_SIZE - len, "%3d(%4u,%4u) ",
				 i, gesture->x[i], gesture->y[i]);
		if (i == 3)
			buf[len++] = '\n';
	}
	mutex_unlock(&ts->gesture_lock);
	buf[len++] = '\n';
	return len;
}

static ssize_t fts_gesture_bm_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	u8 mode;

	mutex_lock(&ts->gesture_lock);
	mode = ts->gesture_bmode;
	mutex_unlock(&ts->gesture_lock);

	return scnprintf(buf, PAGE_SIZE, "gesture bmode:%u\n", mode);
}

static ssize_t fts_gesture_bm_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	int mode;

	if (sscanf(buf, "%d", &mode) == 1) {
		mutex_lock(&ts->gesture_lock);
		ts->gesture_bmode = mode;
		mutex_unlock(&ts->gesture_lock);
	}
	return count;
}

static DEVICE_ATTR(fts_gesture_mode, 0644, fts_gesture_show, fts_gesture_store);
static DEVICE_ATTR(fts_gesture_buf, 0644, fts_gesture_buf_show, fts_read_only_store);
static DEVICE_ATTR_RW(fts_gesture_bm);

static struct attribute *fts_gesture_mode_attrs[] = {
	&dev_attr_fts_gesture_mode.attr,
	&dev_attr_fts_gesture_buf.attr,
	&dev_attr_fts_gesture_bm.attr,
	NULL,
};

static const struct attribute_group fts_gesture_group = {
	.attrs = fts_gesture_mode_attrs,
};

static ssize_t fts_esdcheck_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	bool enabled;

	mutex_lock(&ts->power_lock);
	enabled = ts->esd_enabled;
	mutex_unlock(&ts->power_lock);

	return scnprintf(buf, PAGE_SIZE, "Esd check: %s\n", enabled ? "On" : "Off");
}

static ssize_t fts_esdcheck_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct ft6426 *ts = dev_get_drvdata(dev);

	if (count && (buf[0] == '0' || buf[0] == '1')) {
		mutex_lock(&ts->power_lock);
		ts->esd_enabled = buf[0] == '1';
		fts_esdcheck_switch(ts, ts->esd_enabled && !ts->suspended);
		mutex_unlock(&ts->power_lock);
	}
	return count;
}

static ssize_t fts_prc_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	bool enabled;

	mutex_lock(&ts->report_lock);
	enabled = ts->prc_enabled;
	mutex_unlock(&ts->report_lock);

	return scnprintf(buf, PAGE_SIZE, "PRC: %s\n",
			 enabled ? "Enable" : "Disable");
}

static ssize_t fts_prc_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct ft6426 *ts = dev_get_drvdata(dev);

	if (count && (buf[0] == '0' || buf[0] == '1')) {
		mutex_lock(&ts->report_lock);
		ts->prc_enabled = buf[0] == '1';
		if (!ts->prc_enabled)
			cancel_delayed_work(&ts->prc_work);
		mutex_unlock(&ts->report_lock);
	}
	return count;
}

static DEVICE_ATTR(fts_esd_mode, 0644, fts_esdcheck_show, fts_esdcheck_store);
static DEVICE_ATTR_RW(fts_prc);

static ssize_t fts_irq_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	struct irq_desc *desc = irq_to_desc(ts->irq);
	unsigned int depth;

	if (!desc)
		return -ENODEV;

	mutex_lock(&ts->power_lock);
	depth = READ_ONCE(desc->depth);
	mutex_unlock(&ts->power_lock);

	return scnprintf(buf, PAGE_SIZE, "irq_depth:%u\n", depth);
}

static ssize_t fts_irq_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	bool mask;

	if (!count || (buf[0] != '0' && buf[0] != '1'))
		return count;
	mask = buf[0] == '0';

	mutex_lock(&ts->power_lock);
	if (ts->irq_masked != mask) {
		ts->irq_masked = mask;
		/* Keep the manual disable reference separate from suspend. */
		if (mask) {
			disable_irq(ts->irq);
			cancel_delayed_work(&ts->prc_work);
			ft6426_release(ts);
		} else {
			enable_irq(ts->irq);
		}
	}
	mutex_unlock(&ts->power_lock);

	return count;
}

static ssize_t fts_log_level_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct ft6426 *ts = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "log level:%d\n", READ_ONCE(ts->log_level));
}

static ssize_t fts_log_level_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	int level;

	if (kstrtoint(buf, 10, &level))
		return -EINVAL;

	WRITE_ONCE(ts->log_level, level);
	return count;
}

static ssize_t fts_hw_reset_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	int ret;

	/* The legacy read request resets the controller. */
	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;

	mutex_lock(&ts->power_lock);
	ret = ts->suspended ? -EHOSTDOWN : ft6426_reset_and_restore(ts);
	mutex_unlock(&ts->power_lock);
	if (ret)
		return ret;

	return scnprintf(buf, PAGE_SIZE, "hw reset executed\n");
}

static DEVICE_ATTR_RW(fts_irq);
static DEVICE_ATTR_RW(fts_log_level);
static DEVICE_ATTR(fts_hw_reset, 0644, fts_hw_reset_show, fts_read_only_store);

struct ft6426_mode_attribute {
	struct device_attribute attr;
	enum ft6426_mode mode;
};

static ssize_t fts_mode_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	enum ft6426_mode mode =
		container_of(attr, struct ft6426_mode_attribute, attr)->mode;
	u8 reg = ft6426_modes[mode].reg;
	const char *label = ft6426_modes[mode].label;
	bool enabled;
	u8 value;
	int ret;

	mutex_lock(&ts->power_lock);
	ret = ft6426_read_status(ts, reg, &value);
	enabled = ts->modes & BIT(mode);
	mutex_unlock(&ts->power_lock);
	if (ret)
		return ret;

	return scnprintf(buf, PAGE_SIZE, "%s Mode:%s\n%s Reg(0x%02X):%u\n",
			 label, enabled ? "On" : "Off", label, reg, value);
}

static ssize_t fts_mode_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct ft6426 *ts = dev_get_drvdata(dev);
	enum ft6426_mode mode =
		container_of(attr, struct ft6426_mode_attribute, attr)->mode;
	bool enabled;
	int ret;

	if (!count || (buf[0] != '0' && buf[0] != '1'))
		return -EINVAL;
	enabled = buf[0] == '1';

	mutex_lock(&ts->power_lock);
	if (ts->suspended) {
		ret = -EHOSTDOWN;
	} else {
		ret = i2c_smbus_write_byte_data(ts->bus_client,
					       ft6426_modes[mode].reg, enabled);
		if (ret == 0)
			__assign_bit(mode, &ts->modes, enabled);
	}
	mutex_unlock(&ts->power_lock);
	if (ret)
		return ret;

	return count;
}

static DEVICE_ATTR(fts_driver_info, 0644, fts_driverinfo_show,
		   fts_read_only_store);
static DEVICE_ATTR(fts_fw_version, 0644, fts_tpfwver_show, fts_read_only_store);
static DEVICE_ATTR(fts_dump_reg, 0644, fts_dumpreg_show, fts_read_only_store);
static DEVICE_ATTR(fts_touch_point, 0644, fts_tpbuf_show, fts_read_only_store);

static struct ft6426_mode_attribute dev_attr_fts_glove_mode = {
	.attr = __ATTR(fts_glove_mode, 0644, fts_mode_show, fts_mode_store),
	.mode = FT6426_GLOVE,
};
static struct ft6426_mode_attribute dev_attr_fts_cover_mode = {
	.attr = __ATTR(fts_cover_mode, 0644, fts_mode_show, fts_mode_store),
	.mode = FT6426_COVER,
};
static struct ft6426_mode_attribute dev_attr_fts_charger_mode = {
	.attr = __ATTR(fts_charger_mode, 0644, fts_mode_show, fts_mode_store),
	.mode = FT6426_CHARGER,
};

static struct attribute *fts_attributes[] = {
	&dev_attr_fts_driver_info.attr,
	&dev_attr_fts_fw_version.attr,
	&dev_attr_fts_dump_reg.attr,
	&dev_attr_fts_touch_point.attr,
	&dev_attr_fts_glove_mode.attr.attr,
	&dev_attr_fts_cover_mode.attr.attr,
	&dev_attr_fts_charger_mode.attr.attr,
	&dev_attr_fts_esd_mode.attr,
	&dev_attr_fts_prc.attr,
	&dev_attr_fts_irq.attr,
	&dev_attr_fts_log_level.attr,
	&dev_attr_fts_hw_reset.attr,
	NULL,
};

static const struct attribute_group fts_attribute_group = {
	.attrs = fts_attributes,
};

static int fts_ts_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ft6426 *ts;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;
	ts->dev = dev;

	ret = ft6426_read_board(client, ts);
	if (ret)
		return ret;

	ts->bus_client = client;
	if (client->addr == FT6426_M3_DT_ADDR) {
		/*
		 * Keep the stock OF node and reserve the controller's wire
		 * address. The touch-ID channel is attached to the OF node.
		 */
		ts->bus_client = i2c_new_dummy_device(client->adapter, FT6426_I2C_ADDR);
		if (IS_ERR(ts->bus_client))
			return PTR_ERR(ts->bus_client);
		ret = devm_add_action_or_reset(dev, ft6426_unregister_dummy,
					       ts->bus_client);
		if (ret)
			return ret;
	} else if (client->addr != FT6426_I2C_ADDR) {
		return -ENODEV;
	}

	ts->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ts->reset))
		return PTR_ERR(ts->reset);
	ret = gpiod_direction_output_raw(ts->reset, 0);
	if (ret)
		return ret;

	mutex_init(&ts->power_lock);
	mutex_init(&ts->gesture_lock);
	mutex_init(&ts->report_lock);
	INIT_DELAYED_WORK(&ts->esd_work, esdcheck_func);
	INIT_DELAYED_WORK(&ts->prc_work, fts_prc_func);
	ts->last_irq = jiffies;
	ts->log_level = 1;
	i2c_set_clientdata(client, ts);
	ret = ft6426_register_input(dev, ts);
	if (ret)
		return ret;
	ret = ft6426_select_irq_pins(dev, ts->board_dev);
	if (ret)
		return ret;

	if (IS_ENABLED(CONFIG_AI_BSP_MTK_DEVICE_CHECK))
		fts_register_hardware_info(ts);

	ret = devm_request_threaded_irq(dev, ts->irq, NULL, fts_irq_handler,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"fts_ts", ts);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, ft6426_stop_watchdogs, ts);
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, ft6426_disable_gesture_wake, ts);
	if (ret)
		return ret;

	if (drm_is_panel_follower(dev)) {
		ts->panel_follower.funcs = &ft6426_panel_ops;
		ts->display_off = true;
		INIT_WORK(&ts->display_on_work, ft6426_display_on_work);
		/* Registered first, so it runs after the follower is removed. */
		ret = devm_add_action_or_reset(dev, ft6426_cancel_display_on, ts);
		if (ret)
			return ret;
		ret = drm_panel_add_follower(dev, &ts->panel_follower);
		if (ret)
			return dev_err_probe(dev, ret, "cannot follow panel\n");
		ret = devm_add_action_or_reset(dev, ft6426_remove_follower,
					       &ts->panel_follower);
		if (ret)
			return ret;

		/* A prepared panel has already called our prepare hook. */
		flush_work(&ts->display_on_work);
		mutex_lock(&ts->power_lock);
		ret = ft6426_update_power(ts);
		mutex_unlock(&ts->power_lock);
		if (ret)
			return ret;
	}

	ret = devm_device_add_group(dev, &fts_gesture_group);
	if (ret)
		return ret;

	ret = devm_device_add_group(dev, &fts_attribute_group);
	if (ret)
		return ret;

	if (IS_ENABLED(CONFIG_AI_BSP_DRM_PANEL_AI_ST7785M_1LANE)) {
		ts->dev = dev;
		INIT_WORK(&ts->panel_id_work, ft6426_update_panel_id);
		ret = devm_add_action_or_reset(dev, ft6426_release_panel_id, ts);
		if (ret)
			return ret;
		schedule_work(&ts->panel_id_work);
	}

	/* Stock records a successful load across subsequent detach. */
	WRITE_ONCE(tpd_load_status, 1);
	return 0;
}

static const struct of_device_id ft6426_of_match[] = {
	{ .compatible = "mediatek,cap_touch" },
	{ }
};
MODULE_DEVICE_TABLE(of, ft6426_of_match);

static struct i2c_driver ft6426_driver = {
	.driver = {
		.name = "fts_ts",
		.of_match_table = ft6426_of_match,
		.pm = &ft6426_pm_ops,
		/*
		 * r8e boot time: power-on is a reset, msleep(200) and the
		 * chip-ID read (205 ms in deferred_probe_initcall on PID 1,
		 * 1.65 s when the chip is slow). Stock probes it off the init
		 * thread too; here it overlaps the other deferred probes.
		 */
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = fts_ts_probe,
};

static int __init tpd_driver_init(void)
{
	int ret;

	ret = tpd_log_init();
	if (ret)
		return ret;
	ret = tpd_device_init();
	if (ret)
		goto unregister_log;
	ret = i2c_add_driver(&ft6426_driver);
	if (ret)
		goto unregister_board;

	WRITE_ONCE(tpd_type_cap, 1);
	return 0;

unregister_board:
	tpd_device_exit();
unregister_log:
	tpd_log_exit();
	return ret;
}

static void __exit tpd_driver_exit(void)
{
	i2c_del_driver(&ft6426_driver);
	tpd_device_exit();
	tpd_log_exit();
}

module_init(tpd_driver_init);
module_exit(tpd_driver_exit);

MODULE_DESCRIPTION("Acer M3 FocalTech FT6426 touchscreen");
MODULE_LICENSE("GPL");
