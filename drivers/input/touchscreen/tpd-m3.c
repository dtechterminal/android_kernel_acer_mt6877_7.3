// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek touch panel factory interface on the Acer M3.
 */

#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/kref.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/tpd_m3.h>
#include <linux/uaccess.h>

struct tpd_filter {
	u32 enable;
	u32 pixel_density;
	u32 coefficients[12];
	u32 speed[3];
};

/* The stock velocity commands encode no payload but return one word. */
#define TPD_GET_VELOCITY_X	_IO('A', 0)
#define TPD_GET_VELOCITY_Y	_IO('A', 1)
#define TPD_GET_FILTER		_IOWR('A', 2, struct tpd_filter)

struct tpd_device {
	struct miscdevice misc;
	struct kref ref;
	struct tpd_filter filter;
};

static long tpd_unlocked_ioctl(struct file *file, unsigned int cmd,
			       unsigned long arg)
{
	struct tpd_device *tpd = file->private_data;
	int velocity;
	const void *data;
	size_t size;

	switch (cmd) {
	case TPD_GET_VELOCITY_X:
		velocity = READ_ONCE(tpd_v_magnify_x);
		data = &velocity;
		size = sizeof(velocity);
		break;
	case TPD_GET_VELOCITY_Y:
		velocity = READ_ONCE(tpd_v_magnify_y);
		data = &velocity;
		size = sizeof(velocity);
		break;
	case TPD_GET_FILTER:
		data = &tpd->filter;
		size = sizeof(tpd->filter);
		break;
	default:
		return -ENOIOCTLCMD;
	}

	if (!arg)
		return -EINVAL;
	return copy_to_user((void __user *)arg, data, size) ? -EFAULT : 0;
}

#ifdef CONFIG_COMPAT
static long tpd_compat_ioctl(struct file *file, unsigned int cmd,
			     unsigned long arg)
{
	if (cmd != TPD_GET_FILTER)
		return -ENOIOCTLCMD;

	return tpd_unlocked_ioctl(file, cmd, (unsigned long)compat_ptr(arg));
}
#endif

static void tpd_free(struct kref *ref)
{
	kfree(container_of(ref, struct tpd_device, ref));
}

static int tpd_misc_open(struct inode *inode, struct file *file)
{
	struct miscdevice *misc = file->private_data;
	struct tpd_device *tpd = container_of(misc, struct tpd_device, misc);

	kref_get(&tpd->ref);
	file->private_data = tpd;
	return nonseekable_open(inode, file);
}

static int tpd_misc_release(struct inode *inode, struct file *file)
{
	struct tpd_device *tpd = file->private_data;

	kref_put(&tpd->ref, tpd_free);
	return 0;
}

static const struct file_operations tpd_fops = {
	.owner = THIS_MODULE,
	.open = tpd_misc_open,
	.release = tpd_misc_release,
	.unlocked_ioctl = tpd_unlocked_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = tpd_compat_ioctl,
#endif
};

static void tpd_read_filter(struct device_node *node, struct tpd_filter *filter)
{
	of_property_read_u32(node, "tpd-filter-enable", &filter->enable);
	if (!filter->enable)
		return;

	of_property_read_u32(node, "tpd-filter-pixel-density",
			     &filter->pixel_density);
	/* The stock ABI fills three coefficients and returns twelve slots. */
	of_property_read_u32_array(node, "tpd-filter-custom-prameters",
				   filter->coefficients, 3);
	of_property_read_u32_array(node, "tpd-filter-custom-speed",
				   filter->speed, ARRAY_SIZE(filter->speed));
}

static int tpd_probe(struct platform_device *pdev)
{
	struct tpd_device *tpd;
	u32 resolution[2] = {};
	int ret;

	tpd = kzalloc(sizeof(*tpd), GFP_KERNEL);
	if (!tpd)
		return -ENOMEM;

	kref_init(&tpd->ref);
	tpd_read_filter(pdev->dev.of_node, &tpd->filter);
	tpd->misc.minor = MISC_DYNAMIC_MINOR;
	tpd->misc.name = "touch";
	tpd->misc.fops = &tpd_fops;

	ret = misc_register(&tpd->misc);
	if (ret) {
		kref_put(&tpd->ref, tpd_free);
		return ret;
	}
	platform_set_drvdata(pdev, tpd);
	of_property_read_u32_array(pdev->dev.of_node, "tpd-resolution",
				   resolution, ARRAY_SIZE(resolution));
	tpd_m3_set_resolution(resolution[0], resolution[1]);
	return 0;
}

static void tpd_remove(struct platform_device *pdev)
{
	struct tpd_device *tpd = platform_get_drvdata(pdev);

	misc_deregister(&tpd->misc);
	kref_put(&tpd->ref, tpd_free);
}

static const struct of_device_id tpd_of_match[] = {
	{ .compatible = "mediatek,touch" },
	{ }
};
MODULE_DEVICE_TABLE(of, tpd_of_match);

static struct platform_driver tpd_driver = {
	.probe = tpd_probe,
	.remove = tpd_remove,
	.driver = {
		.name = "mtk-tpd",
		.of_match_table = tpd_of_match,
	},
};

int __init tpd_device_init(void)
{
	return platform_driver_register(&tpd_driver);
}
void tpd_device_exit(void)
{
	platform_driver_unregister(&tpd_driver);
}

MODULE_DESCRIPTION("Acer M3 MediaTek touch panel factory interface");
MODULE_LICENSE("GPL");
