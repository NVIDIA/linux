// SPDX-License-Identifier: GPL-2.0-only
/*
 * GPIO fan-out driver
 *
 * Virtual single-line GPIO chip that forwards writes to all GPIOs
 * listed in the "gpios" device-tree property. Reads return the last
 * value successfully written to all outputs, not the physical pin states.
 *
 * The consumer (e.g. mmc-pwrseq-emmc) controls reset pulse timing and
 * issues both the assertion and deassertion writes.
 *
 * Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
 */

#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

struct gpio_fanout {
	struct gpio_chip gc;
	struct gpio_descs *outputs;
	raw_spinlock_t lock;
	int cached_val;
};

static int gpio_fanout_get(struct gpio_chip *gc, unsigned int offset)
{
	struct gpio_fanout *fan = gpiochip_get_data(gc);

	return READ_ONCE(fan->cached_val);
}

static int gpio_fanout_set(struct gpio_chip *gc, unsigned int offset,
			   int value)
{
	struct gpio_fanout *fan = gpiochip_get_data(gc);
	unsigned long flags;
	int i, ret = 0;

	raw_spin_lock_irqsave(&fan->lock, flags);

	/*
	 * Attempt every output, even on error, so one failed write cannot
	 * prevent deassertion on the remaining lines. Do not retry or roll
	 * back here: extra edges could reset a device again.
	 */
	for (i = 0; i < fan->outputs->ndescs; i++) {
		int err = gpiod_set_value(fan->outputs->desc[i], value);

		if (err && !ret)
			ret = err;
	}

	if (!ret)
		WRITE_ONCE(fan->cached_val, value);

	raw_spin_unlock_irqrestore(&fan->lock, flags);

	if (!ret)
		dev_dbg(fan->gc.parent, "fanout %s all %d GPIOs\n",
			value ? "assert" : "deassert", fan->outputs->ndescs);

	return ret;
}

static int gpio_fanout_direction_output(struct gpio_chip *gc,
					unsigned int offset, int value)
{
	return gpio_fanout_set(gc, offset, value);
}

static int gpio_fanout_get_direction(struct gpio_chip *gc,
				     unsigned int offset)
{
	return GPIO_LINE_DIRECTION_OUT;
}

static int gpio_fanout_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpio_fanout *fan;
	int i;

	fan = devm_kzalloc(dev, sizeof(*fan), GFP_KERNEL);
	if (!fan)
		return -ENOMEM;

	fan->outputs = devm_gpiod_get_array(dev, NULL, GPIOD_OUT_LOW);
	if (IS_ERR(fan->outputs))
		return dev_err_probe(dev, PTR_ERR(fan->outputs),
				     "failed to get output GPIOs\n");

	for (i = 0; i < fan->outputs->ndescs; i++) {
		if (gpiod_cansleep(fan->outputs->desc[i])) {
			dev_err(dev, "GPIO %d is sleepy; cannot fan-out\n", i);
			return -EINVAL;
		}
	}

	raw_spin_lock_init(&fan->lock);

	fan->gc.parent = dev;
	fan->gc.label = dev_name(dev);
	fan->gc.owner = THIS_MODULE;
	fan->gc.base = -1;
	fan->gc.ngpio = 1;
	fan->gc.can_sleep = false;
	fan->gc.get = gpio_fanout_get;
	fan->gc.set = gpio_fanout_set;
	fan->gc.direction_output = gpio_fanout_direction_output;
	fan->gc.get_direction = gpio_fanout_get_direction;

	return devm_gpiochip_add_data(dev, &fan->gc, fan);
}

static const struct of_device_id gpio_fanout_of_match[] = {
	{ .compatible = "gpio-fanout" },
	{ }
};
MODULE_DEVICE_TABLE(of, gpio_fanout_of_match);

static struct platform_driver gpio_fanout_driver = {
	.driver = {
		.name = "gpio-fanout",
		.of_match_table = gpio_fanout_of_match,
	},
	.probe = gpio_fanout_probe,
};
module_platform_driver(gpio_fanout_driver);

MODULE_DESCRIPTION("GPIO fan-out: single virtual line driving multiple physical outputs");
MODULE_LICENSE("GPL");
