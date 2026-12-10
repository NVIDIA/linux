// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the GPIO fan-out driver
 *
 * Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
 */

#include <kunit/device.h>
#include <kunit/platform_device.h>
#include <kunit/resource.h>
#include <kunit/test.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/gpio/machine.h>
#include <linux/module.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>

#define GPIO_FANOUT_TEST_DEVICE "gpio-fanout.0"
#define GPIO_FANOUT_TEST_BACKING "gpio-fanout-kunit-backing"
#define GPIO_FANOUT_TEST_LINES 2

struct gpio_fanout_test_line {
	int value;
	int error;
	unsigned int writes;
};

struct gpio_fanout_test {
	struct gpio_chip backing;
	struct gpio_desc *output;
	struct gpio_fanout_test_line lines[GPIO_FANOUT_TEST_LINES];
};

static int gpio_fanout_test_get(struct gpio_chip *chip, unsigned int offset)
{
	struct gpio_fanout_test *ctx = gpiochip_get_data(chip);

	return ctx->lines[offset].value;
}

static int gpio_fanout_test_set(struct gpio_chip *chip, unsigned int offset,
				int value)
{
	struct gpio_fanout_test *ctx = gpiochip_get_data(chip);
	struct gpio_fanout_test_line *line = &ctx->lines[offset];

	line->writes++;
	if (line->error)
		return line->error;

	line->value = value;
	return 0;
}

KUNIT_DEFINE_ACTION_WRAPPER(gpio_fanout_test_remove_lookup,
			    gpiod_remove_lookup_table, struct gpiod_lookup_table *)
KUNIT_DEFINE_ACTION_WRAPPER(gpio_fanout_test_put, gpiod_put, struct gpio_desc *)

static int gpio_fanout_test_add_lookup(struct kunit *test, const char *dev_id,
				       const char *chip_label, unsigned int count)
{
	struct gpiod_lookup_table *lookup;
	unsigned int i;

	lookup = kunit_kzalloc(test, struct_size(lookup, table, count + 1),
			       GFP_KERNEL);
	if (!lookup)
		return -ENOMEM;

	lookup->dev_id = dev_id;
	for (i = 0; i < count; i++)
		lookup->table[i] = GPIO_LOOKUP_IDX(chip_label, i, NULL, i,
						   GPIO_ACTIVE_HIGH);

	gpiod_add_lookup_table(lookup);
	return kunit_add_action_or_reset(test, gpio_fanout_test_remove_lookup,
					 lookup);
}

static int gpio_fanout_test_init(struct kunit *test)
{
	struct gpio_fanout_test *ctx;
	struct platform_device *pdev;
	struct device *dev;
	int ret;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	dev = kunit_device_register(test, "gpio-fanout-kunit");
	if (IS_ERR(dev))
		return PTR_ERR(dev);

	ctx->backing = (struct gpio_chip) {
		.label = GPIO_FANOUT_TEST_BACKING,
		.parent = dev,
		.owner = THIS_MODULE,
		.base = -1,
		.ngpio = GPIO_FANOUT_TEST_LINES,
		.get = gpio_fanout_test_get,
		.set = gpio_fanout_test_set,
		.direction_output = gpio_fanout_test_set,
	};

	ret = devm_gpiochip_add_data(dev, &ctx->backing, ctx);
	if (ret)
		return ret;

	ret = gpio_fanout_test_add_lookup(test, GPIO_FANOUT_TEST_DEVICE,
					  GPIO_FANOUT_TEST_BACKING,
					  GPIO_FANOUT_TEST_LINES);
	if (ret)
		return ret;

	pdev = kunit_platform_device_alloc(test, "gpio-fanout", 0);
	if (!pdev)
		return -ENOMEM;

	ret = kunit_platform_device_add(test, pdev);
	if (ret)
		return ret;

	ret = gpio_fanout_test_add_lookup(test, dev_name(dev),
					  GPIO_FANOUT_TEST_DEVICE, 1);
	if (ret)
		return ret;

	ctx->output = gpiod_get(dev, NULL, GPIOD_OUT_LOW);
	if (IS_ERR(ctx->output))
		return PTR_ERR(ctx->output);

	ret = kunit_add_action_or_reset(test, gpio_fanout_test_put, ctx->output);
	if (ret)
		return ret;

	ctx->lines[0].writes = 0;
	ctx->lines[1].writes = 0;
	test->priv = ctx;
	return 0;
}

static void gpio_fanout_test_success(struct kunit *test)
{
	struct gpio_fanout_test *ctx = test->priv;

	KUNIT_ASSERT_EQ(test, gpiod_set_value(ctx->output, 1), 0);
	KUNIT_EXPECT_EQ(test, ctx->lines[0].value, 1);
	KUNIT_EXPECT_EQ(test, ctx->lines[1].value, 1);
	KUNIT_EXPECT_EQ(test, gpiod_get_value(ctx->output), 1);

	KUNIT_ASSERT_EQ(test, gpiod_set_value(ctx->output, 0), 0);
	KUNIT_EXPECT_EQ(test, ctx->lines[0].value, 0);
	KUNIT_EXPECT_EQ(test, ctx->lines[1].value, 0);
	KUNIT_EXPECT_EQ(test, gpiod_get_value(ctx->output), 0);
	KUNIT_EXPECT_EQ(test, ctx->lines[0].writes, 2U);
	KUNIT_EXPECT_EQ(test, ctx->lines[1].writes, 2U);
}

static void gpio_fanout_test_partial_failure(struct kunit *test)
{
	struct gpio_fanout_test *ctx = test->priv;

	ctx->lines[0].error = -EIO;
	KUNIT_EXPECT_EQ(test, gpiod_set_value(ctx->output, 1), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->lines[0].value, 0);
	KUNIT_EXPECT_EQ(test, ctx->lines[1].value, 1);
	KUNIT_EXPECT_EQ(test, gpiod_get_value(ctx->output), 0);
	KUNIT_EXPECT_EQ(test, ctx->lines[0].writes, 1U);
	KUNIT_EXPECT_EQ(test, ctx->lines[1].writes, 1U);

	ctx->lines[0].error = 0;
	KUNIT_ASSERT_EQ(test, gpiod_set_value(ctx->output, 1), 0);

	ctx->lines[0].error = -EIO;
	KUNIT_EXPECT_EQ(test, gpiod_set_value(ctx->output, 0), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->lines[0].value, 1);
	KUNIT_EXPECT_EQ(test, ctx->lines[1].value, 0);
	KUNIT_EXPECT_EQ(test, gpiod_get_value(ctx->output), 1);
	KUNIT_EXPECT_EQ(test, ctx->lines[0].writes, 3U);
	KUNIT_EXPECT_EQ(test, ctx->lines[1].writes, 3U);
}

static void gpio_fanout_test_first_error(struct kunit *test)
{
	struct gpio_fanout_test *ctx = test->priv;

	ctx->lines[0].error = -EIO;
	ctx->lines[1].error = -ENODEV;

	KUNIT_EXPECT_EQ(test, gpiod_set_value(ctx->output, 1), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->lines[0].writes, 1U);
	KUNIT_EXPECT_EQ(test, ctx->lines[1].writes, 1U);
	KUNIT_EXPECT_EQ(test, gpiod_get_value(ctx->output), 0);
}

static struct kunit_case gpio_fanout_test_cases[] = {
	KUNIT_CASE(gpio_fanout_test_success),
	KUNIT_CASE(gpio_fanout_test_partial_failure),
	KUNIT_CASE(gpio_fanout_test_first_error),
	{}
};

static struct kunit_suite gpio_fanout_test_suite = {
	.name = "gpio-fanout",
	.init = gpio_fanout_test_init,
	.test_cases = gpio_fanout_test_cases,
};
kunit_test_suite(gpio_fanout_test_suite);

MODULE_DESCRIPTION("KUnit tests for GPIO fan-out");
MODULE_LICENSE("GPL");
