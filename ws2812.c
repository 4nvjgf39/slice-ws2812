/*
 * Raspberry Pi WS2812 PWM driver
 *
 * Written by: Gordon Hollingworth <gordon@fiveninjas.com>
 * Based on DMA PWM driver from Jonathan Bell <jonathan@raspberrypi.org>
 * Copyright (C) 2014 Raspberry Pi Ltd.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/cdev.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/gpio/consumer.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/version.h>
#include <asm-generic/ioctl.h>

#define DRIVER_NAME "ws2812"
#define BCM2835_BUS_BASE 0x7e000000
#define BYTES_PER_LED 12
#define RESET_BYTES ((50 * 24) / 80)
#define PWM_CTL 0x0
#define PWM_DMAC 0x8
#define PWM_RNG1 0x10
#define PWM_DAT1 0x14
#define PWM_FIFO1 0x18

struct ws2812_state {
	struct device *dev;
	struct cdev cdev;
	struct class *cl;
	struct dma_chan *dma_chan;
	void __iomem *ioaddr;
	phys_addr_t phys_addr;
	uint8_t *buffer;
	uint32_t *pixbuf;
	struct gpio_desc *led_en;
	struct mutex transfer_lock;
	unsigned char brightness;
	u32 invert;
	u32 num_leds;
};

/* The context remains alive on the caller's stack until completion. */
struct ws2812_dma_transfer {
	struct device *dev;
	struct completion done;
	dma_addr_t dma_addr;
	size_t length;
};

static dev_t devid;

static void pwm_writel(struct ws2812_state *state, u32 val, u32 reg)
{
	writel(val, state->ioaddr + reg);
}

static int pwm_init(struct ws2812_state *state)
{
	u32 reg;

	pwm_writel(state, 32, PWM_RNG1);
	pwm_writel(state, 0, PWM_DAT1);
	reg = (1 << 0) | (1 << 1) | (state->invert << 4) |
	      (1 << 5) | (1 << 6) | (1 << 7) | (state->invert << 11);
	pwm_writel(state, reg, PWM_CTL);
	reg = (1 << 31) | (4 << 8) | 8;
	pwm_writel(state, reg, PWM_DMAC);
	return 0;
}

/* DMA callback: unmap precisely the mapping created for this transfer. */
static void ws2812_callback(void *param)
{
	struct ws2812_dma_transfer *transfer = param;

	dma_unmap_single(transfer->dev, transfer->dma_addr, transfer->length,
			 DMA_TO_DEVICE);
	complete(&transfer->done);
}

/* Caller must hold transfer_lock, including while modifying the DMA buffer. */
static int issue_dma(struct ws2812_state *state, uint8_t *buffer, size_t length)
{
	struct ws2812_dma_transfer transfer;
	struct dma_async_tx_descriptor *desc;
	dma_cookie_t cookie;

	transfer.dev = state->dev;
	transfer.length = length;
	init_completion(&transfer.done);
	transfer.dma_addr = dma_map_single(transfer.dev, buffer, transfer.length,
					   DMA_TO_DEVICE);
	if (dma_mapping_error(transfer.dev, transfer.dma_addr)) {
		dev_err(transfer.dev, "Failed to map buffer for DMA\n");
		return -EIO;
	}

	desc = dmaengine_prep_slave_single(state->dma_chan, transfer.dma_addr,
					  transfer.length, DMA_TO_DEVICE,
					  DMA_PREP_INTERRUPT);
	if (!desc) {
		dev_err(transfer.dev, "Failed to prep the DMA transfer\n");
		dma_unmap_single(transfer.dev, transfer.dma_addr, transfer.length,
				 DMA_TO_DEVICE);
		return -EIO;
	}

	desc->callback = ws2812_callback;
	desc->callback_param = &transfer;
	cookie = dmaengine_submit(desc);
	if (dma_submit_error(cookie)) {
		dev_err(transfer.dev, "Failed to submit the DMA transfer\n");
		dma_unmap_single(transfer.dev, transfer.dma_addr, transfer.length,
				 DMA_TO_DEVICE);
		return -EIO;
	}

	dma_async_issue_pending(state->dma_chan);
	wait_for_completion(&transfer.done);
	return 0;
}

static int clear_leds(struct ws2812_state *state)
{
	size_t led_bytes = (size_t)state->num_leds * BYTES_PER_LED;
	int ret, i;

	mutex_lock(&state->transfer_lock);
	memset(state->buffer, 0x88, led_bytes);
	for (i = 0; i < RESET_BYTES; i++)
		state->buffer[led_bytes + i] = 0;
	ret = issue_dma(state, state->buffer, led_bytes + RESET_BYTES);
	mutex_unlock(&state->transfer_lock);
	return ret;
}

static int ws2812_open(struct inode *inode, struct file *file)
{
	struct ws2812_state *state = container_of(inode->i_cdev,
							  struct ws2812_state, cdev);
	file->private_data = state;
	return 0;
}

/* WS2812B gamma correction. */
static unsigned char gamma_(unsigned char brightness, unsigned char val)
{
	static const unsigned char GammaE[256] = {
		0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
		0,0,0,0,0,0,1,1,1,1,1,1,1,2,2,2,
		2,2,2,3,3,3,3,3,4,4,4,4,5,5,5,5,
		6,6,6,7,7,7,8,8,8,9,9,9,10,10,11,11,
		11,12,12,13,13,13,14,14,15,15,16,16,17,17,18,18,
		19,19,20,21,21,22,22,23,23,24,25,25,26,27,27,28,
		29,29,30,31,31,32,33,34,34,35,36,37,37,38,39,40,
		40,41,42,43,44,45,46,46,47,48,49,50,51,52,53,54,
		55,56,57,58,59,60,61,62,63,64,65,66,67,68,69,70,
		71,72,73,74,76,77,78,79,80,81,83,84,85,86,88,89,
		90,91,93,94,95,96,98,99,100,102,103,104,106,107,109,110,
		111,113,114,116,117,119,120,121,123,124,126,128,129,131,132,134,
		135,137,138,140,142,143,145,146,148,150,151,153,155,157,158,160,
		162,163,165,167,169,170,172,174,176,178,179,181,183,185,187,189,
		191,193,194,196,198,200,202,204,206,208,210,212,214,216,218,220,
		222,224,227,229,231,233,235,237,239,241,244,246,248,250,252,255
	};

	return GammaE[((unsigned int)val * brightness) / 255];
}

static unsigned char *led_encode(struct ws2812_state *state, int rgb,
				unsigned char *buf)
{
	unsigned char red = gamma_(state->brightness, rgb >> 8);
	unsigned char blu = gamma_(state->brightness, rgb);
	unsigned char grn = gamma_(state->brightness, rgb >> 16);
	unsigned int rearrange = red + (blu << 8) + (grn << 16);
	int i;

	for (i = 11; i >= 0; i--) {
		switch (rearrange & 3) {
		case 0: *buf++ = 0x88; break;
		case 1: *buf++ = 0x8e; break;
		case 2: *buf++ = 0xe8; break;
		case 3: *buf++ = 0xee; break;
		}
		rearrange >>= 2;
	}
	return buf;
}

static ssize_t ws2812_write(struct file *filp, const char __user *buf,
			    size_t count, loff_t *pos)
{
	struct ws2812_state *state = filp->private_data;
	uint32_t *p_rgb;
	uint8_t *p_buffer;
	int i, num_leds;
	size_t length;
	int ret;

	num_leds = min_t(size_t, count / sizeof(u32), state->num_leds);
	if (mutex_lock_interruptible(&state->transfer_lock))
		return -ERESTARTSYS;

	if (copy_from_user(state->pixbuf, buf, num_leds * sizeof(u32))) {
		mutex_unlock(&state->transfer_lock);
		return -EFAULT;
	}

	p_rgb = state->pixbuf;
	p_buffer = state->buffer;
	for (i = 0; i < num_leds; i++)
		p_buffer = led_encode(state, *p_rgb++, p_buffer);
	memset(p_buffer, 0, RESET_BYTES);
	length = (size_t)(p_buffer - state->buffer) + RESET_BYTES;

	ret = issue_dma(state, state->buffer, length);
	mutex_unlock(&state->transfer_lock);
	if (ret)
		return ret;
	return count;
}

static const struct file_operations ws2812_fops = {
	.owner = THIS_MODULE,
	.llseek = no_llseek,
	.write = ws2812_write,
	.open = ws2812_open,
};

static int ws2812_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *node = dev->of_node;
	struct ws2812_state *state;
	struct dma_slave_config cfg = {
		.src_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES,
		.dst_addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES,
		.direction = DMA_MEM_TO_DEV,
		.src_addr = 0,
	};
	const __be32 *addr;
	struct resource *res;
	phys_addr_t peri_phys_base = 0;
	int ret;

	if (!node) {
		dev_err(dev, "Require device tree entry\n");
		return -EINVAL;
	}
	state = devm_kzalloc(dev, sizeof(*state), GFP_KERNEL);
	if (!state)
		return -ENOMEM;
	state->dev = dev;
	state->brightness = 255;
	mutex_init(&state->transfer_lock);

	ret = alloc_chrdev_region(&devid, 0, 1, DRIVER_NAME);
	if (ret < 0)
		return ret;
	state->cl = class_create(DRIVER_NAME);
	if (IS_ERR(state->cl)) {
		ret = PTR_ERR(state->cl);
		goto fail_chrdev;
	}
	if (IS_ERR(device_create(state->cl, NULL, devid, NULL, DRIVER_NAME))) {
		ret = -ENODEV;
		goto fail_class;
	}
	cdev_init(&state->cdev, &ws2812_fops);
	state->cdev.owner = THIS_MODULE;
	ret = cdev_add(&state->cdev, devid, 1);
	if (ret)
		goto fail_device;
	platform_set_drvdata(pdev, state);

	of_property_read_u32(node, "rpi,invert", &state->invert);
	of_property_read_u32(node, "rpi,num_leds", &state->num_leds);
	of_property_read_u32(node, "rpi,peri_phys_base", (u32 *)&peri_phys_base);
	if (!state->num_leds) {
		ret = -EINVAL;
		goto fail_cdev;
	}
	state->pixbuf = kmalloc_array(state->num_leds, sizeof(*state->pixbuf),
				      GFP_KERNEL);
	if (!state->pixbuf) {
		ret = -ENOMEM;
		goto fail_cdev;
	}

	addr = of_get_address(node, 0, NULL, NULL);
	if (!addr) {
		dev_err(dev, "Could not get DMA-register address\n");
		ret = -EINVAL;
		goto fail_pixbuf;
	}
	state->phys_addr = be32_to_cpup(addr);
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	state->ioaddr = devm_ioremap_resource(dev, res);
	if (IS_ERR(state->ioaddr)) {
		ret = PTR_ERR(state->ioaddr);
		goto fail_pixbuf;
	}

	state->buffer = kmalloc((size_t)state->num_leds * BYTES_PER_LED +
				RESET_BYTES, GFP_KERNEL);
	if (!state->buffer) {
		ret = -ENOMEM;
		goto fail_pixbuf;
	}
	state->dma_chan = dma_request_chan(dev, "pwm_dma");
	if (IS_ERR(state->dma_chan)) {
		ret = PTR_ERR(state->dma_chan);
		state->dma_chan = NULL;
		goto fail_buffer;
	}
	cfg.dst_addr = state->phys_addr - BCM2835_BUS_BASE +
		       peri_phys_base + PWM_FIFO1;
	ret = dmaengine_slave_config(state->dma_chan, &cfg);
	if (ret < 0)
		goto fail_dma;
	pwm_init(state);

	state->led_en = devm_gpiod_get(dev, "led-en", GPIOD_OUT_HIGH);
	if (IS_ERR(state->led_en)) {
		dev_err(dev, "Failed to get LED enable GPIO: %ld\n",
			PTR_ERR(state->led_en));
		state->led_en = NULL;
	}
	ret = clear_leds(state);
	if (ret)
		goto fail_dma;
	return 0;

fail_dma:
	dma_release_channel(state->dma_chan);
fail_buffer:
	kfree(state->buffer);
fail_pixbuf:
	kfree(state->pixbuf);
fail_cdev:
	platform_set_drvdata(pdev, NULL);
	cdev_del(&state->cdev);
fail_device:
	device_destroy(state->cl, devid);
fail_class:
	class_destroy(state->cl);
fail_chrdev:
	unregister_chrdev_region(devid, 1);
	return ret;
}

static void ws2812_remove(struct platform_device *pdev)
{
	struct ws2812_state *state = platform_get_drvdata(pdev);

	if (!state)
		return;
	platform_set_drvdata(pdev, NULL);
	cdev_del(&state->cdev);
	device_destroy(state->cl, devid);
	mutex_lock(&state->transfer_lock);
	if (state->dma_chan) {
		dmaengine_terminate_sync(state->dma_chan);
		dma_release_channel(state->dma_chan);
	}
	mutex_unlock(&state->transfer_lock);
	kfree(state->buffer);
	kfree(state->pixbuf);
	class_destroy(state->cl);
	unregister_chrdev_region(devid, 1);
}

static const struct of_device_id ws2812_match[] = {
	{ .compatible = "rpi,ws2812" },
	{ }
};
MODULE_DEVICE_TABLE(of, ws2812_match);

static struct platform_driver ws2812_driver = {
	.probe = ws2812_probe,
	.remove = ws2812_remove,
	.driver = {
		.name = DRIVER_NAME,
		.owner = THIS_MODULE,
		.of_match_table = ws2812_match,
	},
};
module_platform_driver(ws2812_driver);

MODULE_ALIAS("platform:ws2812");
MODULE_DESCRIPTION("WS2812 PWM driver");
MODULE_LICENSE("GPL v2");
MODULE_AUTHOR("Gordon Hollingworth");
