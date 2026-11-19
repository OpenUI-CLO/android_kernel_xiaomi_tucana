 /*
 * Copyright (c) 2016 Samsung Electronics Co., Ltd.
 * Copyright (C) 2021 XiaoMi, Inc.
 * Author: Andi Shyti <andi.shyti@samsung.it>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * SPI driven IR LED device driver
 */
#include <linux/init.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/list.h>
#include <linux/errno.h>
#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/kthread.h>

#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/types.h>

#ifdef CONFIG_OF
#include <linux/of_device.h>
#include <linux/of.h>
#endif
#include <linux/gpio.h>

#include <asm/delay.h>
#include <linux/fs.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_gpio.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/miscdevice.h>
#include <uapi/linux/lirc.h>
#include <linux/uaccess.h>

#define IR_SPI_DRIVER_NAME		"ir-spi-xiaomi"

#define IR_SPI_DEFAULT_FREQUENCY	1920000
#define IR_SPI_BIT_PER_WORD		    32
#define IR_SPI_DATA_BUFFER		    150000
/*
 * [openui] Longest transfer taken. MIUI R's HAL writes at most 263 KiB
 * (it refuses patterns of about 1.12 s or more); 480 KiB covers 2 s,
 * Android's limit for an IR pattern, at 1.92 MHz (480000 bytes, or
 * 469 KiB in the 1 KiB blocks of MIUI's HAL), for other HALs.
 */
#define IR_SPI_MAX_LENGTH		    (480 * 1024)

static struct ir_spi_data *ir_spi_data_g;

struct ir_spi_data {
	u16 nusers;
	int power_gpio;
	int buffer_size;

	u8 *buffer;

	dev_t devt;
	struct spi_device *spi;
	struct spi_transfer xfer;
	struct mutex mutex;
	struct regulator *regulator;
};

/*
 * [openui] Make the transfer buffer hold at least @len bytes. It is kept
 * between transfers and only grows. Called with idata->mutex held.
 */
static int ir_spi_reserve(struct ir_spi_data *idata, size_t len)
{
	u8 *buffer;

	if (idata->buffer && len <= idata->buffer_size)
		return 0;

	buffer = kmalloc(len, GFP_KERNEL | GFP_DMA | __GFP_NOWARN);
	if (!buffer)
		return -ENOMEM;

	dev_info(&idata->spi->dev, "IR new malloc %d\n", (int)len);
	kfree(idata->buffer);
	idata->buffer = buffer;
	idata->buffer_size = len;

	return 0;
}

static ssize_t ir_spi_chardev_write(struct file *file,
					const char __user *buffer,
					size_t length, loff_t *offset)
{
	struct ir_spi_data *idata = file->private_data;
	struct spi_transfer xfer;
	int ret = 0;

	/*
	 * [openui] Bound the length, and use the buffer, which the ioctl
	 * can resize, only with the mutex held. The buffer is no longer
	 * replaced (and the one from probe leaked) when no length was set.
	 */
	if (!length)
		return 0;
	if (length > IR_SPI_MAX_LENGTH)
		return -EINVAL;

	mutex_lock(&idata->mutex);

	if (idata->xfer.len && (idata->xfer.len != length)) {
		ret = -EINVAL;
		goto out_unlock;
	}

	ret = ir_spi_reserve(idata, length);
	if (ret)
		goto out_unlock;

	if (copy_from_user(idata->buffer, buffer, length)) {
		ret = -EFAULT;
		goto out_unlock;
	}
	xfer = idata->xfer;
	xfer.tx_buf = idata->buffer;
	xfer.len = length;
	dev_warn(&idata->spi->dev, "xfer.len%d buffer_size %d\n",
		 (int)xfer.len, idata->buffer_size);
	ret = spi_sync_transfer(idata->spi, &xfer, 1);
	if (ret)
		dev_err(&idata->spi->dev, "unable to deliver the signal\n");

out_unlock:
	mutex_unlock(&idata->mutex);

	return ret ? ret : length;
}

static int ir_spi_chardev_open(struct inode *inode, struct file *file)
{
	struct ir_spi_data *idata;
	idata = ir_spi_data_g;

	if (unlikely(idata->nusers >= SHRT_MAX)) {
		dev_err(&idata->spi->dev, "device busy\n");
		return -EBUSY;
	}

	file->private_data = idata;

	mutex_lock(&idata->mutex);
	idata->nusers++;
	mutex_unlock(&idata->mutex);

	return 0;
}

static int ir_spi_chardev_close(struct inode *inode, struct file *file)
{
	struct ir_spi_data *idata;
	idata = ir_spi_data_g;

	mutex_lock(&idata->mutex);
	idata->nusers--;

	/*
	 * check if someone else is using the driver,
	 * if not, then:
	 *
	 *  - reset length and frequency values to default
	 *  - shut down the LED
	 *  - free the buffer (NULL or ZERO_SIZE_PTR are noop)
	 */
	if (!idata->nusers) {
		idata->xfer.len = 0;
		idata->xfer.speed_hz = IR_SPI_DEFAULT_FREQUENCY;
	}

	mutex_unlock(&idata->mutex);

	return 0;
}

static long ir_spi_chardev_ioctl(struct file *file, unsigned int cmd,
						unsigned long arg)
{
	__u32 p;
	s32 ret;
	struct ir_spi_data *idata = file->private_data;

	switch (cmd) {
		case LIRC_SET_SEND_MODE: {
			ret = get_user(p, (__u32 __user *) arg);
			if (ret)
				return ret;

			/*
			 * [openui] Xiaomi's interface takes here the
			 * length of the next write. Bound it, and resize
			 * the buffer with the mutex held: the krealloc()
			 * that was here dropped its result, so after a
			 * move the next write used freed memory, and it
			 * ran while a write could be sending the buffer.
			 */
			if (p > IR_SPI_MAX_LENGTH)
				return -EINVAL;

			mutex_lock(&idata->mutex);

			/*
			 * the user is trying to set the same
			 * length of the current value
			 */
			if (idata->xfer.len == p) {
				mutex_unlock(&idata->mutex);
				return 0;
			}

			/*
			 * multiple users should use the driver with the
			 * length, otherwise return EPERM same data
			 */
			if (idata->nusers > 1) {
				mutex_unlock(&idata->mutex);
				return -EPERM;
			}

			ret = p ? ir_spi_reserve(idata, p) : 0;
			if (!ret)
				idata->xfer.len = p;
			mutex_unlock(&idata->mutex);

			return ret;
		}
	}

	return -EINVAL;
}

static const struct file_operations ir_spi_fops = {
	.owner   = THIS_MODULE,
	.write   = ir_spi_chardev_write,
	.open    = ir_spi_chardev_open,
	.release = ir_spi_chardev_close,
	.llseek  = noop_llseek,
	.unlocked_ioctl = ir_spi_chardev_ioctl,
	.compat_ioctl   = ir_spi_chardev_ioctl,
};

static struct miscdevice ir_spi_dev_drv = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "ir_spi",
	.fops = &ir_spi_fops,
	.nodename = "ir_spi",
	.mode = 0660,
};

static int ir_spi_probe(struct spi_device *spi)
{
	struct ir_spi_data *idata;
	u8 *buffer = NULL;
	int ret;

	idata = devm_kzalloc(&spi->dev, sizeof(*idata), GFP_KERNEL);
	if (!idata)
		return -ENOMEM;

	mutex_init(&idata->mutex);

	idata->spi = spi;
	spi_set_drvdata(spi, idata);
	ir_spi_data_g = idata;

	idata->xfer.bits_per_word = IR_SPI_BIT_PER_WORD;
	idata->xfer.speed_hz = IR_SPI_DEFAULT_FREQUENCY;
	buffer = kmalloc(IR_SPI_DATA_BUFFER, GFP_KERNEL | GFP_DMA);
	if (!buffer)
	{
		return -ENOMEM;
	}
	idata->buffer = buffer;
	idata->buffer_size = IR_SPI_DATA_BUFFER;
	ret = misc_register(&ir_spi_dev_drv);
	if (ret) {
		dev_err(&spi->dev, "unable to register /dev/ir_spi: %d\n", ret);
		ir_spi_data_g = NULL;
		kfree(buffer);
		return ret;
	}
	return 0;
}

static int ir_spi_remove(struct spi_device *spi)
{
	struct ir_spi_data *idata = spi_get_drvdata(spi);

	misc_deregister(&ir_spi_dev_drv);
	mutex_lock(&idata->mutex);
	kfree(idata->buffer);
	idata->buffer = NULL;
	mutex_unlock(&idata->mutex);
	ir_spi_data_g = NULL;

	return 0;
}

static const struct of_device_id ir_spi_of_match[] = {
	{ .compatible = "ir-spi" },
	{},
};
MODULE_DEVICE_TABLE(of, ir_spi_of_match);

static struct spi_driver ir_spi_driver = {
	.probe = ir_spi_probe,
	.remove = ir_spi_remove,
	.driver = {
		.name = IR_SPI_DRIVER_NAME,
		.of_match_table = ir_spi_of_match,
	},
};

module_spi_driver(ir_spi_driver);

MODULE_AUTHOR("Andi Shyti <andi.shyti@samsung.com>");
MODULE_DESCRIPTION("SPI IR LED");
MODULE_LICENSE("GPL v2");
