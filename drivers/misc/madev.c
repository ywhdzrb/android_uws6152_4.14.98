// SPDX-License-Identifier: GPL-2.0
/*
 * madev.c - MicroArray 指纹 SPI 桥驱动（W527 / spi2 fingerprint@2）
 *
 * 原厂指纹 HAL（libma-fpservice.so）自己实现指纹协议和算法，内核侧只需要
 * 一个 SPI 透传字符设备 /dev/madev0：
 *   - write():  把用户缓冲经 SPI 全双工发出（发送内容同时接收，接收丢弃）
 *   - read():   再执行一次全双工传输，返回接收数据（发送缓冲沿用上次 write 内容）
 *   - ioctl:    0x40044d26 设置速度（原厂实现为空操作，这里保持一致）
 *   - poll:     指纹中断（fpint-gpios）唤醒
 *
 * DTB 节点：spi2/fingerprint@2, compatible "microarray,mafp",
 *           spi-max-frequency 9.6MHz, fpint-gpios。
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/spi/spi.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/interrupt.h>
#include <linux/gpio.h>
#include <linux/of_gpio.h>
#include <linux/poll.h>
#include <linux/wait.h>
#include <linux/uaccess.h>
#include <linux/jiffies.h>
#include <linux/delay.h>

#define MADEV_NAME		"madev0"
#define MADEV_BUF_SIZE		0x8000

struct madev_data {
	struct spi_device *spi;
	struct miscdevice misc;
	struct mutex lock;
	u8 *tx_buf;
	u8 *rx_buf;
	u8 *zero_buf;
	int irq_gpio;
	int irq;
	wait_queue_head_t waitq;
	wait_queue_head_t ev_wait[3];
	atomic_t ev_flag[3];
	atomic_t irq_pending;
	int debug_reads;
};

/* 全双工 SPI 传输：tx_buf 发出，rx_buf 接收 */
static int madev_spi_sync_buf(struct madev_data *d, const u8 *tx, u32 len)
{
	struct spi_transfer xfer = {
		.tx_buf	= tx,
		.rx_buf	= d->rx_buf,
		.len	= len,
	};
	struct spi_message msg;

	spi_message_init(&msg);
	spi_message_add_tail(&xfer, &msg);
	return spi_sync(d->spi, &msg);
}

static int madev_spi_sync(struct madev_data *d, u32 len)
{
	return madev_spi_sync_buf(d, d->tx_buf, len);
}

static int madev_open(struct inode *inode, struct file *file)
{
	struct madev_data *d = container_of(file->private_data,
					    struct madev_data, misc);

	file->private_data = d;
	return 0;
}

static int madev_release(struct inode *inode, struct file *file)
{
	return 0;
}

static ssize_t madev_read(struct file *file, char __user *buf,
			  size_t count, loff_t *ppos)
{
	struct madev_data *d = file->private_data;
	int ret;

	if (count > MADEV_BUF_SIZE)
		count = MADEV_BUF_SIZE;
	if (count == 0)
		return 0;

	mutex_lock(&d->lock);
	ret = madev_spi_sync(d, count);
	if (ret == 0) {
		if (copy_to_user(buf, d->rx_buf, count))
			ret = -EFAULT;
		else
			ret = count;
	}
	mutex_unlock(&d->lock);
	return ret;
}

static ssize_t madev_write(struct file *file, const char __user *buf,
			   size_t count, loff_t *ppos)
{
	struct madev_data *d = file->private_data;
	int ret;

	if (count > MADEV_BUF_SIZE)
		count = MADEV_BUF_SIZE;
	if (count == 0)
		return 0;

	mutex_lock(&d->lock);
	/* 原厂行为：write 只把命令写入 tx_buf 并把尾部清零，不立刻做 SPI 传输；
	 * 真正的全双工传输在 read 里用 (命令 + 补齐的 0) 一次完成。 */
	memset(d->tx_buf, 0, MADEV_BUF_SIZE);
	if (copy_from_user(d->tx_buf, buf, count)) {
		mutex_unlock(&d->lock);
		return -EFAULT;
	}
	ret = count;
	mutex_unlock(&d->lock);
	return ret;
}

/* 等待某个事件（原厂行为：阻塞直到中断到来） */
static int madev_wait_event(struct madev_data *d, int idx)
{
	int ret;

	ret = wait_event_interruptible(d->ev_wait[idx],
				       atomic_read(&d->ev_flag[idx]));
	if (ret)
		return ret;
	atomic_set(&d->ev_flag[idx], 0);
	return 0;
}

static long madev_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct madev_data *d = file->private_data;

	switch (cmd) {
	case 0x40044d02:
		/* 等待指纹按下事件 */
		return madev_wait_event(d, 0);

	case 0x40044d27:
		/* 等待指纹抬起/导航事件 */
		return madev_wait_event(d, 2);

	case 0x40044d01:
		/* 触发事件 0（供上层自唤醒） */
		atomic_set(&d->ev_flag[0], 1);
		wake_up_interruptible(&d->ev_wait[0]);
		return 0;

	case 0x40044d03:
		atomic_set(&d->ev_flag[1], 1);
		wake_up_interruptible(&d->ev_wait[1]);
		return 0;

	case 0x40044d26:
		/* 原厂 mas_spi_change 为空实现，保持兼容 */
		return 0;

	default:
		/* 其余 0x4dxx 配置命令：原厂多数为空操作/电源管理，
		 * 返回成功让 HAL 继续初始化流程 */
		if ((cmd & 0xffff) >= 0x4d00 && (cmd & 0xffff) <= 0x4d50)
			return 0;
		dev_dbg(&d->spi->dev, "unknown ioctl 0x%x\n", cmd);
		return -EINVAL;
	}
}

static irqreturn_t madev_irq_thread(int irq, void *dev)
{
	struct madev_data *d = dev;
	int i;

	atomic_set(&d->irq_pending, 1);
	wake_up_interruptible(&d->waitq);

	/* 指纹中断：唤醒所有等待的事件 */
	for (i = 0; i < 3; i++) {
		atomic_set(&d->ev_flag[i], 1);
		wake_up_interruptible(&d->ev_wait[i]);
	}
	return IRQ_HANDLED;
}

static unsigned int madev_poll(struct file *file, poll_table *wait)
{
	struct madev_data *d = file->private_data;
	unsigned int mask = 0;

	poll_wait(file, &d->waitq, wait);
	if (atomic_xchg(&d->irq_pending, 0))
		mask |= POLLIN | POLLRDNORM;
	return mask;
}

static const struct file_operations madev_fops = {
	.owner		= THIS_MODULE,
	.open		= madev_open,
	.release	= madev_release,
	.read		= madev_read,
	.write		= madev_write,
	.unlocked_ioctl	= madev_ioctl,
	.poll		= madev_poll,
};

static int madev_probe(struct spi_device *spi)
{
	struct madev_data *d;
	int ret;

	d = devm_kzalloc(&spi->dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;

	d->spi = spi;
	spi_set_drvdata(spi, d);
	mutex_init(&d->lock);
	init_waitqueue_head(&d->waitq);
	atomic_set(&d->irq_pending, 0);
	for (ret = 0; ret < 3; ret++) {
		init_waitqueue_head(&d->ev_wait[ret]);
		atomic_set(&d->ev_flag[ret], 0);
	}

	d->tx_buf = devm_kzalloc(&spi->dev, MADEV_BUF_SIZE, GFP_KERNEL);
	d->rx_buf = devm_kzalloc(&spi->dev, MADEV_BUF_SIZE, GFP_KERNEL);
	d->zero_buf = devm_kzalloc(&spi->dev, MADEV_BUF_SIZE, GFP_KERNEL);
	if (!d->tx_buf || !d->rx_buf || !d->zero_buf)
		return -ENOMEM;

	/* 中断脚：fpint-gpios */
	d->irq_gpio = of_get_named_gpio(spi->dev.of_node, "fpint-gpios", 0);
	if (gpio_is_valid(d->irq_gpio)) {
		ret = devm_gpio_request_one(&spi->dev, d->irq_gpio,
					    GPIOF_IN, "madev-irq");
		if (ret == 0) {
			d->irq = gpio_to_irq(d->irq_gpio);
			if (d->irq > 0) {
				ret = devm_request_threaded_irq(&spi->dev,
						d->irq, NULL, madev_irq_thread,
						IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
						MADEV_NAME, d);
				if (ret)
					dev_warn(&spi->dev,
						 "request irq failed: %d\n", ret);
			}
		} else {
			dev_warn(&spi->dev, "request irq gpio failed: %d\n", ret);
		}
	}

	d->misc.minor = MISC_DYNAMIC_MINOR;
	d->misc.name = MADEV_NAME;
	d->misc.fops = &madev_fops;
	d->misc.parent = &spi->dev;
	ret = misc_register(&d->misc);
	if (ret) {
		dev_err(&spi->dev, "misc register failed: %d\n", ret);
		return ret;
	}

	/* 原厂 init_connect 完整序列：芯片唤醒 + powerdown + 读 chip id */
	{
		static const u8 s1[4] = { 0x8c, 0xff, 0xff, 0xff };
		static const u8 s2[4] = { 0x00, 0xff, 0xff, 0xff };
		static const u8 s3[4] = { 0x8c, 0xff, 0xff, 0xff };
		static const u8 s4[4] = { 0x04, 0xff, 0xff, 0xff };
		u8 c1[13] = { 0x70, 0 };
		u8 c2[13] = { 0x90, 0x08 };
		u8 echo;

		memcpy(d->tx_buf, s1, 4);
		madev_spi_sync(d, 4);
		msleep(8);
		memcpy(d->tx_buf, s2, 4);
		madev_spi_sync(d, 4);
		memcpy(d->tx_buf, s3, 4);
		madev_spi_sync(d, 4);
		msleep(8);
		memcpy(d->tx_buf, s4, 4);
		madev_spi_sync(d, 4);

		/* 读 chip id（原厂 sp_mode_read_chipid） */
		memcpy(d->tx_buf, c1, 13);
		madev_spi_sync(d, 13);
		msleep(3);
		memcpy(d->tx_buf, c2, 13);
		madev_spi_sync(d, 13);

		/* 原厂 sp_mode_read_chipid_e026：{0x90, 0x0b, 0...} */
		{
			u8 c3[13] = { 0x90, 0x0b };
			memcpy(d->tx_buf, c3, 13);
			madev_spi_sync(d, 13);
		}

		/* 两阶段回显读产品码（寄存器 0） */
		d->tx_buf[0] = 0x00;
		d->tx_buf[1] = 0x00;
		d->tx_buf[2] = 0xff;
		d->tx_buf[3] = 0xff;
		madev_spi_sync(d, 4);
		echo = d->rx_buf[2];
		d->tx_buf[0] = 0x00;
		d->tx_buf[1] = echo;
		d->tx_buf[2] = 0xff;
		d->tx_buf[3] = 0xff;
		madev_spi_sync(d, 4);
		dev_info(&spi->dev, "product code: 0x%02x (echo 0x%02x)\n",
			 d->rx_buf[3], echo);
	}

	dev_info(&spi->dev, "madev0 SPI bridge ready (max_speed %u)\n",
		 spi->max_speed_hz);
	return 0;
}

static int madev_remove(struct spi_device *spi)
{
	struct madev_data *d = spi_get_drvdata(spi);

	misc_deregister(&d->misc);
	return 0;
}

static const struct spi_device_id madev_spi_id[] = {
	{ "mafp", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, madev_spi_id);

static const struct of_device_id madev_of_match[] = {
	{ .compatible = "microarray,mafp" },
	{ }
};
MODULE_DEVICE_TABLE(of, madev_of_match);

static struct spi_driver madev_driver = {
	.driver = {
		.name		= MADEV_NAME,
		.of_match_table	= madev_of_match,
	},
	.probe		= madev_probe,
	.remove		= madev_remove,
	.id_table	= madev_spi_id,
};

module_spi_driver(madev_driver);

MODULE_DESCRIPTION("MicroArray fingerprint SPI bridge");
MODULE_LICENSE("GPL");
