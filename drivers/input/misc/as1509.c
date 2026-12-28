// SPDX-License-Identifier: GPL-2.0
/*
 * as1509.c - AS1509 3D 磁开关驱动（W527 旋转摄像头位置检测）
 *
 * 芯片挂在 I2C2 地址 0x19（DTB 节点 as1509@19，compatible "as,as1509_i2c"）。
 * 驱动轮询 XYZ 磁场数据，按四个校准参考点（in/out/front/back）的曼哈顿距离
 * 判断摄像头当前停在哪个位置，位置变化时通过 input 子系统上报按键
 * （DTB key-code-up/down/front/back，默认 KEY_F7/F8/F3/F4）。
 *
 * 用户态接口：
 *   /dev/och1970                        misc 设备，ioctl 读写 XYZ 与校准参考点
 *   /sys/class/och1970/device/enable    0/1 使能位置检测
 *
 * 校准参考点由 SystemUI 开机从 /mnt/customer/hall_data 读取后通过 ioctl 写入。
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/slab.h>
#include <linux/delay.h>
#include <linux/workqueue.h>
#include <linux/of_gpio.h>
#include <linux/gpio.h>
#include <linux/uaccess.h>
#include <linux/mutex.h>
#include <linux/device.h>

#define AS1509_I2C_NAME		"AS1509"
#define AS1509_DEV_NAME		"och1970"

#define AS1509_REG_WIA		0x00
#define AS1509_REG_CFG04	0x04
#define AS1509_REG_CFG05	0x05
#define AS1509_REG_RESET	0x07
#define AS1509_REG_ODR		0x08
#define AS1509_REG_STATUS	0x10
#define AS1509_REG_DATA		0x11
#define AS1509_REG_AUX		0x19
#define AS1509_REG_CNTL1	0x20
#define AS1509_REG_CNTL2	0x21
#define AS1509_REG_CFG48	0x48
#define AS1509_REG_AVG		0x59

#define AS1509_WIA_VALUE	0x89
#define AS1509_DRDY_BIT		BIT(0)

#define AS1509_POLL_MS		100
#define AS1509_DRDY_RETRY	20

/* ioctl 命令（与工厂校准库 liboch1970.so / SystemUI 保持一致） */
#define AS1509_IOCTL_GET_STATUS		0x80046101
#define AS1509_IOCTL_GET_XYZ		0x40046102
#define AS1509_IOCTL_SET_THRE_X1	0x40046103
#define AS1509_IOCTL_SET_THRE_X2	0x40046104
#define AS1509_IOCTL_SET_THRE_Y1	0x40046105
#define AS1509_IOCTL_SET_THRE_Y2	0x40046106
#define AS1509_IOCTL_SET_THRE_Z1	0x40046107
#define AS1509_IOCTL_SET_THRE_Z2	0x40046108
#define AS1509_IOCTL_SET_INOUT		0x4004611f
#define AS1509_IOCTL_SET_FRONT_BACK	0x40046120

/* 四个位置：in / out / front / back */
enum {
	AS1509_POS_IN = 0,
	AS1509_POS_OUT,
	AS1509_POS_FRONT,
	AS1509_POS_BACK,
	AS1509_POS_NUM
};

struct as1509_data {
	struct i2c_client *client;
	struct input_dev *input;
	struct miscdevice misc;
	struct class *cls;
	struct device *cls_dev;
	struct workqueue_struct *wq;
	struct delayed_work poll_work;
	struct mutex lock;
	int pwr_gpio;
	int irq_gpio;
	u32 keys[AS1509_POS_NUM];
	s16 ref[AS1509_POS_NUM][3];
	bool ref_valid;
	s16 x;
	s16 y;
	s16 z;
	int pos;
	bool enabled;
};

static struct as1509_data *g_as1509;

/* I2C 传输：用 i2c_transfer 而不是 smbus，绕开控制器对 SMBus 的兼容性问题 */
static int as1509_i2c_read(struct as1509_data *d, u8 reg, u8 *buf, int len)
{
	struct i2c_msg msgs[2] = {
		{
			.addr	= d->client->addr,
			.flags	= 0,
			.len	= 1,
			.buf	= &reg,
		},
		{
			.addr	= d->client->addr,
			.flags	= I2C_M_RD,
			.len	= len,
			.buf	= buf,
		},
	};
	int ret;

	ret = i2c_transfer(d->client->adapter, msgs, 2);
	if (ret < 0)
		return ret;
	return ret == 2 ? 0 : -EIO;
}

static int as1509_i2c_write(struct as1509_data *d, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_msg msg = {
		.addr	= d->client->addr,
		.flags	= 0,
		.len	= 2,
		.buf	= buf,
	};
	int ret;

	ret = i2c_transfer(d->client->adapter, &msg, 1);
	if (ret < 0)
		return ret;
	return ret == 1 ? 0 : -EIO;
}

static int as1509_read_reg(struct as1509_data *d, u8 reg)
{
	u8 buf;
	int ret;

	ret = as1509_i2c_read(d, reg, &buf, 1);
	if (ret < 0) {
		dev_err(&d->client->dev, "read reg 0x%02x failed: %d\n", reg, ret);
		return ret;
	}
	return buf;
}

static int as1509_write_reg(struct as1509_data *d, u8 reg, u8 val)
{
	int ret;

	ret = as1509_i2c_write(d, reg, val);
	if (ret < 0)
		dev_err(&d->client->dev, "write reg 0x%02x=0x%02x failed: %d\n",
			reg, val, ret);
	return ret;
}

static int as1509_set_average(struct as1509_data *d, u8 avg)
{
	int v = as1509_read_reg(d, AS1509_REG_AVG);

	if (v < 0)
		return v;
	return as1509_write_reg(d, AS1509_REG_AVG, (v & 0xf8) | (avg & 0x07));
}

static int as1509_set_odr(struct as1509_data *d, u8 odr)
{
	int v = as1509_read_reg(d, AS1509_REG_ODR);

	if (v < 0)
		return v;
	return as1509_write_reg(d, AS1509_REG_ODR, (v & 0x0f) | (odr & 0xf0));
}

/* 上电/断电（pwr-gpio 控制芯片电源） */
static void as1509_set_poweron(struct as1509_data *d, bool on)
{
	if (!gpio_is_valid(d->pwr_gpio))
		return;
	gpio_set_value(d->pwr_gpio, on ? 1 : 0);
	msleep(10);
}

/* 芯片初始化：复位、基础配置、校验 WIA */
static int as1509_init(struct as1509_data *d)
{
	int ret;
	int i;
	int v;

	ret = as1509_write_reg(d, AS1509_REG_RESET, 0x01);
	if (ret)
		return ret;
	usleep_range(10000, 15000);

	ret = as1509_write_reg(d, AS1509_REG_CFG48, 0x00);
	if (ret)
		return ret;
	usleep_range(10000, 11000);

	ret = as1509_write_reg(d, AS1509_REG_CFG04, 0x08);
	if (ret)
		return ret;
	usleep_range(10000, 11000);

	ret = as1509_write_reg(d, AS1509_REG_CNTL2, 0x00);
	if (ret)
		return ret;
	usleep_range(10000, 11000);

	v = as1509_read_reg(d, AS1509_REG_WIA);
	if (v < 0)
		return v;
	if (v != AS1509_WIA_VALUE) {
		dev_err(&d->client->dev, "unexpected chip id 0x%02x, want 0x%02x\n",
			v, AS1509_WIA_VALUE);
		return -ENODEV;
	}

	/* 打开测量通道（bit7），保留其他位 */
	for (i = 0; i < 5; i++) {
		v = as1509_read_reg(d, AS1509_REG_CFG05);
		if (v >= 0) {
			ret = as1509_write_reg(d, AS1509_REG_CFG05,
					       (v & 0x3f) | 0x80);
			break;
		}
		usleep_range(1000, 2000);
	}
	if (i == 5)
		return -EIO;

	as1509_set_average(d, 2);
	as1509_set_odr(d, 0x70);

	return 0;
}

static bool as1509_check_drdy(struct as1509_data *d)
{
	int i;
	int v;

	for (i = 0; i < AS1509_DRDY_RETRY; i++) {
		v = as1509_read_reg(d, AS1509_REG_STATUS);
		if (v >= 0 && (v & AS1509_DRDY_BIT))
			return true;
		usleep_range(100, 200);
	}
	return false;
}

static int as1509_read_xyz(struct as1509_data *d)
{
	u8 buf[6];
	int ret;

	ret = as1509_i2c_read(d, AS1509_REG_DATA, buf, sizeof(buf));
	if (ret < 0)
		return ret;

	d->x = (s16)(((u16)buf[1] << 8) | buf[0]);
	d->y = (s16)(((u16)buf[3] << 8) | buf[2]);
	d->z = (s16)(((u16)buf[5] << 8) | buf[4]);
	return 0;
}

/* 曼哈顿距离最近参考点 */
static int as1509_get_position(struct as1509_data *d)
{
	int best = AS1509_POS_IN;
	int best_dist = INT_MAX;
	int i;

	for (i = 0; i < AS1509_POS_NUM; i++) {
		int dist = abs(d->ref[i][0] - d->x) +
			   abs(d->ref[i][1] - d->y) +
			   abs(d->ref[i][2] - d->z);

		if (dist < best_dist) {
			best_dist = dist;
			best = i;
		}
	}
	return best;
}

static void as1509_report_key(struct as1509_data *d, int pos)
{
	if (pos == d->pos)
		return;

	d->pos = pos;
	input_report_key(d->input, d->keys[pos], 1);
	input_report_key(d->input, d->keys[pos], 0);
	input_sync(d->input);

	dev_info(&d->client->dev, "position %d (xyz %d,%d,%d)\n",
		 pos, d->x, d->y, d->z);
}

static void as1509_poll_work(struct work_struct *work)
{
	struct as1509_data *d = container_of(to_delayed_work(work),
					     struct as1509_data, poll_work);
	int pos;

	mutex_lock(&d->lock);
	if (d->enabled && d->ref_valid && as1509_check_drdy(d)) {
		if (as1509_read_xyz(d) == 0) {
			pos = as1509_get_position(d);
			as1509_report_key(d, pos);
		}
	}
	mutex_unlock(&d->lock);

	if (d->enabled)
		queue_delayed_work(d->wq, &d->poll_work,
				   msecs_to_jiffies(AS1509_POLL_MS));
}

static void as1509_start_poll(struct as1509_data *d)
{
	if (!d->enabled) {
		d->enabled = true;
		queue_delayed_work(d->wq, &d->poll_work, 0);
	}
}

static void as1509_stop_poll(struct as1509_data *d)
{
	d->enabled = false;
	cancel_delayed_work_sync(&d->poll_work);
}

static int as1509_open(struct inode *inode, struct file *file)
{
	return 0;
}

static int as1509_release(struct inode *inode, struct file *file)
{
	return 0;
}

static long as1509_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct as1509_data *d = g_as1509;
	s16 v[6];
	s16 xyz[3];
	int status;

	if (!d)
		return -ENODEV;

	switch (cmd) {
	case AS1509_IOCTL_GET_STATUS:
		status = d->ref_valid ? 1 : 0;
		if (copy_to_user((void __user *)arg, &status, sizeof(status)))
			return -EFAULT;
		return 0;

	case AS1509_IOCTL_GET_XYZ:
		mutex_lock(&d->lock);
		xyz[0] = d->x;
		xyz[1] = d->y;
		xyz[2] = d->z;
		mutex_unlock(&d->lock);
		if (copy_to_user((void __user *)arg, xyz, sizeof(xyz)))
			return -EFAULT;
		return 0;

	case AS1509_IOCTL_SET_INOUT:
		if (copy_from_user(v, (void __user *)arg, sizeof(v)))
			return -EFAULT;
		mutex_lock(&d->lock);
		memcpy(d->ref[AS1509_POS_IN], &v[0], sizeof(s16) * 3);
		memcpy(d->ref[AS1509_POS_OUT], &v[3], sizeof(s16) * 3);
		d->ref_valid = true;
		mutex_unlock(&d->lock);
		dev_info(&d->client->dev, "ref in %d,%d,%d out %d,%d,%d\n",
			 v[0], v[1], v[2], v[3], v[4], v[5]);
		return 0;

	case AS1509_IOCTL_SET_FRONT_BACK:
		if (copy_from_user(v, (void __user *)arg, sizeof(v)))
			return -EFAULT;
		mutex_lock(&d->lock);
		memcpy(d->ref[AS1509_POS_FRONT], &v[0], sizeof(s16) * 3);
		memcpy(d->ref[AS1509_POS_BACK], &v[3], sizeof(s16) * 3);
		mutex_unlock(&d->lock);
		dev_info(&d->client->dev, "ref front %d,%d,%d back %d,%d,%d\n",
			 v[0], v[1], v[2], v[3], v[4], v[5]);
		return 0;

	/* 阈值设置：软件判断位置，不使用芯片硬件比较器，直接接受 */
	case AS1509_IOCTL_SET_THRE_X1:
	case AS1509_IOCTL_SET_THRE_X2:
	case AS1509_IOCTL_SET_THRE_Y1:
	case AS1509_IOCTL_SET_THRE_Y2:
	case AS1509_IOCTL_SET_THRE_Z1:
	case AS1509_IOCTL_SET_THRE_Z2:
		return 0;

	default:
		return -EINVAL;
	}
}

static const struct file_operations as1509_fops = {
	.owner		= THIS_MODULE,
	.open		= as1509_open,
	.release	= as1509_release,
	.unlocked_ioctl	= as1509_ioctl,
};

static ssize_t enable_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct as1509_data *d = g_as1509;

	return sprintf(buf, "%d\n", d && d->enabled ? 1 : 0);
}

static ssize_t enable_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct as1509_data *d = g_as1509;
	unsigned long val;

	if (!d)
		return -ENODEV;
	if (kstrtoul(buf, 10, &val))
		return -EINVAL;

	if (val)
		as1509_start_poll(d);
	else
		as1509_stop_poll(d);

	return count;
}

static DEVICE_ATTR_RW(enable);

static ssize_t xyz_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct as1509_data *d = g_as1509;

	if (!d)
		return -ENODEV;
	return sprintf(buf, "%d %d %d\n", d->x, d->y, d->z);
}

static DEVICE_ATTR_RO(xyz);

static ssize_t pos_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct as1509_data *d = g_as1509;

	if (!d)
		return -ENODEV;
	return sprintf(buf, "%d\n", d->pos);
}

static DEVICE_ATTR_RO(pos);

static struct attribute *as1509_attrs[] = {
	&dev_attr_enable.attr,
	&dev_attr_xyz.attr,
	&dev_attr_pos.attr,
	NULL,
};

ATTRIBUTE_GROUPS(as1509);

#if defined(CONFIG_OF)
static int as1509_parse_dt(struct as1509_data *d)
{
	struct device_node *np = d->client->dev.of_node;
	u32 val;

	d->pwr_gpio = of_get_named_gpio(np, "as,pwr-gpio", 0);
	if (!gpio_is_valid(d->pwr_gpio)) {
		dev_err(&d->client->dev, "invalid pwr gpio\n");
		return -EINVAL;
	}

	d->irq_gpio = of_get_named_gpio(np, "as,irq-gpio", 0);
	if (!gpio_is_valid(d->irq_gpio))
		d->irq_gpio = -1;

	if (of_property_read_u32(np, "key-code-up", &val))
		val = KEY_F7;
	d->keys[AS1509_POS_IN] = val;

	if (of_property_read_u32(np, "key-code-down", &val))
		val = KEY_F8;
	d->keys[AS1509_POS_OUT] = val;

	if (of_property_read_u32(np, "key-code-front", &val))
		val = KEY_F3;
	d->keys[AS1509_POS_FRONT] = val;

	if (of_property_read_u32(np, "key-code-back", &val))
		val = KEY_F4;
	d->keys[AS1509_POS_BACK] = val;

	dev_info(&d->client->dev,
		 "keys up=%u down=%u front=%u back=%u\n",
		 d->keys[0], d->keys[1], d->keys[2], d->keys[3]);
	return 0;
}
#else
static int as1509_parse_dt(struct as1509_data *d)
{
	return -EINVAL;
}
#endif

static int as1509_input_init(struct as1509_data *d)
{
	struct input_dev *input;
	int i;
	int ret;

	input = devm_input_allocate_device(&d->client->dev);
	if (!input)
		return -ENOMEM;

	d->input = input;
	input->name = AS1509_DEV_NAME;
	input->id.bustype = BUS_I2C;

	for (i = 0; i < AS1509_POS_NUM; i++) {
		__set_bit(d->keys[i], input->keybit);
		__set_bit(EV_KEY, input->evbit);
	}

	input_set_abs_params(input, ABS_X, -32768, 32767, 0, 0);
	input_set_abs_params(input, ABS_Y, -32768, 32767, 0, 0);
	input_set_abs_params(input, ABS_Z, -32768, 32767, 0, 0);

	ret = input_register_device(input);
	if (ret)
		return ret;

	return 0;
}

static int as1509_i2c_probe(struct i2c_client *client,
			     const struct i2c_device_id *id)
{
	struct as1509_data *d;
	int ret;

	d = devm_kzalloc(&client->dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;

	d->client = client;
	i2c_set_clientdata(client, d);
	g_as1509 = d;
	mutex_init(&d->lock);
	d->pos = AS1509_POS_IN;

	/* 先给芯片上电，再解析 DTB 并初始化 */
	ret = as1509_parse_dt(d);
	if (ret)
		return ret;

	ret = devm_gpio_request_one(&client->dev, d->pwr_gpio,
				    GPIOF_OUT_INIT_LOW, "as1509-pwr");
	if (ret) {
		dev_err(&client->dev, "request pwr gpio failed: %d\n", ret);
		return ret;
	}
	as1509_set_poweron(d, true);

	if (gpio_is_valid(d->irq_gpio)) {
		devm_gpio_request(&client->dev, d->irq_gpio, "as1509-irq");
		gpio_direction_input(d->irq_gpio);
	}

	ret = as1509_init(d);
	if (ret) {
		dev_err(&client->dev, "chip init failed: %d\n", ret);
		as1509_set_poweron(d, false);
		g_as1509 = NULL;
		return ret;
	}

	ret = as1509_input_init(d);
	if (ret) {
		dev_err(&client->dev, "input init failed: %d\n", ret);
		goto err_poweroff;
	}

	d->misc.minor = MISC_DYNAMIC_MINOR;
	d->misc.name = AS1509_DEV_NAME;
	d->misc.fops = &as1509_fops;
	ret = misc_register(&d->misc);
	if (ret) {
		dev_err(&client->dev, "misc register failed: %d\n", ret);
		goto err_poweroff;
	}

	d->cls = class_create(THIS_MODULE, AS1509_DEV_NAME);
	if (IS_ERR(d->cls)) {
		ret = PTR_ERR(d->cls);
		goto err_misc;
	}
	d->cls->dev_groups = as1509_groups;
	d->cls_dev = device_create(d->cls, NULL, 0, NULL, "device");
	if (IS_ERR(d->cls_dev)) {
		ret = PTR_ERR(d->cls_dev);
		goto err_class;
	}

	d->wq = alloc_workqueue("as1509", WQ_MEM_RECLAIM, 0);
	if (!d->wq) {
		ret = -ENOMEM;
		goto err_device;
	}
	INIT_DELAYED_WORK(&d->poll_work, as1509_poll_work);

	dev_info(&client->dev, "AS1509 driver probed successfully!\n");
	return 0;

err_device:
	device_unregister(d->cls_dev);
err_class:
	class_destroy(d->cls);
err_misc:
	misc_deregister(&d->misc);
err_poweroff:
	as1509_set_poweron(d, false);
	g_as1509 = NULL;
	return ret;
}

static int as1509_i2c_remove(struct i2c_client *client)
{
	struct as1509_data *d = i2c_get_clientdata(client);

	if (!d)
		return 0;

	as1509_stop_poll(d);
	destroy_workqueue(d->wq);
	if (d->cls_dev)
		device_unregister(d->cls_dev);
	if (d->cls)
		class_destroy(d->cls);
	misc_deregister(&d->misc);
	as1509_set_poweron(d, false);
	g_as1509 = NULL;
	return 0;
}

static void as1509_i2c_shutdown(struct i2c_client *client)
{
	struct as1509_data *d = i2c_get_clientdata(client);

	if (d)
		as1509_set_poweron(d, false);
}

static const struct i2c_device_id as1509_i2c_id[] = {
	{ AS1509_I2C_NAME, 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, as1509_i2c_id);

static const struct of_device_id as1509_i2c_of_match[] = {
	{ .compatible = "as,as1509_i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, as1509_i2c_of_match);

static struct i2c_driver as1509_i2c_driver = {
	.driver = {
		.name		= AS1509_I2C_NAME,
		.of_match_table	= as1509_i2c_of_match,
	},
	.probe		= as1509_i2c_probe,
	.remove		= as1509_i2c_remove,
	.shutdown	= as1509_i2c_shutdown,
	.id_table	= as1509_i2c_id,
};

module_i2c_driver(as1509_i2c_driver);

MODULE_DESCRIPTION("AS1509 3D magnetic switch driver");
MODULE_LICENSE("GPL");
