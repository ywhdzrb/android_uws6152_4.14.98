// SPDX-License-Identifier: GPL-2.0-only
/*
 * map_user：物理地址到用户空间的映射通道
 *
 * 原厂镜像反汇编（map_user_probe/ioctl/mmap）：
 *   misc 设备 "map_user"
 *   ioctl 0xc0186f18（结构 24 字节：{u64 phy_addr; u64 reserved; u64 size;}）
 *   mmap 用 vm_iomap_memory 把 phy_addr/size 映射到进程地址空间
 *
 * 用途：厂商服务把一段物理内存（DSP/共享内存）映射到用户态直接访问。
 */

#include <linux/module.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/io.h>

#define MAP_USER_IOC_MAGIC     0xC0
#define MAP_USER_IOC_MAP       0xC0186f18

struct map_user_param {
    u64 phy_addr;
    u64 reserved;
    u64 size;
};

struct map_user_data {
    u64 phy_addr;
    u64 size;
};

static int map_user_open(struct inode *inode, struct file *file)
{
    struct map_user_data *data;

    data = kzalloc(sizeof(*data), GFP_KERNEL);
    if (!data)
        return -ENOMEM;
    file->private_data = data;
    return 0;
}

static int map_user_release(struct inode *inode, struct file *file)
{
    kfree(file->private_data);
    return 0;
}

static long map_user_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
    struct map_user_data *data = file->private_data;
    struct map_user_param param;

    if (!data)
        return -EINVAL;
    if (cmd != MAP_USER_IOC_MAP)
        return -ENOTTY;

    if (copy_from_user(&param, (void __user *)arg, sizeof(param)))
        return -EFAULT;

    data->phy_addr = param.phy_addr;
    data->size = param.size;
    return 0;
}

static int map_user_mmap(struct file *file, struct vm_area_struct *vma)
{
    struct map_user_data *data = file->private_data;

    if (!data || !data->phy_addr || !data->size)
        return -EINVAL;

    vma->vm_page_prot = vm_get_page_prot(vma->vm_flags);
    return vm_iomap_memory(vma, data->phy_addr, data->size);
}

static const struct file_operations map_user_fops = {
    .owner = THIS_MODULE,
    .open = map_user_open,
    .release = map_user_release,
    .unlocked_ioctl = map_user_ioctl,
#ifdef CONFIG_COMPAT
    .compat_ioctl = map_user_ioctl,
#endif
    .mmap = map_user_mmap,
};

static struct miscdevice map_user_dev = {
    .minor = MISC_DYNAMIC_MINOR,
    .name = "map_user",
    .fops = &map_user_fops,
};

/* 原厂是 platform driver（板级代码创建 platform device），
 * W527 的 DTB 没有对应节点，改为直接注册 misc，保证 /dev/map_user 存在 */
static int __init map_user_init(void)
{
    int ret = misc_register(&map_user_dev);
    if (ret)
        pr_err("can't register miscdev minor=%d (%d)\n",
               map_user_dev.minor, ret);
    return ret;
}

static void __exit map_user_exit(void)
{
    misc_deregister(&map_user_dev);
}

module_init(map_user_init);
module_exit(map_user_exit);

MODULE_AUTHOR("tikva");
MODULE_DESCRIPTION("Physical memory mapping channel for userspace");
MODULE_LICENSE("GPL v2");
