/*
 * psdump: 启动早期抓取 0x9efc0000 的 pstore/ramoops 持久内存区。
 *
 * 用途：5.10 内核黑匣子调试。ramoops 的 persistent_ram_zap 只重置记录头，
 * 不清数据区，因此在 early_initcall 把整块区域原样拷出来，rootfs 起来后
 * 通过 /proc/psdump 读出，即可看到上一个内核残留的日志文本。
 *
 * 该区域在 4.14 DTB 的 reserved-memory 里，无 no-map，线性映射可直接访问。
 */

#include <linux/fs.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/proc_fs.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#define PSD_PHYS	0x9efc0000UL
#define PSD_SIZE	0x40000UL
#define PSD_ZONE	0x9600UL

static unsigned char psd_buf[PSD_SIZE];
static bool psd_ready;

static int __init psd_capture(void)
{
	const unsigned char *src = (const unsigned char *)__va(PSD_PHYS);
	unsigned long off;
	int i;

	pr_info("psdump: capture start, src=0x%lx\n", (unsigned long)src);
	memcpy(psd_buf, src, PSD_SIZE);
	psd_ready = true;
	pr_info("psdump: captured 0x%lx bytes at 0x%lx\n", PSD_SIZE, PSD_PHYS);

	/* 每个 zone 的前 16 字节：sig / start / size */
	for (i = 0; i < 5; i++) {
		const unsigned int *h = (const unsigned int *)(psd_buf + i * PSD_ZONE);

		pr_info("psdump: zone%d sig=0x%08x start=%u size=%u\n",
			i, h[0], h[1], h[2]);
	}

	/* 找关键字，打印命中位置与上下文 */
	for (off = 0; off + 160 < PSD_SIZE; off++) {
		char *p = (char *)psd_buf + off;

		if (!strncmp(p, "Linux version", 13) ||
		    !strncmp(p, "EARLYLOG", 8)) {
			pr_info("psdump: hit at 0x%lx: %.128s\n", off, p);
			off += 0x800;
		}
	}

	return 0;
}
early_initcall(psd_capture);

static ssize_t psd_read(struct file *file, char __user *ubuf,
			size_t count, loff_t *ppos)
{
	size_t left;

	if (!psd_ready)
		return -ENODATA;
	if (*ppos >= PSD_SIZE)
		return 0;

	left = PSD_SIZE - (size_t)*ppos;
	if (count > left)
		count = left;
	if (copy_to_user(ubuf, psd_buf + *ppos, count))
		return -EFAULT;

	*ppos += count;
	return count;
}

static const struct file_operations psd_fops = {
	.read = psd_read,
	.llseek = default_llseek,
};

static int __init psd_proc_init(void)
{
	if (!proc_create("psdump", 0444, NULL, &psd_fops))
		return -ENOMEM;
	return 0;
}
late_initcall(psd_proc_init);

MODULE_LICENSE("GPL");
