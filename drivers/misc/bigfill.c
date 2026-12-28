#include <linux/module.h>
static const char bigfill_data[8 * 1024 * 1024] __attribute__((used)) = {1};
static int __init bigfill_init(void) { return 0; }
static void __exit bigfill_exit(void) {}
module_init(bigfill_init);
module_exit(bigfill_exit);
MODULE_LICENSE("GPL");
