// SPDX-License-Identifier: GPL-2.0-only
/*
 * HX3918 心率/血氧传感器驱动（W527 手表）
 *
 * 硬件：天易合芯 HX3918，I2C2 地址 0x44，compatible "tyhx,hx3918"。
 * 接口对齐原厂 sensors.ums312.so：
 *   /sys/class/hrdrv/hx3605_heartrate/{heartrate,blood,spo2_enable,set_mode,wear_status,
 *                                      factory_test,hx3918_test,heartrate_enable}
 *   /dev/ty_heartrate misc 设备
 *   input "hx3918"（EV_ABS ABS_RX/RY/RZ + EV_REL REL_X/Y/Z）
 *
 * 寄存器协议来自原厂镜像 hx3918 驱动反汇编：
 *   0x00 CHIP_ID（0x27 = HX3918）
 *   0x01 软复位（写 0x00，延迟 5ms）
 *   0x40 FIFO 计数（低 7 位）
 *   0x41 FIFO 数据入口
 * 写寄存器：i2c_master_send {reg, val}；读：先写 reg 再读。
 *
 * 心率算法：原厂使用 tyhx 算法库（PPG 滤波 + 峰值检测 + 血氧 R 值）。
 * 本驱动先实现结构完整的骨架：FIFO 读取、绿光均值基线、简化心率估计，
 * 结果通过 sysfs 暴露，后续可按反汇编逐段替换算法。
 */

#include <linux/module.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/of.h>
#include <linux/delay.h>
#include <linux/workqueue.h>
#include <linux/jiffies.h>
#include <linux/pm.h>
#include <linux/device.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/string.h>

#define HX3918_REG_CHIP_ID     0x00
#define HX3918_REG_RESET       0x01
#define HX3918_REG_FIFO_CTRL   0x3D
#define HX3918_REG_FIFO_CNT    0x40
#define HX3918_REG_FIFO_DATA   0x41

#define HX3918_CHIP_ID         0x27
#define HX3918_FIFO_DEPTH      32
#define HX3918_POLL_INTERVAL   100    /* ms */

/* 原厂 hx3918_read_fifo_data 每次 burst 读 3 字节，样本值取前两字节（高字节在前） */
#define HX3918_SAMPLE_SIZE     3

struct hx3918_data {
    struct i2c_client *client;
    struct input_dev *input;
    struct miscdevice misc;
    struct class *cls;
    struct device *dev;
    struct delayed_work work;
    struct mutex lock;

    bool heartrate_en;
    bool spo2_en;
    bool blood_en;
    bool wear;
    int heartrate;
    int spo2;
    int sbp, dbp;
    int mode;
    /* 原厂 tyhx_hrs_alg 频域核心（逆向）：
     * 110-bin 滑动 DFT（200 样本窗，25Hz），10-bit 相位累加器，
     * 步进 (i+28) → 25*60/1024 = 1.4648 bpm/bin，覆盖 40..200 bpm；
     * 心率取频谱主峰，不做时域波峰计数（重搏波不会再翻倍） */
    u16 dft_phase[110];
    u16 dft_phase2[110]; /* 减法相位（原厂 ST[0x12a]，比加法相位晚 200 样本起算） */
    s32 dft_re[110];
    s32 dft_im[110];
    s32 dft_ring[200];
    int dft_ring_pos;
    int dft_ring_cnt;
    s32 dft_prev;        /* 上一 bin 能量（局部极大判定） */
    s32 dft_prev2;       /* 上上 bin 能量 */
    s32 dft_maxv;
    s32 pk_energy[6];    /* 前 6 谱峰能量，升序：[5] 最强 */
    u16 pk_bpm[6];       /* 对应心率 = (bin+27)*750>>9 */
    u8  pk_bin[6];
    u8  pk_qual[6];      /* 峰值稳定计数（原厂 bufA6） */
    u8  prev_pos[6];     /* 上一样本各槽 bpm 低字节（原厂 ST[0xf2d]） */
    u8  prev_qual[6];    /* 上一样本稳定计数（原厂 ST[0xf33]） */
    int hr_s1;           /* 原厂 ST[1]：本样本心率估计 */
    int hr_s2;           /* 原厂 ST[2]：上一样本值 */
    int hr_smooth8;      /* 原厂 ST[0x4]：平滑状态（心率×8） */
    int hr_out;          /* 原厂 ST[0]：平滑输出 */
    int ac_d1, ac_d2;    /* ac[n-1], ac[n-2]（原厂 ST[0xc]/[0x10]） */
    int y1_d1, y1_d2;    /* y1[n-1], y1[n-2]（原厂 ST[0x20]/[0x24]） */

    /* 原厂算法状态（tyhx_hrs_alg 逆向）：
     * 预热 400 样本（25Hz 约 16 秒）后才判定心率有效性 */
    unsigned int sample_count;   /* 原厂 ST[0x8] */

    /* 两级 IIR 带通（原厂 tyhx_hrs_alg 系数）：
     *   y1 = ac - ((-109*y1_1 + 51*y1_2) >> 6)
     *   y2 = y1 - ((-83*y2_1 + 42*y2_2) >> 6)
     * 输入必须是 AC 分量（原始 - 自适应基线），否则 DC 放大溢出 */
    int iir1_y1, iir1_y2;
    int iir2_y1, iir2_y2;
    int baseline;       /* 自适应基线 DC */
    bool baseline_init;
    /* 原厂 tyhx_hrs_alg 每样本前置处理状态（tyhx-algorithm.md §2） */
    int hist[4];        /* 原始样本历史 hist[0..3]，去毛刺用 */
    int last_ac;        /* 上一次 AC 值，基线突变校正 */
    int last_sample;    /* 上一个样本，超限检测 */
    int limit_cnt;      /* 超限计数（上限 10） */
    int bad_timer;      /* 信号不良倒计时（超限触发置 50） */
    int ac_hist[15];    /* AC 历史（每 3 样本移位，count>25） */
    int sig_strength;   /* 原厂 +0xfa8 = ac >> 3 */
    bool iir_ready;      /* 心率测量已初始化 */
    bool first_read;     /* FIFO 首个样本需丢弃（原厂 +0xba1 标志） */

    /* 血氧：红/红外双通道统计（FIFO 样本按奇偶交替通道，
     * 具体通道顺序需硬件实测确认；R = (ACr/DCr)/(ACi/DCi)，
     * SpO2 = 110 - 25*R，与原厂 tyhx_spo2 校准曲线一致） */
    s32 spo2_sum[2];
    s32 spo2_min[2];
    s32 spo2_max[2];
    int spo2_n[2];
    int spo2_val;
    int spo2_r_x1000;

    /* 血氧模式（原厂 hx3918_spo2_ppg_init 寄存器序列 + 4 通道 FIFO） */
    int chip_mode;   /* 0=HR/血压模式, 1=SpO2 模式 */
    s32 spo2_rbuf[128];   /* 原始通道值（红光候选） */
    s32 spo2_ibuf[128];   /* 原始通道值（红外候选） */
    s32 spo2_gbuf[128];   /* 原始通道值（绿光候选） */
    int spo2_ring_pos;
    int spo2_ring_cnt;
    int spo2_dbg_tick;
};

static struct hx3918_data *hx3918data;

static int hx3918_i2c_write(struct hx3918_data *data, u8 reg, u8 val)
{
    u8 buf[2] = { reg, val };
    struct i2c_msg msg = {
        .addr = data->client->addr,
        .flags = 0,
        .len = 2,
        .buf = buf,
    };
    int ret;

    ret = i2c_transfer(data->client->adapter, &msg, 1);
    if (ret != 1) {
        dev_err(&data->client->dev, "write reg 0x%02x failed: %d\n", reg, ret);
        return ret < 0 ? ret : -EIO;
    }
    return 0;
}

static int hx3918_i2c_read(struct hx3918_data *data, u8 reg, u8 *buf, int len)
{
    struct i2c_msg msgs[2] = {
        {
            .addr = data->client->addr,
            .flags = 0,
            .len = 1,
            .buf = &reg,
        },
        {
            .addr = data->client->addr,
            .flags = I2C_M_RD,
            .len = len,
            .buf = buf,
        },
    };
    int ret;

    ret = i2c_transfer(data->client->adapter, msgs, 2);
    if (ret != 2)
        return ret < 0 ? ret : -EIO;
    return 0;
}

static int hx3918_chip_check(struct hx3918_data *data)
{
    int i, ret;
    u8 id = 0;

    for (i = 0; i < 10; i++) {
        hx3918_i2c_write(data, HX3918_REG_RESET, 0x00);
        msleep(5);
        ret = hx3918_i2c_read(data, HX3918_REG_CHIP_ID, &id, 1);
        if (ret == 0 && id == HX3918_CHIP_ID) {
            dev_info(&data->client->dev, "chip id 0x%02x check ok\n", id);
            return 0;
        }
    }
    dev_err(&data->client->dev, "chip id check failed, got 0x%02x\n", id);
    return -ENODEV;
}

/* 原厂 hx3918_hrs_ppg_init 的寄存器序列（从镜像反汇编逐条提取）。
 * 0x1C/0x20/0x23 是 LED 驱动配置：原厂 0x1C 读常量区 0x8a1e3d0 字节=0x10，
 * 0x20=0x20，0x23=0xaf。此前全写 0 导致心率模式 LED 完全不亮（无绿光）。 */
static const u8 hx3918_init_seq[][2] = {
    {0x16, 0x0f}, {0x17, 0xf5}, {0x18, 0x00}, {0x19, 0x05},
    {0x1a, 0x00}, {0x1b, 0x5e}, {0x1c, 0x10}, {0x1d, 0x10},
    {0x1e, 0x40}, {0x1f, 0x40}, {0x20, 0x20}, {0x21, 0x00},
    {0x23, 0xaf}, {0x24, 0x55}, {0x25, 0x55}, {0x26, 0x40},
    {0x27, 0x00}, {0x28, 0x00}, {0x29, 0x00}, {0x2a, 0x20},
    {0x2b, 0x10}, {0x2c, 0x00}, {0x2d, 0x00}, {0x2e, 0x00},
    {0x2f, 0x00}, {0x36, 0x18}, {0x4e, 0x00}, {0x6d, 0x00},
    {0xf0, 0x22}, {0xf1, 0x28}, {0xf2, 0x04}, {0xf3, 0x70},
    {0xf4, 0x32}, {0xf5, 0x89}, {0xf6, 0x2b}, {0xf7, 0x85},
    {0xf8, 0x27}, {0xf9, 0x00}, {0xfa, 0x88}, {0xfb, 0x40},
    /* 原厂 hrs_ppg_init 在 0xFB 之后还会再写一次 0xF6=0x2B（LED 控制区），
     * 之前提取序列时漏了这条，导致 PPG 采集中 LED 不亮 */
    {0xf6, 0x2b},
    {0x3d, 0x83}, {0x3e, 0x20}, {0x3c, 0x1f}, {0x37, 0x00},
    {0x3b, 0x00}, {0x3b, 0x10}, {0x4d, 0x01}, {0x4d, 0x00},
};

static int hx3918_hrs_init(struct hx3918_data *data)
{
    int i;

    /* 原厂 hx3918_ppg_on(): 写 0x01=0 并延时 5ms */
    hx3918_i2c_write(data, 0x01, 0x00);
    msleep(5);

    for (i = 0; i < ARRAY_SIZE(hx3918_init_seq); i++) {
        if (hx3918_i2c_write(data, hx3918_init_seq[i][0], hx3918_init_seq[i][1]))
            return -EIO;
        /* 原厂在两次 0x4D(0x01/0x00) 之后各延时 5ms */
        if (hx3918_init_seq[i][0] == 0x4d)
            msleep(5);
    }
    /* 注：原厂 hx3918_hrs_cal_init()（0x18=0x40/0x19=0x01/0x3d=0/0x36=0x08/0x4d 脉冲）
     * 只在校准阶段临时使用；常驻写会让 LED 常亮，故测量态不写这组寄存器 */

    /* 原厂 Init_hrs_PPG_Calibration_Routine() 初始 state + hx3918_hrs_updata_reg():
     *   state[4]=0x40 -> 0x28 (绿光 LED 电流)
     *   state[6]=0/state[7]=0 -> 0x2e/0x2f (红/红外 LED 电流)
     *   state[8]=0x05 -> 0x1e/0x1f
     * 之前这些寄存器停留在 init 序列里的 0（0x28=0 → LED 电流 0），所以 PPG 采集时灯不亮 */
    hx3918_i2c_write(data, 0x28, 0x40);
    hx3918_i2c_write(data, 0x2e, 0x00);
    hx3918_i2c_write(data, 0x2f, 0x00);
    hx3918_i2c_write(data, 0x1e, 0x05);
    hx3918_i2c_write(data, 0x1f, 0x05);

    dev_info(&data->client->dev, "hrs init sequence done (%d regs)\n",
             (int)ARRAY_SIZE(hx3918_init_seq));
    return 0;
}

/* 原厂 hx3918_read_fifo_data 协议（0x85f067c 反汇编）：
 *   0x40 读 FIFO 计数 → 一次 burst 读 0x41（样本数 × 3 字节）
 *   每 3 字节样本：data = b0 | b1<<8 | (b2 & mask)<<16
 *     b2 bit4 = 1 → 20 位有符号（减 0x100000），bit4 = 0 → 21 位无符号
 *   首次读取先丢 3 字节（原厂 +0xba1 标志）
 *   清 FIFO：读 0x3D 保存值 → 写 0 → delay 5ms → 写回保存值
 */
static int hx3918_fifo_read(struct hx3918_data *data, int *samples, int max)
{
    u8 cnt = 0, save = 0;
    u8 *buf;
    int ns, i, ret;

    ret = hx3918_i2c_read(data, HX3918_REG_FIFO_CNT, &cnt, 1);
    if (ret)
        return 0;
    cnt &= 0x7F;
    if (cnt < 4)
        return 0;

    /* 原厂 w19 = ((cnt - 2) / 2) * 2，样本数 */
    ns = ((cnt - 2) / 2) * 2;
    if (ns > max)
        ns = max;
    if (ns <= 0)
        return 0;

    buf = kzalloc(ns * HX3918_SAMPLE_SIZE, GFP_KERNEL);
    if (!buf)
        return 0;

    if (!data->first_read) {
        hx3918_i2c_read(data, HX3918_REG_FIFO_DATA, buf, HX3918_SAMPLE_SIZE);
        data->first_read = true;
    }

    ret = hx3918_i2c_read(data, HX3918_REG_FIFO_DATA, buf,
                          ns * HX3918_SAMPLE_SIZE);
    if (ret) {
        kfree(buf);
        return 0;
    }

    for (i = 0; i < ns; i++) {
        u8 *p = buf + i * HX3918_SAMPLE_SIZE;
        u32 v = p[0] | (p[1] << 8);

        if (p[2] & 0x10)
            v = (v | ((u32)(p[2] & 0x0F) << 16)) - 0x100000;  /* 20 位有符号 */
        else
            v = v | ((u32)(p[2] & 0x1F) << 16);               /* 21 位 */
        samples[i] = (int)v * 2;                                /* 原厂 ×2 */
    }

    /* 清 FIFO：原厂读 0x3D 保存值，写 0，延时 5ms，写回保存值 */
    hx3918_i2c_read(data, HX3918_REG_FIFO_CTRL, &save, 1);
    hx3918_i2c_write(data, HX3918_REG_FIFO_CTRL, 0x00);
    msleep(5);
    hx3918_i2c_write(data, HX3918_REG_FIFO_CTRL, save);

    kfree(buf);
    return ns;
}

/* 原厂 tyhx_hrs_alg 心率算法（频域，逆向自原厂 vmlinux 0xffffff80085f6790）
 *
 * 原厂不是时域数波峰，而是对 IIR 带通输出做滑动 DFT：
 *   1) 110 个 bin（i=0..109），i 的 10-bit 相位累加器每样本步进 (i+28)：
 *        频率 = (i+28)*25/1024 Hz，换算 bpm = (i+28)*25*60/1024
 *        = (i+28)*1.4648，覆盖约 40..200 bpm
 *   2) 正弦表为 256 项四分之一波表（0..255，原厂 rodata 0xffffff8008a1e418），
 *      相位按象限折叠出 sin/cos
 *   3) 200 样本窗（环形缓冲，25Hz≈8s）：每样本 acc += (y2>>3)*sin/cos，
 *      同时减去窗口最旧样本的贡献
 *   4) 每样本算 E[i] = (Re>>18)^2 + (Im>>18)^2，局部极大插入
 *      能量最大的 6 个谱峰（升序，[5] 最强），bpm = (bin+27)*750>>9
 *   5) 心率取最强谱峰（原厂 ST[1]）：
 *        count<=640 或 60<=hr<100：直接取（无峰则 80）
 *        否则要求 E>4000 且稳定计数>5 且 E[5] > 2*E[4]
 *        次强峰若是 2 倍频（|hr5-2*hr4|<=3）且 hr4<=54 则取 hr4（防谐波锁定）
 *   6) 输出 3:1 指数平滑：s8=(3*s8 + hr*8)>>2，out = s8>>3
 * 频域取主频不会被重搏波重复计数，修复时域峰值法的 2 倍读数偏差。
 */
#define HX3918_DFT_BINS   110
#define HX3918_DFT_WIN    200
#define HX3918_DFT_PEAKS  6
#define HX3918_WARMUP_SAMPLES 225  /* 原厂 alg_ram[0xc74]=2 在 count==0xe1 置位 */

static const u8 hx3918_sin_tbl[256] = {
	0x00, 0x01, 0x03, 0x04, 0x06, 0x07, 0x09, 0x0a, 0x0c, 0x0e, 0x0f, 0x11, 0x12, 0x14, 0x15, 0x17,
	0x19, 0x1a, 0x1c, 0x1d, 0x1f, 0x20, 0x22, 0x24, 0x25, 0x27, 0x28, 0x2a, 0x2b, 0x2d, 0x2e, 0x30,
	0x31, 0x33, 0x35, 0x36, 0x38, 0x39, 0x3b, 0x3c, 0x3e, 0x3f, 0x41, 0x42, 0x44, 0x45, 0x47, 0x48,
	0x4a, 0x4b, 0x4d, 0x4e, 0x50, 0x51, 0x53, 0x54, 0x56, 0x57, 0x59, 0x5a, 0x5c, 0x5d, 0x5f, 0x60,
	0x61, 0x63, 0x64, 0x66, 0x67, 0x69, 0x6a, 0x6c, 0x6d, 0x6e, 0x70, 0x71, 0x73, 0x74, 0x75, 0x77,
	0x78, 0x7a, 0x7b, 0x7c, 0x7e, 0x7f, 0x80, 0x82, 0x83, 0x84, 0x86, 0x87, 0x88, 0x8a, 0x8b, 0x8c,
	0x8e, 0x8f, 0x90, 0x92, 0x93, 0x94, 0x95, 0x97, 0x98, 0x99, 0x9b, 0x9c, 0x9d, 0x9e, 0x9f, 0xa1,
	0xa2, 0xa3, 0xa4, 0xa6, 0xa7, 0xa8, 0xa9, 0xaa, 0xab, 0xad, 0xae, 0xaf, 0xb0, 0xb1, 0xb2, 0xb3,
	0xb5, 0xb6, 0xb7, 0xb8, 0xb9, 0xba, 0xbb, 0xbc, 0xbd, 0xbe, 0xbf, 0xc0, 0xc1, 0xc2, 0xc3, 0xc4,
	0xc5, 0xc6, 0xc7, 0xc8, 0xc9, 0xca, 0xcb, 0xcc, 0xcd, 0xce, 0xcf, 0xd0, 0xd1, 0xd2, 0xd3, 0xd3,
	0xd4, 0xd5, 0xd6, 0xd7, 0xd8, 0xd9, 0xd9, 0xda, 0xdb, 0xdc, 0xdd, 0xdd, 0xde, 0xdf, 0xe0, 0xe1,
	0xe1, 0xe2, 0xe3, 0xe3, 0xe4, 0xe5, 0xe6, 0xe6, 0xe7, 0xe8, 0xe8, 0xe9, 0xea, 0xea, 0xeb, 0xeb,
	0xec, 0xed, 0xed, 0xee, 0xee, 0xef, 0xef, 0xf0, 0xf1, 0xf1, 0xf2, 0xf2, 0xf3, 0xf3, 0xf4, 0xf4,
	0xf4, 0xf5, 0xf5, 0xf6, 0xf6, 0xf7, 0xf7, 0xf7, 0xf8, 0xf8, 0xf9, 0xf9, 0xf9, 0xfa, 0xfa, 0xfa,
	0xfb, 0xfb, 0xfb, 0xfb, 0xfc, 0xfc, 0xfc, 0xfc, 0xfd, 0xfd, 0xfd, 0xfd, 0xfe, 0xfe, 0xfe, 0xfe,
	0xfe, 0xfe, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
};

static void hx3918_dft_reset(struct hx3918_data *data)
{
	memset(data->dft_phase, 0, sizeof(data->dft_phase));
	memset(data->dft_phase2, 0, sizeof(data->dft_phase2));
	data->ac_d1 = data->ac_d2 = 0;
	data->y1_d1 = data->y1_d2 = 0;
	memset(data->dft_re, 0, sizeof(data->dft_re));
	memset(data->dft_im, 0, sizeof(data->dft_im));
	memset(data->dft_ring, 0, sizeof(data->dft_ring));
	memset(data->pk_energy, 0, sizeof(data->pk_energy));
	memset(data->pk_bpm, 0, sizeof(data->pk_bpm));
	memset(data->pk_bin, 0, sizeof(data->pk_bin));
	memset(data->pk_qual, 0, sizeof(data->pk_qual));
	memset(data->prev_pos, 0, sizeof(data->prev_pos));
	memset(data->prev_qual, 0, sizeof(data->prev_qual));
	data->dft_ring_pos = 0;
	data->dft_ring_cnt = 0;
	data->dft_prev = 0;
	data->dft_prev2 = 0;
	data->dft_maxv = 0;
	data->hr_s1 = 0;
	data->hr_s2 = 0;
	data->hr_smooth8 = 0;
	data->hr_out = 0;
}

/* 每样本：滑动 DFT + 谱峰维护 + 原厂心率选择 + 平滑 */
static void hx3918_dft_push(struct hx3918_data *data, int y2)
{
	s32 outv, d;
	s32 prev2 = data->dft_prev2, prev = data->dft_prev;
	int i, k;
	int w6, w4, a6, a4, q5, hr;

	outv = (data->dft_ring_cnt >= HX3918_DFT_WIN) ?
	       data->dft_ring[data->dft_ring_pos] : 0;
	d = y2 >> 3;
	/* 原厂循环 A（count>25）：新样本乘 e^{jθ} 累加，相位步进 (i+28) */
	if (data->sample_count > 25) {
		for (i = 0; i < HX3918_DFT_BINS; i++) {
			u32 ph = (u32)data->dft_phase[i] + i + 28;
			int idx, q, s, c;

			ph &= 0xffff;
			if (ph > 0x3ff)
				ph -= 0x400;
			data->dft_phase[i] = (u16)ph;
			idx = ph & 0xff;
			q = ph >> 8;
			s = hx3918_sin_tbl[idx];
			c = hx3918_sin_tbl[255 - idx];
			if (q == 1) {
				int t = s;
				s = c;
				c = -t;
			} else if (q == 2) {
				s = -s;
				c = -c;
			} else if (q == 3) {
				int t = s;
				s = -c;
				c = t;
			}
			data->dft_re[i] += d * c;
			data->dft_im[i] += d * s;
		}
	}
	/* 原厂循环 B（count>225）：减去窗口最旧样本；相位用独立累加器（滞后 200 样本起算，
	 * 等价于用旧样本自己的相位，而不是当前相位） */
	if (data->sample_count > 225 && data->dft_ring_cnt >= HX3918_DFT_WIN) {
		s32 oldv = outv >> 3;

		for (i = 0; i < HX3918_DFT_BINS; i++) {
			u32 ph = (u32)data->dft_phase2[i] + i + 28;
			int idx, q, s, c;

			ph &= 0xffff;
			if (ph > 0x3ff)
				ph -= 0x400;
			data->dft_phase2[i] = (u16)ph;
			idx = ph & 0xff;
			q = ph >> 8;
			s = hx3918_sin_tbl[idx];
			c = hx3918_sin_tbl[255 - idx];
			if (q == 1) {
				int t = s;
				s = c;
				c = -t;
			} else if (q == 2) {
				s = -s;
				c = -c;
			} else if (q == 3) {
				int t = s;
				s = -c;
				c = t;
			}
			data->dft_re[i] -= oldv * c;
			data->dft_im[i] -= oldv * s;
		}
	}
	data->dft_ring[data->dft_ring_pos] = y2;
	data->dft_ring_pos++;
	if (data->dft_ring_pos >= HX3918_DFT_WIN)
		data->dft_ring_pos = 0;
	if (data->dft_ring_cnt < HX3918_DFT_WIN)
		data->dft_ring_cnt++;

	/* 能量谱 + 前 6 谱峰（升序，[5] 最强） */
	for (i = 0; i < HX3918_DFT_BINS; i++) {
		s32 er = data->dft_re[i] >> 18;
		s32 ei = data->dft_im[i] >> 18;
		s32 val = er * er + ei * ei;
		int pos = ((i + 27) * 750) >> 9;

		if (val < prev && prev >= prev2 && pos > 40 &&
		    prev > data->pk_energy[HX3918_DFT_PEAKS - 1]) {
			int j = HX3918_DFT_PEAKS - 1;

			while (j > 0 && data->pk_energy[j - 1] > prev)
				j--;
			for (k = HX3918_DFT_PEAKS - 1; k > j; k--) {
				data->pk_energy[k] = data->pk_energy[k - 1];
				data->pk_bpm[k] = data->pk_bpm[k - 1];
				data->pk_bin[k] = data->pk_bin[k - 1];
			}
			data->pk_energy[j] = prev;
			data->pk_bpm[j] = (u16)pos;
			data->pk_bin[j] = (u8)i;
		}
		prev2 = prev;
		prev = val;
		if (val > data->dft_maxv)
			data->dft_maxv = val;
	}
	data->dft_prev2 = prev2;
	data->dft_prev = prev;

	/* 谱峰稳定计数（原厂 bufA6 老化）：上一样本 ±5bpm 内的峰继承计数+1，上限 30 */
	{
		u8 nq[HX3918_DFT_PEAKS];

		for (i = 0; i < HX3918_DFT_PEAKS; i++) {
			nq[i] = 0;
			if (data->pk_bin[i] == 0)
				continue;	/* bin 0 视为空槽（原厂 arr60[i]==0） */
			nq[i] = 1;
			for (k = 0; k < HX3918_DFT_PEAKS; k++) {
				int dp = (int)data->pk_bpm[i] - (int)data->prev_pos[k];

				if (dp >= -5 && dp <= 5) {
					int qq = data->prev_qual[k] + 1;

					nq[i] = (qq > 30) ? 30 : qq;
					break;
				}
			}
		}
		for (i = 0; i < HX3918_DFT_PEAKS; i++) {
			data->pk_qual[i] = nq[i];
			data->prev_pos[i] = (u8)data->pk_bpm[i];
			data->prev_qual[i] = nq[i];
		}
	}

	/* 原厂 mode 0 路径的心率选择 */
	w6 = data->pk_bpm[5];
	w4 = data->pk_bpm[4];
	a6 = data->pk_energy[5];
	a4 = data->pk_energy[4];
	q5 = data->pk_qual[5];

	if (data->sample_count <= 640 || (w6 >= 60 && w6 < 100)) {
		hr = (w6 == 0) ? 80 : w6;
	} else {
		if (a6 > 4000 && q5 > 5 && a6 > 2 * a4)
			hr = w6;
		else
			hr = data->hr_s2;
		if (q5 > 20 && a6 > 2 * a4)
			hr = w6;
	}
	if (w6 - 2 * w4 >= -3 && w6 - 2 * w4 <= 3 && a6 < 2 * a4 && w4 <= 54)
		hr = w4;

	data->hr_s2 = data->hr_s1;
	data->hr_s1 = hr & 0xff;

	if (data->hr_smooth8 == 0)
		data->hr_smooth8 = (data->hr_s1 << 3) & 0xffff;
	else
		data->hr_smooth8 = (3 * data->hr_smooth8 + (data->hr_s1 << 3)) >> 2;
	data->hr_out = (data->hr_smooth8 >> 3) & 0xff;
}

/* 原厂 tyhx_hrs_alg 预处理：两次二阶差分 + 两级 IIR（0x85f6a88-0x85f7250 段）
 *   d1 = ac[n] - ac[n-2]                              (ST[0xc]/[0x10])
 *   y1 = d1 - ((-109*y1[n-1] + 51*y1[n-2]) >> 6)      (ST[0x14]/[0x18] -> ST[0x1c])
 *   d2 = y1[n] - y1[n-2]                              (ST[0x20]/[0x24])
 *   y2 = d2 - ((-83*y2[n-1] + 42*y2[n-2]) >> 6)       (ST[0x28]/[0x2c] -> ST[0x30])
 * 差分器 (1-z^-2) 抑制 DC/低频漂移（没有它频谱主峰会被低频漂移锁死在 bin 1 ≈41bpm） */
static int hx3918_iir_filter(struct hx3918_data *data, int ac)
{
    int d1, y1, d2, y2;

    d1 = ac - data->ac_d2;
    data->ac_d2 = data->ac_d1;
    data->ac_d1 = ac;

    y1 = d1 - ((-109 * data->iir1_y1 + 51 * data->iir1_y2) >> 6);
    data->iir1_y2 = data->iir1_y1;
    data->iir1_y1 = y1;

    d2 = y1 - data->y1_d2;
    data->y1_d2 = data->y1_d1;
    data->y1_d1 = y1;

    y2 = d2 - ((-83 * data->iir2_y1 + 42 * data->iir2_y2) >> 6);
    data->iir2_y2 = data->iir2_y1;
    data->iir2_y1 = y2;

    return y2;
}

static int hx3918_ppg_push(struct hx3918_data *data, int v)
{
    int ac, h;

    data->sample_count++;

    /* 2. 样本历史移位 */
    data->hist[3] = data->hist[2];
    data->hist[2] = data->hist[1];
    data->hist[1] = data->hist[0];
    data->hist[0] = v;

    /* 3. 去毛刺（count > 8）：突变 > 20000 沿用上一有效值 */
    if (data->sample_count > 8) {
        if (abs(data->hist[1] - data->hist[2]) > 20000 ||
            abs(data->hist[1] - v) > 20000)
            v = data->hist[1];
    }

    /* 4. 自适应基线（count > 9）：AC 突变 > 20000 时用 last_ac 校正基线 */
    if (!data->baseline_init) {
        data->baseline = v;
        data->baseline_init = true;
    }
    ac = v - data->baseline;
    if (abs(ac - data->last_ac) > 20000)
        data->baseline = v - data->last_ac;
    ac = v - data->baseline;
    data->last_ac = ac;

    /* 5. 超限检测：|sample-last| > 50000 计数++（上限 10），
     *    否则递减；计数 > 4 且 count > 320 置不良倒计时 50 */
    if (abs(v - data->last_sample) > 50000) {
        if (data->limit_cnt < 10)
            data->limit_cnt++;
    } else if (data->limit_cnt > 0) {
        data->limit_cnt--;
    }
    if (data->limit_cnt > 4 && data->sample_count > 320)
        data->bad_timer = 50;
    if (data->bad_timer > 0)
        data->bad_timer--;
    data->last_sample = v;

    /* 7. AC 历史（count > 25 且 count % 3 == 0，15 元素移位） */
    if (data->sample_count > 25 && (data->sample_count % 3) == 0) {
        for (h = 0; h < 14; h++)
            data->ac_hist[h] = data->ac_hist[h + 1];
        data->ac_hist[14] = ac;
    }

    /* 原厂 +0xfa8：信号强度原始值 = ac >> 3 */
    data->sig_strength = ac >> 3;

    /* 原厂 count==9：差分历史初始化为 hist[1]（少一拍的旧样本） */
    if (data->sample_count == 9) {
        data->ac_d1 = data->hist[1];
        data->ac_d2 = data->hist[1];
    }

    /* 10. 差分 + 两级 IIR 带通（原厂系数）→ 110-bin 滑动 DFT 频谱 */
    hx3918_dft_push(data, hx3918_iir_filter(data, ac));

    return 0;
}

static int hx3918_estimate_heartrate(struct hx3918_data *data)
{
	/* 原厂 get_results：alg_ram[0xc74]==2（count==225 置位）后才返回心率；
	 * 信号强度为 0 或超限不良倒计时中视为未佩戴 */
	if (data->sample_count < HX3918_WARMUP_SAMPLES ||
	    data->sig_strength == 0 || data->bad_timer > 0) {
		data->wear = 0;
		return 0;
	}
	data->wear = 1;
	return data->hr_out;
}

static void hx3918_ppg_state_reset(struct hx3918_data *data)
{
    data->sig_strength = 0;
    data->sample_count = 0;
    data->limit_cnt = 0;
    data->bad_timer = 0;
    data->last_ac = 0;
    data->last_sample = 0;
    data->hist[0] = data->hist[1] = data->hist[2] = data->hist[3] = 0;
    memset(data->ac_hist, 0, sizeof(data->ac_hist));
    hx3918_dft_reset(data);
    data->iir1_y1 = data->iir1_y2 = 0;
    data->iir2_y1 = data->iir2_y2 = 0;
    data->baseline = 0;
    data->baseline_init = false;
    data->first_read = false;
    data->wear = false;
}

/* 原厂 hx3918_spo2_ppg_init 寄存器序列（红/红外模式） */
static const struct hx3918_spo2_reg {
    u8 reg;
    u8 val;
    u8 delay_ms;
} hx3918_spo2_init_seq[] = {
    { 0x16, 0x0f, 0 },
    { 0x17, 0xff, 0 },
    { 0x18, 0x00, 0 },
    { 0x19, 0x05, 0 },
    { 0x1a, 0x00, 0 },
    { 0x1b, 0x5e, 0 },
    { 0x1c, 0x40, 0 },
    { 0x1d, 0x40, 0 },
    { 0x1e, 0x40, 0 },
    { 0x1f, 0x40, 0 },
    { 0x20, 0x9c, 0 },
    { 0x21, 0x00, 0 },
    { 0x23, 0x7f, 0 },
    { 0x24, 0x55, 0 },
    { 0x25, 0x55, 0 },
    { 0x26, 0x00, 0 },
    { 0x27, 0x00, 0 },
    { 0x28, 0x00, 0 },
    { 0x29, 0x40, 0 },
    { 0x2a, 0x04, 0 },
    { 0x2b, 0x12, 0 },
    { 0x2c, 0x00, 0 },
    { 0x2d, 0x00, 0 },
    { 0x2e, 0x00, 0 },
    { 0x2f, 0x00, 0 },
    { 0x36, 0x18, 0 },
    { 0x4e, 0x00, 0 },
    { 0x6d, 0x00, 0 },
    { 0xf0, 0x22, 0 },
    { 0xf1, 0x28, 0 },
    { 0xf2, 0x04, 0 },
    { 0xf3, 0x70, 0 },
    { 0xf4, 0x32, 0 },
    { 0xf5, 0x89, 0 },
    { 0xf6, 0x2b, 0 },
    { 0xf7, 0x85, 0 },
    { 0xf8, 0x27, 0 },
    { 0xf9, 0x00, 0 },
    { 0xfa, 0x88, 0 },
    { 0xfb, 0x40, 0 },
    { 0xf6, 0x2b, 0 },
    { 0x3d, 0x80, 0 },
    { 0x3e, 0x20, 0 },
    { 0x3c, 0x1f, 0 },
    { 0x37, 0x00, 0 },
    { 0x3b, 0x00, 0 },
    { 0x3b, 0x10, 0 },
    { 0x4d, 0x01, 5 },
    { 0x4d, 0x00, 5 }

};

static void hx3918_spo2_ppg_init(struct hx3918_data *data)
{
    int i;

    hx3918_i2c_write(data, HX3918_REG_RESET, 0x00);
    msleep(5);
    for (i = 0; i < ARRAY_SIZE(hx3918_spo2_init_seq); i++) {
        hx3918_i2c_write(data, hx3918_spo2_init_seq[i].reg,
                         hx3918_spo2_init_seq[i].val);
        if (hx3918_spo2_init_seq[i].delay_ms)
            msleep(hx3918_spo2_init_seq[i].delay_ms);
    }
}

/* 原厂血氧模式 FIFO 读取：stride=4（每组 4 个 3 字节样本），返回组数。
 * 组内 4 个原始值按 21 位有符号解析，调用方再减 260000 基线。 */
static int hx3918_spo2_fifo_groups(struct hx3918_data *data, int out[][4],
                                   int max_groups)
{
    u8 cnt = 0, save = 0;
    u8 *buf;
    int n, groups, g, i, ret;
    int vals[128];
    u8 seq[128];

    ret = hx3918_i2c_read(data, HX3918_REG_FIFO_CNT, &cnt, 1);
    if (ret)
        return 0;
    cnt &= 0x7F;
    if (cnt < 8)
        return 0;
    n = ((cnt - 4) / 4) * 4;
    if (n <= 0 || n > 128)
        return 0;

    buf = kzalloc(n * 3, GFP_KERNEL);
    if (!buf)
        return 0;

    if (!data->first_read) {
        hx3918_i2c_read(data, HX3918_REG_FIFO_DATA, buf, 3);
        data->first_read = true;
    }
    ret = hx3918_i2c_read(data, HX3918_REG_FIFO_DATA, buf, n * 3);
    if (ret) {
        kfree(buf);
        return 0;
    }
    for (i = 0; i < n; i++) {
        u8 *p = buf + i * 3;
        u32 v = p[0] | ((u32)p[1] << 8);
        if (p[2] & 0x10)
            v = (v | ((u32)(p[2] & 0x0F) << 16)) - 0x100000;
        else
            v = v | ((u32)(p[2] & 0x1F) << 16);
        vals[i] = (int)v;
        seq[i] = (p[2] >> 5) & 0x3;
    }
    kfree(buf);

    {
        static int dbg_seq;
        if (dbg_seq < 8) {
            dbg_seq++;
            pr_err("SPO2SEQ n=%d cnt=%d seq=%d%d%d%d%d%d%d%d\n", n, cnt,
                   seq[0], seq[1], seq[2], seq[3], seq[4], seq[5], seq[6], seq[7]);
        }
    }
    /* FIFO 样本带 2 位序号（0..3），按完整 0,1,2,3 分组，避免相位错位 */
    groups = 0;
    for (i = 0; i + 3 < n && groups < max_groups; ) {
        if (seq[i] == 0 && seq[i + 1] == 1 &&
            seq[i + 2] == 2 && seq[i + 3] == 3) {
            out[groups][0] = vals[i];
            out[groups][1] = vals[i + 1];
            out[groups][2] = vals[i + 2];
            out[groups][3] = vals[i + 3];
            groups++;
            i += 4;
        } else {
            i++;
        }
    }

    hx3918_i2c_read(data, HX3918_REG_FIFO_CTRL, &save, 1);
    hx3918_i2c_write(data, HX3918_REG_FIFO_CTRL, 0x00);
    msleep(5);
    hx3918_i2c_write(data, HX3918_REG_FIFO_CTRL, save);
    return groups;
}

static void hx3918_spo2_reset_ring(struct hx3918_data *data)
{
    data->spo2_ring_pos = 0;
    data->spo2_ring_cnt = 0;
    data->spo2_val = 0;
    data->spo2_r_x1000 = 0;
}

/* 统计窗口内均值/峰峰值；返回 0 表示有效 */
static int hx3918_win_stats(const s32 *buf, int n, int *avg, int *ac)
{
    s32 sum = 0, mn = S32_MAX, mx = S32_MIN;
    int i;

    if (n < 32)
        return -1;
    for (i = 0; i < n; i++) {
        sum += buf[i];
        if (buf[i] < mn) mn = buf[i];
        if (buf[i] > mx) mx = buf[i];
    }
    *avg = (int)(sum / n);
    *ac = (int)((mx - mn) / 2);
    return 0;
}

static void hx3918_spo2_process(struct hx3918_data *data, int groups_in[][4],
                                int groups)
{
    int g, n, hr;
    int avg[3], ac[3];

    for (g = 0; g < groups; g++) {
        int ch_green = groups_in[g][2] - 260000;
        int ch_red = groups_in[g][3];
        int ch_ir = groups_in[g][1];

        hx3918_ppg_push(data, ch_green);

        data->spo2_gbuf[data->spo2_ring_pos] = groups_in[g][2];
        data->spo2_rbuf[data->spo2_ring_pos] = ch_red;
        data->spo2_ibuf[data->spo2_ring_pos] = ch_ir;
        data->spo2_ring_pos = (data->spo2_ring_pos + 1) % 128;
        if (data->spo2_ring_cnt < 128)
            data->spo2_ring_cnt++;
    }

    hr = hx3918_estimate_heartrate(data);
    if (hr > 0)
        data->heartrate = hr;
    data->wear = (hr > 0) || data->wear;

    n = data->spo2_ring_cnt < 128 ? data->spo2_ring_cnt : 128;
    if (n >= 64) {
        hx3918_win_stats(data->spo2_gbuf, n, &avg[0], &ac[0]);
        hx3918_win_stats(data->spo2_ibuf, n, &avg[1], &ac[1]);
        hx3918_win_stats(data->spo2_rbuf, n, &avg[2], &ac[2]);

        /* R = (AC_red/DC_red)/(AC_ir/DC_ir)，SpO2 = 110 - 25R */
        if (avg[2] > 0 && avg[1] > 0 && ac[1] > 0) {
            long r_x1000 = (long)ac[2] * 1000 * avg[1] /
                           ((long)avg[2] * ac[1]);
            int val = 110 - (int)(25 * r_x1000 / 1000);
            if (val > 100) val = 100;
            if (val < 70) val = 70;
            data->spo2_r_x1000 = (int)r_x1000;
            data->spo2_val = val;
            data->wear = true;
        }
        if (++data->spo2_dbg_tick >= 20) {
            long q21 = (avg[2] > 0 && ac[1] > 0) ?
                (long)ac[2] * 1000 * avg[1] / ((long)avg[2] * ac[1]) : -1;
            long q20 = (avg[2] > 0 && ac[0] > 0) ?
                (long)ac[2] * 1000 * avg[0] / ((long)avg[2] * ac[0]) : -1;
            long q10 = (avg[1] > 0 && ac[0] > 0) ?
                (long)ac[1] * 1000 * avg[0] / ((long)avg[1] * ac[0]) : -1;
            data->spo2_dbg_tick = 0;
            pr_err("SPO2DBG n=%d c0=%d/%d c1=%d/%d c2=%d/%d q21=%ld q20=%ld q10=%ld rx=%d spo2=%d hr=%d\n",
                   n, avg[1], ac[1], avg[0], ac[0], avg[2], ac[2],
                   q21, q20, q10, data->spo2_r_x1000, data->spo2_val,
                   data->heartrate);
        }
    }
}

/* 原厂 tyhx_bp_age_fn 模型（exinf 默认全 0 时的分段公式）。
 * 原厂 exinf（年龄/身高/体重/性别）在 4.14 内核里没有用户态写入入口，
 * 默认清零；这里忠实复刻该输入下的 SBP/DBP 计算：
 *   sp+26 = 收缩压，sp+24 = 舒张压；结果取低 8 位。 */
static void hx3918_update_bp(struct hx3918_data *data)
{
    int hr = data->heartrate & 0xff;
    int t, sbp, dbp;

    if (hr <= 0)
        return;
    t = (hr - 0x46) * 3 / 2;
    if (hr <= 0x40) {
        if (hr <= 0x39) {
            sbp = 0x82 + t;
            dbp = hr + 0x0f;
        } else {
            sbp = 0x78 + t;
            dbp = hr + 0x05;
        }
    } else if (hr <= 0x55) {
        sbp = 0x6e + t;
        dbp = (hr % 10) + 0x44;
    } else {
        sbp = 0x5f + t;
        dbp = (hr % 10) + 0x49;
    }
    if (sbp > 0x8c)
        sbp = (hr % 10) + 0x87;
    data->sbp = sbp & 0xff;
    data->dbp = dbp & 0xff;
}

static void hx3918_work_handler(struct work_struct *work)
{
    struct hx3918_data *data = container_of(to_delayed_work(work),
                                            struct hx3918_data, work);
    int samples[HX3918_FIFO_DEPTH];
    int n, k;

    mutex_lock(&data->lock);

    if (data->spo2_en) {
        int grp[32][4];

        n = hx3918_spo2_fifo_groups(data, grp, ARRAY_SIZE(grp));
        if (n > 0) {
            hx3918_spo2_process(data, grp, n);
            input_report_rel(data->input, REL_X, data->wear ? 1 : 0);
            input_report_rel(data->input, REL_Y, data->spo2_val);
            input_report_rel(data->input, REL_Z, data->heartrate);
            input_sync(data->input);
        }
    } else if (data->heartrate_en || data->blood_en) {
        n = hx3918_fifo_read(data, samples, ARRAY_SIZE(samples));
        if (n > 0) {
            for (k = 0; k < n; k++)
                hx3918_ppg_push(data, samples[k]);

            {
                int hr = hx3918_estimate_heartrate(data);
                data->wear = hr > 0;
                if (hr > 0)
                    data->heartrate = hr;
            }

            if (data->blood_en) {
                /* 血压由心率算法结果 + 用户信息模型给出 */
                hx3918_update_bp(data);
                input_report_rel(data->input, REL_X, data->wear ? 1 : 0);
                input_report_rel(data->input, REL_Y, data->sbp);
                input_report_rel(data->input, REL_Z, data->dbp);
            } else {
                input_report_rel(data->input, REL_X, data->wear ? 1 : 0);
                input_report_rel(data->input, REL_Y, data->heartrate);
            }
            input_sync(data->input);
        }
    }

    mutex_unlock(&data->lock);

    if (data->heartrate_en || data->spo2_en || data->blood_en)
        schedule_delayed_work(&data->work, msecs_to_jiffies(HX3918_POLL_INTERVAL));
}

/* HAL 写这些开关属性时用单字节 0x00/0x01（__write_chk 1 字节），
 * 手动 echo 则是 ASCII "0"/"1"；两种格式都要接受。 */
static int hx3918_parse_switch(const char *buf, size_t count, int *val)
{
    if (count >= 1 && (buf[0] == 0 || buf[0] == 1)) {
        *val = buf[0];
        return 0;
    }
    return kstrtoint(buf, 10, val);
}

static ssize_t heartrate_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct hx3918_data *data = dev_get_drvdata(dev);
    return sprintf(buf, "%d\n", data->heartrate);
}

/* 原厂 heartrate 属性是 rw：写 1 启动测量（初始化 + 调度），写 0 停止 */
static ssize_t heartrate_store(struct device *dev, struct device_attribute *attr,
                               const char *buf, size_t count)
{
    struct hx3918_data *data = dev_get_drvdata(dev);
    int val;

    if (hx3918_parse_switch(buf, count, &val))
        return -EINVAL;

    mutex_lock(&data->lock);
    data->heartrate_en = val != 0;
    if (data->heartrate_en) {
        /* 原厂：写 heartrate=1 时初始化 HR 模式（含 LED 电流与校准初值） */
        hx3918_hrs_init(data);
        hx3918_ppg_state_reset(data);
        data->chip_mode = 0;
        data->iir_ready = true;
    } else if (!data->spo2_en && !data->blood_en) {
        /* 原厂 hx3918_ppg_off(): 关闭 PPG/LED */
        hx3918_i2c_write(data, 0x2b, 0x00);
        hx3918_i2c_write(data, 0x16, 0x00);
        hx3918_i2c_write(data, 0x01, 0x01);
    }
    mutex_unlock(&data->lock);

    if (data->heartrate_en)
        schedule_delayed_work(&data->work, msecs_to_jiffies(HX3918_POLL_INTERVAL));
    else if (!data->spo2_en && !data->blood_en)
        cancel_delayed_work_sync(&data->work);

    return count;
}
static DEVICE_ATTR_RW(heartrate);

static ssize_t blood_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct hx3918_data *data = dev_get_drvdata(dev);
    return sprintf(buf, "%d,%d\n", data->sbp, data->dbp);
}

/* 原厂 blood 属性可写：HAL VPSensor 写 1/0 开关血压测量 */
static ssize_t blood_store(struct device *dev, struct device_attribute *attr,
                           const char *buf, size_t count)
{
    struct hx3918_data *data = dev_get_drvdata(dev);
    int val;

    if (hx3918_parse_switch(buf, count, &val))
        return -EINVAL;
    mutex_lock(&data->lock);
    data->blood_en = val != 0;
    if (data->blood_en && data->chip_mode != 0) {
        hx3918_hrs_init(data);
        hx3918_ppg_state_reset(data);
        data->chip_mode = 0;
        data->iir_ready = true;
    }
    mutex_unlock(&data->lock);
    if (data->blood_en)
        schedule_delayed_work(&data->work, msecs_to_jiffies(HX3918_POLL_INTERVAL));
    else if (!data->heartrate_en && !data->spo2_en)
        cancel_delayed_work_sync(&data->work);
    return count;
}
static DEVICE_ATTR_RW(blood);

static ssize_t wear_status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct hx3918_data *data = dev_get_drvdata(dev);
    return sprintf(buf, "%d\n", data->wear ? 1 : 0);
}
static DEVICE_ATTR_RO(wear_status);

static ssize_t set_mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct hx3918_data *data = dev_get_drvdata(dev);
    return sprintf(buf, "%d\n", data->mode);
}

static ssize_t set_mode_store(struct device *dev, struct device_attribute *attr,
                              const char *buf, size_t count)
{
    struct hx3918_data *data = dev_get_drvdata(dev);
    int val;
    if (kstrtoint(buf, 10, &val))
        return -EINVAL;
    data->mode = val;
    return count;
}
static DEVICE_ATTR_RW(set_mode);

static ssize_t heartrate_enable_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct hx3918_data *data = dev_get_drvdata(dev);
    return sprintf(buf, "%d\n", data->heartrate_en ? 1 : 0);
}

static ssize_t heartrate_enable_store(struct device *dev, struct device_attribute *attr,
                                      const char *buf, size_t count)
{
    struct hx3918_data *data = dev_get_drvdata(dev);
    int val;
    if (hx3918_parse_switch(buf, count, &val))
        return -EINVAL;
    mutex_lock(&data->lock);
    data->heartrate_en = val != 0;
    if (data->heartrate_en) {
        if (data->chip_mode != 0) {
            hx3918_hrs_init(data);
            hx3918_ppg_state_reset(data);
            data->chip_mode = 0;
        }
        data->iir_ready = true;
    }
    mutex_unlock(&data->lock);
    if (data->heartrate_en)
        schedule_delayed_work(&data->work, msecs_to_jiffies(HX3918_POLL_INTERVAL));
    else if (!data->spo2_en && !data->blood_en)
        cancel_delayed_work_sync(&data->work);
    return count;
}
static DEVICE_ATTR_RW(heartrate_enable);

static ssize_t spo2_enable_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    struct hx3918_data *data = dev_get_drvdata(dev);
    return sprintf(buf, "%d\n", data->spo2_en ? 1 : 0);
}

static ssize_t spo2_enable_store(struct device *dev, struct device_attribute *attr,
                                 const char *buf, size_t count)
{
    struct hx3918_data *data = dev_get_drvdata(dev);
    int val;
    if (hx3918_parse_switch(buf, count, &val))
        return -EINVAL;
    mutex_lock(&data->lock);
    data->spo2_en = val != 0;
    if (data->spo2_en) {
        if (data->chip_mode != 1) {
            hx3918_spo2_ppg_init(data);
            hx3918_ppg_state_reset(data);
            data->chip_mode = 1;
        }
        hx3918_spo2_reset_ring(data);
    } else if (data->chip_mode == 1) {
        hx3918_hrs_init(data);
        hx3918_ppg_state_reset(data);
        data->chip_mode = 0;
    }
    mutex_unlock(&data->lock);
    if (data->spo2_en)
        schedule_delayed_work(&data->work, msecs_to_jiffies(HX3918_POLL_INTERVAL));
    else if (!data->heartrate_en && !data->blood_en)
        cancel_delayed_work_sync(&data->work);
    return count;
}
static DEVICE_ATTR_RW(spo2_enable);

static ssize_t factory_test_store(struct device *dev, struct device_attribute *attr,
                                  const char *buf, size_t count)
{
    return count;
}
static DEVICE_ATTR_WO(factory_test);

static ssize_t hx3918_test_show(struct device *dev, struct device_attribute *attr, char *buf)
{
    return sprintf(buf, "0\n");
}
static DEVICE_ATTR_RO(hx3918_test);

static struct attribute *hx3918_attrs[] = {
    &dev_attr_heartrate.attr,
    &dev_attr_blood.attr,
    &dev_attr_wear_status.attr,
    &dev_attr_set_mode.attr,
    &dev_attr_heartrate_enable.attr,
    &dev_attr_spo2_enable.attr,
    &dev_attr_factory_test.attr,
    &dev_attr_hx3918_test.attr,
    NULL,
};

static const struct attribute_group hx3918_attr_group = {
    .attrs = hx3918_attrs,
};

static int ty_heartrate_open(struct inode *inode, struct file *file)
{
    file->private_data = hx3918data;
    return 0;
}

static ssize_t ty_heartrate_read(struct file *file, char __user *buf,
                                 size_t count, loff_t *ppos)
{
    struct hx3918_data *data = file->private_data;
    char kbuf[32];
    int len;

    if (!data)
        return -ENODEV;
    len = scnprintf(kbuf, sizeof(kbuf), "%d\n", data->heartrate);
    return simple_read_from_buffer(buf, count, ppos, kbuf, len);
}

static ssize_t ty_heartrate_write(struct file *file, const char __user *buf,
                                  size_t count, loff_t *ppos)
{
    return count;
}

static int ty_heartrate_release(struct inode *inode, struct file *file)
{
    return 0;
}

static const struct file_operations ty_heartrate_fops = {
    .owner = THIS_MODULE,
    .open = ty_heartrate_open,
    .read = ty_heartrate_read,
    .write = ty_heartrate_write,
    .release = ty_heartrate_release,
};

static int hx3918_probe(struct i2c_client *client,
                        const struct i2c_device_id *id)
{
    struct hx3918_data *data;
    int ret;

    data = devm_kzalloc(&client->dev, sizeof(*data), GFP_KERNEL);
    if (!data)
        return -ENOMEM;

    data->client = client;
    mutex_init(&data->lock);

    ret = hx3918_chip_check(data);
    if (ret)
        return ret;
    pr_info("hx3918: chip check ok\n");

    hx3918data = data;

    data->input = devm_input_allocate_device(&client->dev);
    if (!data->input)
        return -ENOMEM;
    data->input->name = "hx3918";
    data->input->id.bustype = BUS_I2C;
    data->input->dev.parent = &client->dev;
    __set_bit(EV_ABS, data->input->evbit);
    input_set_abs_params(data->input, ABS_RX, INT_MIN, INT_MAX, 0, 0);
    input_set_abs_params(data->input, ABS_RY, INT_MIN, INT_MAX, 0, 0);
    input_set_abs_params(data->input, ABS_RZ, INT_MIN, INT_MAX, 0, 0);
    input_set_capability(data->input, EV_REL, REL_X);
    input_set_capability(data->input, EV_REL, REL_Y);
    input_set_capability(data->input, EV_REL, REL_Z);
    ret = input_register_device(data->input);
    if (ret)
        return ret;

    data->misc.minor = MISC_DYNAMIC_MINOR;
    data->misc.name = "ty_heartrate";
    data->misc.fops = &ty_heartrate_fops;
    data->misc.parent = &client->dev;
    ret = misc_register(&data->misc);
    if (ret) {
        dev_err(&client->dev, "misc_register failed: %d\n", ret);
        return ret;
    }

    data->cls = class_create(THIS_MODULE, "hrdrv");
    if (IS_ERR(data->cls))
        return PTR_ERR(data->cls);

    data->dev = device_create(data->cls, &client->dev, 0, data, "hx3605_heartrate");
    if (IS_ERR(data->dev))
        return PTR_ERR(data->dev);

    ret = sysfs_create_group(&data->dev->kobj, &hx3918_attr_group);
    if (ret)
        dev_err(&client->dev, "sysfs group failed: %d\n", ret);

    INIT_DELAYED_WORK(&data->work, hx3918_work_handler);

    /* HAL 的 PPGSensor 在测量时写 heartrate=1/0（见 heartrate_store），
     * probe 不初始化，避免开机后 LED 常亮 */
    data->chip_mode = -1;

    i2c_set_clientdata(client, data);
    dev_info(&client->dev, "hx3918 heartrate sensor probed\n");
    return 0;
}

static int hx3918_remove(struct i2c_client *client)
{
    struct hx3918_data *data = i2c_get_clientdata(client);

    cancel_delayed_work_sync(&data->work);
    sysfs_remove_group(&data->dev->kobj, &hx3918_attr_group);
    device_destroy(data->cls, 0);
    class_destroy(data->cls);
    misc_deregister(&data->misc);
    if (hx3918data == data)
        hx3918data = NULL;
    return 0;
}

static int hx3918_suspend(struct device *dev)
{
    struct hx3918_data *data = i2c_get_clientdata(to_i2c_client(dev));
    cancel_delayed_work_sync(&data->work);
    return 0;
}

static int hx3918_resume(struct device *dev)
{
    struct hx3918_data *data = i2c_get_clientdata(to_i2c_client(dev));
    if (data->heartrate_en || data->spo2_en)
        schedule_delayed_work(&data->work, msecs_to_jiffies(HX3918_POLL_INTERVAL));
    return 0;
}

static SIMPLE_DEV_PM_OPS(hx3918_pm_ops, hx3918_suspend, hx3918_resume);

static const struct of_device_id hx3918_of_match[] = {
    { .compatible = "tyhx,hx3918" },
    { }
};
MODULE_DEVICE_TABLE(of, hx3918_of_match);

static struct i2c_driver hx3918_driver = {
    .driver = {
        .name           = "hx3918",
        .of_match_table = hx3918_of_match,
        .pm             = &hx3918_pm_ops,
    },
    .probe      = hx3918_probe,
    .remove     = hx3918_remove,
};
module_i2c_driver(hx3918_driver);

MODULE_AUTHOR("tikva");
MODULE_DESCRIPTION("HX3918 heartrate/spo2 sensor driver");
MODULE_LICENSE("GPL v2");
