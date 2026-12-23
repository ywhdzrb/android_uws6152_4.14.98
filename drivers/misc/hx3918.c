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
    int hr_hist[5];   /* 最近 5 次估计值，取中值输出 */
    int hr_hist_n;

    /* PPG 样本环形缓冲：滑动窗口做峰值检测 */
    s16 ppg_buf[512];
    int ppg_head;
    int ppg_count;
    unsigned long last_peak_jiffies;
    int last_interval_ms;

    /* 原厂算法状态（tyhx_hrs_alg 逆向）：
     * 预热 400 样本（25Hz 约 16 秒）后才判定心率有效性 */
    unsigned int sample_count;
    int hr_state;   /* 0 未开始，1 结果有效，2 结果无效 */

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

/* PPG 峰值检测心率估计：
 * - 样本进环形缓冲（512 点，25Hz 约 20 秒）
 * - 滑动窗口内去直流后找局部峰（相邻差分由负转正）
 * - 峰值间隔 300ms~2000ms 视为有效心跳，取最近 4 个间隔中值
 * 原厂 tyhx 算法库（27KB 单函数）未逐指令移植，这里是行为级替代。
 */
#define HX3918_WIN 512
#define HX3918_WARMUP_SAMPLES 400  /* 原厂状态机：count >= 400 才判定 */

/* 两级级联 IIR 带通，系数取自原厂 tyhx_hrs_alg（0x85f70d8 与 0x85f71d0 段） */
static int hx3918_iir_filter(struct hx3918_data *data, int ac)
{
    int y1 = ac - ((-109 * data->iir1_y1 + 51 * data->iir1_y2) >> 6);
    int y2;

    data->iir1_y2 = data->iir1_y1;
    data->iir1_y1 = y1;

    y2 = y1 - ((-83 * data->iir2_y1 + 42 * data->iir2_y2) >> 6);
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

    /* 10. 两级 IIR 带通（原厂系数）→ 512 点环形缓冲 */
    data->ppg_buf[data->ppg_head] = (s16)hx3918_iir_filter(data, ac);
    data->ppg_head = (data->ppg_head + 1) % ARRAY_SIZE(data->ppg_buf);
    if (data->ppg_count < ARRAY_SIZE(data->ppg_buf))
        data->ppg_count++;

    return 0;
}

static int hx3918_estimate_heartrate(struct hx3918_data *data)
{
    int i, n = min(data->ppg_count, HX3918_WIN);
    int base = 0;
    int pos_x4[64], np = 0;
    int peak_amp[64];
    int start = (data->ppg_head - n + ARRAY_SIZE(data->ppg_buf)) % ARRAY_SIZE(data->ppg_buf);
    /* 原厂结果状态机（tyhx-algorithm.md §2.14）：
     * 预热 400 样本（16 秒）；信号强度 0 或 超限不良倒计时中 → 无效 */
    if (data->sample_count < HX3918_WARMUP_SAMPLES ||
        data->sig_strength == 0 || data->bad_timer > 0) {
        data->wear = 0;
        data->hr_state = 0;
        data->hr_hist_n = 0;
        return 0;
    }
    data->wear = 1;

    if (n < HX3918_WIN)
        return 0;

    for (i = 0; i < n; i++)
        base += data->ppg_buf[(start + i) % ARRAY_SIZE(data->ppg_buf)];
    base /= n;

    /* 窗内平均绝对偏差作为噪声/幅度基准 */
    {
        int mad = 0;
        for (i = 0; i < n; i++) {
            int v = data->ppg_buf[(start + i) % ARRAY_SIZE(data->ppg_buf)] - base;
            mad += v < 0 ? -v : v;
        }
        mad /= n;

        /* 峰值检测 + 抛物线插值（原厂 6 点窗口拐点检测的等价实现），
         * 峰值位置放大 4 倍存放，消除 25Hz 采样的整数量化误差；
         * 只接受明显高于窗内平均幅度的峰，避免噪声误报 */
        for (i = 1; i < n - 1 && np < ARRAY_SIZE(pos_x4); i++) {
            int v0 = data->ppg_buf[(start + i - 1) % ARRAY_SIZE(data->ppg_buf)] - base;
            int v1 = data->ppg_buf[(start + i) % ARRAY_SIZE(data->ppg_buf)] - base;
            int v2 = data->ppg_buf[(start + i + 1) % ARRAY_SIZE(data->ppg_buf)] - base;
            int denom, delta4;

            /* 原厂 6 点窗口拐点检测的 ±3 容差条件 */
            if (!(v1 > v0 && v1 >= v2 && v1 > mad / 2 &&
                  (v1 - v0) >= 3 && (v1 - v2) >= 3))
                continue;
            denom = v0 - 2 * v1 + v2;
            delta4 = denom ? (2 * (v0 - v2)) / denom : 0;
            peak_amp[np] = v1;
            pos_x4[np++] = i * 4 + delta4;
        }
    }

    /* 峰高显著性：滤掉幅度不到峰值中位数一半的峰（重搏波/噪声峰），
     * 否则每拍会被数成两次（bpm 翻倍） */
    if (np >= 3) {
        int amps[64], k, j, meda;
        for (i = 0; i < np; i++)
            amps[i] = peak_amp[i];
        for (i = 1; i < np; i++) {
            int key = amps[i];
            j = i - 1;
            while (j >= 0 && amps[j] > key) {
                amps[j + 1] = amps[j];
                j--;
            }
            amps[j + 1] = key;
        }
        meda = amps[np / 2];
        k = 0;
        for (i = 0; i < np; i++) {
            if (peak_amp[i] * 2 >= meda) {
                pos_x4[k] = pos_x4[i];
                peak_amp[k] = peak_amp[i];
                k++;
            }
        }
        np = k;
    }

    if (np < 3) {
        data->hr_state = 2;
        return 0;
    }

    {
        int gaps[64], sorted[64], ng = 0;
        int med, sum = 0, cnt = 0;

        for (i = 1; i < np; i++) {
            int g = pos_x4[i] - pos_x4[i - 1];
            if (g >= 24 && g <= 200)  /* 6~50 样本，30~250 bpm */
                gaps[ng++] = g;
        }
        if (ng < 3) {
            data->hr_state = 2;
            return 0;
        }

        /* 取间隔中值，剔除偏离中值超过 25% 的间隔后再求平均 */
        for (i = 0; i < ng; i++)
            sorted[i] = gaps[i];
        for (i = 1; i < ng; i++) {
            int key = sorted[i], j = i - 1;
            while (j >= 0 && sorted[j] > key) {
                sorted[j + 1] = sorted[j];
                j--;
            }
            sorted[j + 1] = key;
        }
        med = sorted[ng / 2];
        for (i = 0; i < ng; i++) {
            if (gaps[i] * 5 >= med * 4 && gaps[i] * 5 <= med * 6)
                cnt++;
        }
        /* 间隔一致性：至少 3 个且过半的间隔落在中值 ±20% 内，否则视为噪声 */
        if (cnt < 3 || cnt * 2 < ng) {
            data->hr_state = 2;
            return 0;
        }

        {
            /* 直接用间隔中值换算 bpm，比平均值更抗异常值 */
            int bpm = 25 * 60 * 4 / med;
            int h[5], k, jj;

            if (bpm < 45) bpm = 45;
            if (bpm > 180) bpm = 180;

            /* 5 点中值平滑输出 */
            if (data->hr_hist_n < 5) {
                data->hr_hist[data->hr_hist_n++] = bpm;
            } else {
                for (k = 1; k < 5; k++)
                    data->hr_hist[k - 1] = data->hr_hist[k];
                data->hr_hist[4] = bpm;
            }
            for (k = 0; k < data->hr_hist_n; k++)
                h[k] = data->hr_hist[k];
            for (k = 1; k < data->hr_hist_n; k++) {
                int key = h[k];
                jj = k - 1;
                while (jj >= 0 && h[jj] > key) {
                    h[jj + 1] = h[jj];
                    jj--;
                }
                h[jj + 1] = key;
            }
            bpm = h[data->hr_hist_n / 2];

            data->hr_state = 1;
            return bpm;
        }
    }
}

static void hx3918_ppg_state_reset(struct hx3918_data *data)
{
    data->ppg_head = 0;
    data->ppg_count = 0;
    data->sig_strength = 0;
    data->sample_count = 0;
    data->hr_state = 0;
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
