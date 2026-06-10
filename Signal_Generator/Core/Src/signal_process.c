#include "signal_process.h"
#include <math.h>

/* ========== 信号处理：Vpp + RMS + 频率（带滞环零交叉检测） ========== */

/**
 * @brief  计算峰峰值和平均值
 */
static void calc_vpp(const uint16_t *buf, uint16_t size,
                     uint16_t *vpp_mv, uint16_t *avg_raw)
{
    uint16_t vmin = ADC_MAX_VAL;
    uint16_t vmax = 0;
    uint32_t sum  = 0;

    for (uint16_t i = 0; i < size; i++)
    {
        if (buf[i] < vmin) vmin = buf[i];
        if (buf[i] > vmax) vmax = buf[i];
        sum += buf[i];
    }

    *avg_raw = (uint16_t)(sum / size);
    *vpp_mv  = (uint16_t)((uint32_t)(vmax - vmin) * VREF_MV / ADC_MAX_VAL);
}

/**
 * @brief  计算 RMS 有效值（交流分量）
 */
static uint16_t calc_rms(const uint16_t *buf, uint16_t size, uint16_t avg)
{
    uint32_t sq_sum = 0;

    for (uint16_t i = 0; i < size; i++)
    {
        int16_t ac = (int16_t)buf[i] - (int16_t)avg;
        sq_sum += (uint32_t)(ac * ac);
    }

    float rms_raw = sqrtf((float)sq_sum / size);
    return (uint16_t)(rms_raw * VREF_MV / ADC_MAX_VAL);
}

/**
 * @brief  带滞环的零交叉频率检测（定时器精确采样法）
 *
 * 原理：
 *   1. 根据信号的 Vpp 动态计算滞环门限（Vpp 的 10%）
 *   2. 信号 > avg + hyst → "高"状态
 *      信号 < avg - hyst → "低"状态
 *      两者之间 → 保持原状态（不触发零交叉）
 *   3. 状态从"低"变为"高"时 = 一次上升沿零交叉
 *   4. 用首尾跨度法计算频率：freq = (N-1) × SR / (last - first)
 *
 * 滞环的作用：
 *   噪声在 avg 附近抖动时不会反复触发零交叉
 *   只有信号真正穿过 avg ± hyst 才算一次有效穿越
 */
static uint16_t calc_freq(const uint16_t *buf, uint16_t size, uint16_t avg)
{
    /* 1. 先算 Vpp（ADC 原始值），用于动态滞环 */
    uint16_t vmin = ADC_MAX_VAL, vmax = 0;
    for (uint16_t i = 0; i < size; i++)
    {
        if (buf[i] < vmin) vmin = buf[i];
        if (buf[i] > vmax) vmax = buf[i];
    }
    uint16_t vpp_raw = vmax - vmin;

    /* 信号太弱（Vpp < 100 ADC值 ≈ 80mV），不做频率检测 */
    if (vpp_raw < 100) return 0;

    /* 2. 动态滞环 = Vpp 的 10%，最小 20 ADC值 */
    uint16_t hyst = vpp_raw / 10;
    if (hyst < 20) hyst = 20;

    /* 3. 带滞环的零交叉检测 */
    uint16_t first = 0, last = 0;
    uint16_t crossings = 0;
    uint8_t state = (buf[0] > avg) ? 1 : 0;  /* 0=低, 1=高 */

    for (uint16_t i = 1; i < size; i++)
    {
        if (state == 0 && buf[i] > avg + hyst)
        {
            /* 从低到高：上升沿零交叉 */
            state = 1;
            if (crossings == 0)
                first = i;
            last = i;
            crossings++;
        }
        else if (state == 1 && buf[i] < avg - hyst)
        {
            /* 从高到低：只更新状态，不计数 */
            state = 0;
        }
    }

    /* 至少 2 次上升沿零交叉才能算出周期 */
    if (crossings < 2) return 0;

    /* 4. 首尾跨度法：freq = (N-1) × SR / (last - first) */
    float avg_period = (float)(last - first) / (float)(crossings - 1);
    if (avg_period < 1.0f) return 0;

    return (uint16_t)(SAMPLE_RATE / avg_period);
}

/* ========== 对外接口 ========== */

void Signal_Analyze(const uint16_t *buf, uint16_t size, SignalResult_t *result)
{
    calc_vpp(buf, size, &result->vpp_mv, &result->avg_raw);
    result->rms_mv = calc_rms(buf, size, result->avg_raw);
    result->freq_hz = calc_freq(buf, size, result->avg_raw);
}
