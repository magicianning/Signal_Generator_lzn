#ifndef SIGNAL_PROCESS_H
#define SIGNAL_PROCESS_H

#include <stdint.h>

/* ---- 常量定义 ---- */
#define ADC_BUF_SIZE    1024      /* 每轮采集的采样点数 */
#define ADC_MAX_VAL     4095      /* 12位ADC最大值 */
#define VREF_MV         3300      /* 参考电压 3300mV (3.3V) */
#define SAMPLE_RATE     48000     /* 采样率 Hz (TIM3: 72MHz/1500, 精确) */

/* ---- 测量结果结构体 ---- */
typedef struct
{
  uint16_t vpp_mv;     /* 峰峰值 (mV) */
  uint16_t rms_mv;     /* RMS有效值 (mV) */
  uint16_t avg_raw;    /* 直流偏置 (ADC原始值) */
  uint16_t freq_hz;    /* 频率 (Hz)，零交叉法检测 */
} SignalResult_t;

/* ---- 函数声明 ---- */

/**
 * @brief  对一帧ADC数据进行完整的信号分析
 * @param  buf      ADC采样缓冲区（1024个点）
 * @param  size     缓冲区大小
 * @param  result   输出：测量结果
 */
void Signal_Analyze(const uint16_t *buf, uint16_t size, SignalResult_t *result);

#endif /* SIGNAL_PROCESS_H */
