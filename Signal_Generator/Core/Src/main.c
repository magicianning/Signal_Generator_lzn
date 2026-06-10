/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <math.h>
#include "oled.h"
#include "signal_process.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint16_t key_count = 0;     /* 按键计数 */
uint8_t  key_pressed = 0;   /* 按键状态：1=正在按下（用于防抖+防重复） */

/* UI 状态机
 *   UI_SPLASH  : 开场动画
 *   UI_MEASURE : 测量主界面（汉字标签 + 实时数据）
 *   UI_ADJUST  : 调节页面（K1 切调频/调幅, K2 加 K3 减）
 *
 * K1 状态循环:
 *   SPLASH ─K1→ MEASURE ─K1→ ADJUST(默认调频)
 *          ─K1→ ADJUST(调幅) ─K1→ SPLASH
 * K2/K3 仅在 UI_ADJUST 状态下响应; 其他状态完全忽略.
 */
typedef enum {
    UI_SPLASH = 0,
    UI_MEASURE,
    UI_ADJUST,
} UI_State_t;
static UI_State_t ui_state = UI_SPLASH;

/* ADC DMA 双通道交错缓冲区
 *   偶数下标 (0,2,4,...) = rank1 = PB0 (直流电压)
 *   奇数下标 (1,3,5,...) = rank2 = PA1 (交流测量)
 *   1024 个采样点 × 2 通道 = 2048
 */
#define ADC_DUAL_BUF_SIZE  (ADC_BUF_SIZE * 2)
static uint16_t adc_dma_buf[ADC_DUAL_BUF_SIZE];   /* DMA 直接写入 */
static uint16_t pa1_buf[ADC_BUF_SIZE];            /* 分离出的 PA1 数据 */
volatile uint8_t frame_ready = 0;                  /* 一帧采样完成标志 */

/* SPWM 正弦查表
 *   PWM 载波恒定 72kHz (PSC=0, ARR=999), 输出频率 = 72kHz / 表点数 N
 *   1000Hz → N=72,  100Hz → N=720,  700Hz → N=103 (实测 699.03Hz)
 *   DMA 在每个 PWM 周期把 sine_table[i] 写入 TIM1->CCR1
 *   切频率时停 DMA → 改 N → 重生成表 → 重启 DMA
 */
#define PWM_ARR             999
#define SINE_TABLE_MAX_LEN  720          /* 最大点数 (100Hz 时) */
#define PWM_CENTER          500          /* (ARR+1)/2 */
#define PWM_AMPL_MAX        475          /* 上限: 留 5% 占空比死区余量 */

/* 当前振幅，运行时可改（模块④幅值数控用）
 * 新板第三次标定（满档实测 10.40V → 整体 ×0.9615 缩到 10.0V）：
 *   - 基础线性段斜率 0.02613 V/unit（旧8V档基准, 仍适用）
 *   - 满档 392 → 377（新满档值, 1000Hz下输出≈10.0V）
 *   - 整张 ampl_table 同步缩放
 *   475 → 满幅上限，留 5% 占空比死区余量
 */
static volatile uint16_t pwm_ampl = 377;
static uint16_t sine_table[SINE_TABLE_MAX_LEN];
volatile uint16_t sine_table_len = 72;   /* 当前点数, 默认 1000Hz */

/* 模块④ 幅值数控 (优于：0.5V 步进, 19 档, 范围 1.0~10.0V)
 *   ampl_level 1~19 对应输出 1.0V, 1.5V, 2.0V ... 10.0V Vpp
 *   电压公式: Vpp = (ampl_level + 1) / 2.0
 *   起步 1V (跳过 0.5V 那档, 避开 SPWM 死区毛刺)
 *   K2 (PA2) 加 0.5V, K3 (PA3) 减 0.5V
 */
/* 新板第三次标定（满档实测 10.40V → 整张 ×0.9615 缩放到 10.0V）：
 *   第 1 次标定：1V→38, 满档→392, 实测 1000Hz 满档 10.40V (偏大 4%, 但 PA1 直测无调理, 削顶不准)
 *   第 2 次标定：满档→377, PA1 Vpp=2.8V (运放饱和压顶, 假值)
 *   第 3 次标定：满档→337, 退出饱和, 调理电路 OLED 显示 8.6V (真实线性区)
 *   第 4 次标定：满档→392, 整表 ×1.163, 在线性区按真实 8.6V→10V 反推
 *               （回到第 1 次 392，但这次是用调理电路真实测量, 不再有削顶 / 压顶）  */
static const uint16_t ampl_table[19] = {
   38,  57,  77,  95, 115, 134, 152, 171, 191,
  209, 229, 248, 268, 286, 305, 326, 348, 370, 392
};
volatile uint8_t ampl_level = 19;     /* 上电默认 10.0V (满幅) */
uint8_t key2_pressed = 0;
uint8_t key3_pressed = 0;

/* 模块④ 频率数控 (100~1000Hz, 100Hz 步进, 10 档)
 *   freq_table 是 sine_table 点数 N, 输出频率 = 72kHz / N
 *   freq_label 是显示用的"标称频率", 700Hz 实际输出 699Hz
 */
static const uint16_t freq_table[10] = {
  720, 360, 240, 180, 144, 120, 103,  90,  80,  72
};
static const uint16_t freq_label[10] = {
  100, 200, 300, 400, 500, 600, 700, 800, 900, 1000
};
volatile uint8_t freq_level = 10;     /* 上电默认 1000Hz (索引 9, freq_table[9]=72) */

/* 频率补偿系数 (× 1000 取整, 避免浮点)
 *   RC 滤波器 fc=1.59kHz, 二阶 |H(f)|=1/(1+(f/fc)²)
 *   补偿值 = |H(1000Hz)| / |H(f)| (1000Hz 是标定基准点)
 *   按 1000Hz 标定的 ampl_table 在其他频率下要乘这个系数才能输出相同 Vpp
 *   实测有偏差时改这个表 (整数 1000 = 系数 1.0)
 *
 * 第三次修正（基于 ampl_table[18]=377, 10V 档示波器实测 100~800Hz）:
 *   反推 K(f)=|H(f)|/|H(1000)|, 新 comp = 1000/K
 *   100Hz: 9.08V (示波器实测, 非饱和) → K=1.85, comp=540
 *   200Hz: 11.84V (饱和顶) → 数据可能不准, 保留 K=2.30 反推
 *   300~500Hz: 11.36/10.88/10.56V (部分饱和)
 *   600/700/800Hz: 9.72/9.68/9.76V (上一轮修过头, 现回调)
 *   900Hz: 未测, 保持
 *   1000Hz: 基准
 *   ⚠ 200~500Hz 数据来自饱和区, 比例修正不一定精确, 需再测一轮
 *   ⚠ 100Hz<200Hz 看似反单调, 因 100Hz 未饱和+运放低频响应所致
 */
static const uint16_t freq_compensation[10] = {
  540, 435, 479, 534, 593, 657, 742, 835, 899, 1000
};

/* 调节模式: K1 在测量态短按切换 */
typedef enum {
  MODE_AMPL = 0,
  MODE_FREQ
} Adj_Mode_t;
volatile Adj_Mode_t adj_mode = MODE_AMPL;

/* 按当前 pwm_ampl 和 sine_table_len 重新生成正弦表
 * DMA Circular 模式下表内容更新会被自动循环搬运
 */
static void Update_Sine_Table(void)
{
  uint16_t a = pwm_ampl;
  if (a > PWM_AMPL_MAX) a = PWM_AMPL_MAX;
  for (uint16_t i = 0; i < sine_table_len; i++)
  {
    float angle = 2.0f * 3.14159265f * i / sine_table_len;
    sine_table[i] = (uint16_t)(PWM_CENTER + a * sinf(angle));
  }
}

/* 按当前 ampl_level 和 freq_level 计算补偿后的 pwm_ampl
 * 用整数避免浮点: pwm_ampl = ampl_table[ampl_level-1] * compensation / 1000
 * 调用时机: 改幅值时、改频率时
 */
static void Apply_Amplitude(void)
{
  uint32_t base = ampl_table[ampl_level - 1];
  uint32_t comp = freq_compensation[freq_level - 1];
  uint16_t result = (uint16_t)((base * comp) / 1000);
  if (result > PWM_AMPL_MAX) result = PWM_AMPL_MAX;
  pwm_ampl = result;
  Update_Sine_Table();
}

/* 切换输出频率: 停 DMA -> 改长度 -> 重生成表 (含频率补偿) -> 重启 DMA
 * 切换瞬间会有短暂咔嗒声 (PWM 停止时输出锁定到 0%), 可接受
 */
static void Update_Frequency(void)
{
  HAL_TIM_PWM_Stop_DMA(&htim1, TIM_CHANNEL_1);
  sine_table_len = freq_table[freq_level - 1];
  Apply_Amplitude();   /* 按新频率补偿后的 pwm_ampl 重新生成表 */
  HAL_TIM_PWM_Start_DMA(&htim1, TIM_CHANNEL_1,
                        (uint32_t *)sine_table, sine_table_len);
}
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Show_Splash(void);
static void Show_Measure_Layout(void);
static void Show_Adjust_Layout(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 重定向 printf 到 USART1，使 printf 输出从 PA9 发出
 * 使用前确保：Keil Options → Target → Use MicroLIB 已勾选
 */
int fputc(int ch, FILE *f)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  OLED_Init();
  Show_Splash();          /* 开场动画：南开大学 + 三人姓名 + 作品名 */

  /* F103 系列 ADC 上电后必须先做一次自校准，否则读数会严重偏差 */
  HAL_ADCEx_Calibration_Start(&hadc1);

  /* SPWM 输出 1kHz 正弦：PWM 载波 72kHz，DMA Circular 自动循环搬运正弦表
   *   sine_table 共 72 点，每个 PWM 周期取一点写 CCR1
   *   72 点 × 13.9μs = 1ms = 1kHz 正弦周期
   *   PA8 输出端经 RC 一阶低通滤波后得到 1kHz 正弦
   */
  Apply_Amplitude();                /* 按 ampl_level + freq_level 计算 pwm_ampl + 生成表 */
  HAL_TIM_PWM_Start_DMA(&htim1, TIM_CHANNEL_1,
                        (uint32_t *)sine_table, sine_table_len);

  /* 启动 ADC + DMA：Circular 模式持续采样，TIM3 触发 48kHz */
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_dma_buf, ADC_DUAL_BUF_SIZE);

  /* 启动 TIM3，TRGO 信号触发 ADC 采样开始 */
  HAL_TIM_Base_Start(&htim3);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
   while (1)
    {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

      /* ---------- K1 (PA0): 4 状态循环切换 ---------- */
      /* PA0 不按时为高（内部上拉），按下接 GND 变低
       * SPLASH → MEASURE → ADJUST(调频) → ADJUST(调幅) → SPLASH ...
       */
      if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET)
      {
        if (!key_pressed)
        {
          HAL_Delay(20);    /* 消抖 */
          if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_RESET)
          {
            key_pressed = 1;
            key_count++;    /* 累计按键次数 */

            if (ui_state == UI_SPLASH)
            {
              /* SPLASH → MEASURE */
              ui_state = UI_MEASURE;
              Show_Measure_Layout();
            }
            else if (ui_state == UI_MEASURE)
            {
              /* MEASURE → ADJUST(调频), 进入调节页默认调频 */
              ui_state = UI_ADJUST;
              adj_mode = MODE_FREQ;
              Show_Adjust_Layout();
              printf("UI=ADJUST MODE=FREQ\r\n");
            }
            else  /* UI_ADJUST */
            {
              if (adj_mode == MODE_FREQ)
              {
                /* ADJUST(调频) → ADJUST(调幅), 留在调节页, 仅切箭头 */
                adj_mode = MODE_AMPL;
                Show_Adjust_Layout();
                printf("UI=ADJUST MODE=AMPL\r\n");
              }
              else  /* MODE_AMPL */
              {
                /* ADJUST(调幅) → SPLASH, 完成一轮循环 */
                ui_state = UI_SPLASH;
                Show_Splash();
                printf("UI=SPLASH\r\n");
              }
            }
          }
        }
      }
      else
      {
        key_pressed = 0;    /* 按键释放，允许下一次触发 */
      }

      /* ---------- K2 (PA2) 加: 仅 UI_ADJUST 响应 ---------- */
      if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_RESET)
      {
        if (!key2_pressed)
        {
          HAL_Delay(20);
          if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_2) == GPIO_PIN_RESET)
          {
            key2_pressed = 1;
            if (ui_state == UI_ADJUST)
            {
              key_count++;            /* 仅在调节页计数 */
              if (adj_mode == MODE_AMPL)
              {
                if (ampl_level < 19)
                {
                  ampl_level++;
                  Apply_Amplitude();
                  printf("AMPL=%u.%uV (pwm_ampl=%u)\r\n",
                         (ampl_level + 1) / 2,
                         ((ampl_level + 1) & 1) * 5,
                         pwm_ampl);
                }
              }
              else  /* MODE_FREQ */
              {
                if (freq_level < 10)
                {
                  freq_level++;
                  Update_Frequency();
                  printf("FREQ=%uHz (N=%u)\r\n",
                         freq_label[freq_level - 1], sine_table_len);
                }
              }
              Show_Adjust_Layout();   /* 刷新当前值显示 */
            }
            /* UI_SPLASH / UI_MEASURE 时按 K2 完全无效 */
          }
        }
      }
      else { key2_pressed = 0; }

      /* ---------- K3 (PA3) 减: 仅 UI_ADJUST 响应 ---------- */
      if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3) == GPIO_PIN_RESET)
      {
        if (!key3_pressed)
        {
          HAL_Delay(20);
          if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_3) == GPIO_PIN_RESET)
          {
            key3_pressed = 1;
            if (ui_state == UI_ADJUST)
            {
              key_count++;
              if (adj_mode == MODE_AMPL)
              {
                if (ampl_level > 1)
                {
                  ampl_level--;
                  Apply_Amplitude();
                  printf("AMPL=%u.%uV (pwm_ampl=%u)\r\n",
                         (ampl_level + 1) / 2,
                         ((ampl_level + 1) & 1) * 5,
                         pwm_ampl);
                }
              }
              else  /* MODE_FREQ */
              {
                if (freq_level > 1)
                {
                  freq_level--;
                  Update_Frequency();
                  printf("FREQ=%uHz (N=%u)\r\n",
                         freq_label[freq_level - 1], sine_table_len);
                }
              }
              Show_Adjust_Layout();
            }
          }
        }
      }
      else { key3_pressed = 0; }

      /* ---------- DMA 一帧采样完成时处理测量结果 ---------- */
      if (frame_ready)
      {
        frame_ready = 0;

        /* 分离双通道交错数据：偶下标 PB0(直流求和)，奇下标 PA1(交流) */
        uint32_t pb0_sum = 0;
        for (uint16_t i = 0; i < ADC_BUF_SIZE; i++)
        {
          pb0_sum   += adc_dma_buf[i * 2];
          pa1_buf[i] = adc_dma_buf[i * 2 + 1];
        }

        /* PA1 交流测量始终算（串口要发） */
        uint16_t pb0_avg = (uint16_t)(pb0_sum / ADC_BUF_SIZE);
        float dc_v = pb0_avg * 3.3f / 4095.0f;

        SignalResult_t result;
        Signal_Analyze(pa1_buf, ADC_BUF_SIZE, &result);

        /* === 异常值过滤 + IIR 平滑（修复"10V 档锁死"bug 后版本） ===
           ① 首帧 / 向上跳变 → 立即接受
              (避免上电时第一帧信号未稳, vpp_filt 锁在小值再也跳不上来)
           ② 向下不超过 50% → IIR 平滑  y = 0.75y + 0.25x
           ③ 向下超过 50%   → 首次丢弃, 连续 2 帧再接受
              (吸收偶发"跳到 0.几V"尖峰, 同时保留切档时 1 帧跟随能力) */
        static uint16_t vpp_filt = 0;
        static uint16_t rms_filt = 0;
        static uint8_t  vpp_drop_pending = 0;
        if (vpp_filt == 0 || result.vpp_mv >= vpp_filt) {
          vpp_filt = result.vpp_mv;
          rms_filt = result.rms_mv;
          vpp_drop_pending = 0;
        } else if (result.vpp_mv > vpp_filt/2) {
          vpp_filt = (uint16_t)(((uint32_t)vpp_filt * 3 + result.vpp_mv) / 4);
          rms_filt = (uint16_t)(((uint32_t)rms_filt * 3 + result.rms_mv) / 4);
          vpp_drop_pending = 0;
        } else if (vpp_drop_pending) {
          /* 连续 2 帧大幅下降 → 真实切档 */
          vpp_filt = result.vpp_mv;
          rms_filt = result.rms_mv;
          vpp_drop_pending = 0;
        } else {
          /* 首次大幅下降 → 暂存等下一帧再判 */
          vpp_drop_pending = 1;
        }

        /* 仅测量态更新 OLED，避免覆盖开场动画 */
        /* 调理电路 0.25× 分压 + 1.65V 偏置：PA1 = 0.25*Vin + 1.65V
           真实 Vpp = PA1 测得 Vpp × 4 (无偏移补偿, 之前的 +0.1V 是 OLED 显示
                                       位数不够误判, 实际无固定偏差) */
        if (ui_state == UI_MEASURE)
        {
          OLED_ShowFloat(40, 0, dc_v, 1, 2);
          float vpp_v = vpp_filt * 4.0f / 1000.0f;
          OLED_ShowFloat(40, 1, vpp_v, 2, 2);   /* 整数 2 位 + 小数 2 位 = 99.99V 上限 */
          OLED_ShowNum(40, 2, result.freq_hz, 5);
        }

        /* ---- 串口输出（pc_monitor.py 协议，无论哪个UI状态都发） ---- */
        printf("Vpp=%lumV RMS=%lumV Freq=%uHz\r\n",
               (uint32_t)vpp_filt * 4,
               (uint32_t)rms_filt * 4,
               result.freq_hz);
        printf("#B\r\n");
        HAL_UART_Transmit(&huart1, (uint8_t *)pa1_buf,
                          ADC_BUF_SIZE * sizeof(uint16_t), HAL_MAX_DELAY);
      }

      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
      HAL_Delay(50);    /* 按键扫描节奏 */
    }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/**
 * @brief  ADC DMA 全满回调
 *   每填满一帧 (2048 半字 = ~21.3ms @ 48kHz) 触发一次
 *   只设标志，重活留给主循环（避免长时间占中断）
 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC1)
  {
    frame_ready = 1;
  }
}

/**
 * @brief  开场动画
 *   行0:           南开大学            (4字, x=32起居中)
 *   行1:          信号发生器           (5字, x=24起居中)
 *   行2:        李子宁  马睿杰          (3+2空+3, x=8 起)
 *   行3:           侯佳圻              (3字, x=40起居中)
 */
static void Show_Splash(void)
{
  OLED_Clear();

  /* 行0: 南开大学 (居中：(128-64)/2=32) */
  OLED_ShowChinese(32, 0, OLED_CN_NAN);
  OLED_ShowChinese(48, 0, OLED_CN_KAI);
  OLED_ShowChinese(64, 0, OLED_CN_DA);
  OLED_ShowChinese(80, 0, OLED_CN_XUE);

  /* 行1: 信号发生器 (居中：(128-80)/2=24) */
  OLED_ShowChinese(24, 1, OLED_CN_XIN);
  OLED_ShowChinese(40, 1, OLED_CN_HAO);
  OLED_ShowChinese(56, 1, OLED_CN_FA);
  OLED_ShowChinese(72, 1, OLED_CN_SHENG);
  OLED_ShowChinese(88, 1, OLED_CN_QI2);

  /* 行2: 李子宁 马睿杰 (3字+空+3字 = 6×16+16=112，x=8 起居中) */
  OLED_ShowChinese(8,   2, OLED_CN_LI);
  OLED_ShowChinese(24,  2, OLED_CN_ZI);
  OLED_ShowChinese(40,  2, OLED_CN_NING);
  /* x=56~71 留空 */
  OLED_ShowChinese(72,  2, OLED_CN_MA);
  OLED_ShowChinese(88,  2, OLED_CN_RUI);
  OLED_ShowChinese(104, 2, OLED_CN_JIE);

  /* 行3: 侯佳圻 (居中：(128-48)/2=40) */
  OLED_ShowChinese(40, 3, OLED_CN_HOU);
  OLED_ShowChinese(56, 3, OLED_CN_JIA);
  OLED_ShowChinese(72, 3, OLED_CN_QI);
}

/**
 * @brief  测量主界面布局
 *   行0: [直][流]    X.XXV       (PB0 直流电压)
 *   行1: [峰][值]    X.XXV       (PA1 Vpp 峰峰值)
 *   行2: [频][率]    XXXXX        (PA1 频率, Hz 省略)
 *   行3: [按][键]    XXXX         (按键计数)
 */
static void Show_Measure_Layout(void)
{
  OLED_Clear();

  OLED_ShowChinese(0,  0, OLED_CN_ZHI);
  OLED_ShowChinese(16, 0, OLED_CN_LIU);
  OLED_ShowChar(72, 0, 'V');

  OLED_ShowChinese(0,  1, OLED_CN_FENG);
  OLED_ShowChinese(16, 1, OLED_CN_VAL);
  OLED_ShowChar(80, 1, 'V');     /* 整数 2 位后, V 从 72 挪到 80 让位 */

  OLED_ShowChinese(0,  2, OLED_CN_PIN);
  OLED_ShowChinese(16, 2, OLED_CN_LV);
  OLED_ShowChar(80, 2, 'H');                /* 频率单位 Hz 固定显示 */
  OLED_ShowChar(88, 2, 'z');

  OLED_ShowChinese(0,  3, OLED_CN_AN);
  OLED_ShowChinese(16, 3, OLED_CN_JIAN);
  OLED_ShowNum(40, 3, key_count, 4);
}

/**
 * @brief  调节页面布局
 *   行 1:  > [峰][值]   XX.XV       (当前 ampl_level 对应的 Vpp)
 *   行 2:  > [频][率]  XXXXHz       (当前 freq_level 对应的频率)
 *   '>' 箭头根据 adj_mode 标记当前调节项, 另一行行首为空格
 *   K2/K3 改值后会再次调用本函数刷新数值与箭头
 */
static void Show_Adjust_Layout(void)
{
  OLED_Clear();

  /* 行 1: 峰值 (Vpp) */
  OLED_ShowChar(0, 1, (adj_mode == MODE_AMPL) ? '>' : ' ');
  OLED_ShowChinese(8,  1, OLED_CN_FENG);
  OLED_ShowChinese(24, 1, OLED_CN_VAL);
  /* Vpp = (ampl_level + 1) * 0.5, 范围 1.0~10.0V */
  float vpp = (ampl_level + 1) * 0.5f;
  OLED_ShowFloat(48, 1, vpp, 2, 1);   /* 例: "10.0" 占 32 像素 */
  OLED_ShowChar(80, 1, 'V');

  /* 行 2: 频率 */
  OLED_ShowChar(0, 2, (adj_mode == MODE_FREQ) ? '>' : ' ');
  OLED_ShowChinese(8,  2, OLED_CN_PIN);
  OLED_ShowChinese(24, 2, OLED_CN_LV);
  OLED_ShowNum(48, 2, freq_label[freq_level - 1], 4);   /* "1000" */
  OLED_ShowChar(80, 2, 'H');
  OLED_ShowChar(88, 2, 'z');
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
