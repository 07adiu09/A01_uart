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
#include "usart.h"
#include "gpio.h"
#include "tim.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define FRAME_HEAD   0xAAu                    /* 帧头：一帧的开头必须是 AA */
#define FRAME_DLEN   6u                       /* 数据域长度：固定 6 个字节 */
#define FRAME_TOTAL  (2u + FRAME_DLEN + 1u)   /* 整帧 = 头1 + 长度1 + 数据6 + 校验1 = 9 */

typedef enum {                                /* "4 张牌子"的编号，只能是 0/1/2/3 */
  ST_HEAD = 0,   /* waiting for 0xAA */       /* 第0格：等帧头 */
  ST_LEN,        /* waiting for length  */    /* 第1格：等长度字节（必须是 6） */
  ST_DATA,       /* receiving 6 bytes   */    /* 第2格：收 6 个数据字节 */
  ST_CHK         /* waiting for checksum*/    /* 第3格：等校验字节 */
} FrameState;                                 /* 给这张编号表起名 FrameState，本质是 int */

typedef struct {                              /* 把一帧的几个字节打包成一个整体 */
  uint8_t lx, ly, rx, ry, btn, res;           /* 左摇杆XY、右摇杆XY、按键、保留 */
} RcFrame;                                    /* 这个整体的名字叫 RcFrame */
#define RC_DEADZONE   50      /* 死区 ±50（±5%）：以内一律当 0 */
#define RC_LOST_MS    1000u   /* 超过 1000ms 没有效帧 → 判失联 */
#define RC_PERIOD_MS  20u     /* 控制周期 20ms = 50Hz */

typedef struct {              /* 对外输出：B/C 只认这个，不碰原始字节 */
  int16_t  vx, vy;            /* 底盘：vx 右为正，vy 前为正，范围 -1000~+1000 */
  int16_t  wz;                /* 云台：yaw 转向，右为正 */
  int16_t  pit;               /* 云台：pitch 俯仰，抬头为正 */
  uint8_t  btn;               /* 按键位 */
  uint8_t  mode;              /* 0 = 失联保护  1 = 正常 */
  uint32_t stamp;             /* 最后一帧的时刻 ms */
} RcOut;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/


/* USER CODE BEGIN PV */
static uint8_t         rc_byte;               /* 中断收到的"那一个字节"，暂存处 */
static uint8_t         rc_buf[FRAME_TOTAL];   /* 攒帧的盒子，9 个字节 */
static uint8_t         rc_cnt;                /* 盒子里已经攒了几个字节（0~9） */
static FrameState      rc_state = ST_HEAD;    /* 现在站在哪一格，上电从"等帧头"开始 */
static uint32_t        rc_last_tick;          /* 上一次收到字节的时刻（毫秒），给超时判断用 */
static RcFrame         rc;                    /* 解析成功后，4 个通道值放这儿 */
static uint32_t        ok_cnt, bad_cnt;       /* 成功帧数 / 失败帧数，验收就看这两个数 */
static volatile uint8_t rc_ready;             /* 旗子：1 = 中断刚解析出一帧新的 */
static volatile uint8_t rc_err;               /* 错误码：0无 1长度错 2校验错 3超时 */
static volatile uint8_t err_expect, err_got;  /* 校验失败时：算出来的值 / 实际收到的值 */
static uint8_t         rc_byte2;              /* USART2 收到的那一个字节，暂存处 */
static RcOut    g_out;        /* 对外输出，20ms 更新一次 */
static uint32_t ctrl_tick;    /* 20ms 节拍：下一次该执行的时刻 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* printf 重定向到 USART1 */
#ifdef __GNUC__
int __io_putchar(int ch)
#else
int fputc(int ch, FILE *f)
#endif
{
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 100);
  return ch;
}
static void Frame_Reset(uint8_t code)         /* 定义"清零重来"函数，code = 错误原因 */
{
  rc_state = ST_HEAD;                         /* 状态机退回第一格：重新等帧头 */
  rc_cnt   = 0;                               /* 已攒字节数清零 */
  bad_cnt++;                                  /* 失败帧计数 +1 */
  rc_err   = code;                            /* 记下错误码，回主循环再打印（中断里不打印） */
}
static void Frame_Feed(uint8_t b)              /* 每收到 1 个字节，就调一次这个函数 */
{
  rc_last_tick = HAL_GetTick();                /* 记下当前毫秒时刻（超时检测的"最后一次心跳"） */

  switch (rc_state)                            /* 看现在站在哪一格，分别处理 */
  {
    case ST_HEAD:                              /* ── 第1格：找帧头 ── */
      if (b == FRAME_HEAD)                     /* 这个字节是 0xAA 吗 */
      { rc_buf[0] = b; rc_cnt = 1; rc_state = ST_LEN; }  /* 是 → 存下、计数=1、进第2格 */
      /* else: drop noise byte */              /* 不是 → 什么都不做，默默丢掉 */
      break;

    case ST_LEN:                               /* ── 第2格：验长度 ── */
      if (b == FRAME_DLEN)                     /* 长度字节正好是 06 吗 */
      { rc_buf[1] = b; rc_cnt = 2; rc_state = ST_DATA; } /* 是 → 存下、计数=2、进第3格 */
      else if (b == FRAME_HEAD)                /* 不是 06，但又是 AA */
      { rc_buf[0] = b; rc_cnt = 1; }           /* 说明上一帧断了，这是新帧开头 → 重新算起 */
      else                                     /* 既不是 06 也不是 AA */
      { Frame_Reset(1); }                      /* 垃圾数据 → 清零重来，错误码 1 = 长度错 */
      break;

    case ST_DATA:                              /* ── 第3格：收 6 个数据字节 ── */
      rc_buf[rc_cnt++] = b;                    /* 存进缓冲区，同时计数 +1（先取下标再自增） */
      if (rc_cnt >= 2u + FRAME_DLEN)           /* 攒到 8 个了吗（头+长度+6 = 8） */
      { rc_state = ST_CHK; }                   /* 够了 → 进第4格，等最后的校验字节 */
      break;

    case ST_CHK:                               /* ── 第4格：验校验 ── */
    {
      uint8_t chk = 0, i;                      /* chk 存算出来的校验值；i 是循环变量 */
      rc_buf[rc_cnt++] = b;                    /* 校验字节也存进缓冲区，此时共 9 个 */
      for (i = 0; i < FRAME_TOTAL - 1u; i++)   /* 遍历前 8 个字节（下标 0~7） */
      { chk ^= rc_buf[i]; }                    /* 逐个异或，得到"应该的校验值" */

      if (chk == rc_buf[FRAME_TOTAL - 1u])     /* 算出来的 == 帧里带来的第 9 个字节？ */
      {
        rc.lx  = rc_buf[2];  rc.ly = rc_buf[3];   /* 取出左摇杆 X / Y */
        rc.rx  = rc_buf[4];  rc.ry = rc_buf[5];   /* 取出右摇杆 X / Y */
        rc.btn = rc_buf[6];  rc.res = rc_buf[7];  /* 取出按键、保留字节 */
        ok_cnt++;                              /* 成功帧计数 +1 */
        rc_ready = 1;                          /* 举旗，告诉主循环"有一帧新的" */
      }
      else                                     /* 校验对不上 → 数据在传输中被破坏了 */
      {
        err_expect = chk;                      /* 记下"应该是多少" */
        err_got    = rc_buf[FRAME_TOTAL - 1u]; /* 记下"实际收到多少" */
        bad_cnt++;                             /* 失败帧计数 +1 */
        rc_err = 2;                            /* 错误码 2 = 校验错 */
      }
      rc_state = ST_HEAD;                      /* 不管成不成，都回第1格重新开始 */
      rc_cnt   = 0;                            /* 计数清零 */
      break;
    }

    default:                                   /* 状态变量出现了意料之外的值 */
      Frame_Reset(0);                          /* 兜底：清零重来，防止卡死在某格 */
      break;
  }
}
static int16_t RC_MapRaw(uint8_t raw)              /* 0~255 → -1000~+1000，含死区 */
{
  int32_t v = ((int32_t)raw - 128) * 1000 / 127;   /* 128 是中位，127 是半程 */
  if (v >  1000) { v =  1000; }                    /* raw=0 会算成 -1007，钳住 */
  if (v < -1000) { v = -1000; }
  if (v > -RC_DEADZONE && v < RC_DEADZONE) { v = 0; }   /* 死区：小抖动归零 */
  return (int16_t)v;
}
static void RC_Task(void)                          /* 每个 20ms 周期干一遍所有活 */
{
  uint32_t now = HAL_GetTick();

  if (rc_state != ST_HEAD &&                        /* 条件1：不在"等帧头"，说明一帧收到一半 */
        (HAL_GetTick() - rc_last_tick) > 100u)        /* 条件2：距上次收到字节已超过 100ms */
    {
      Frame_Reset(3);                                 /* → 判为半截帧，丢弃，错误码 3 = 超时 */
    }

  if (rc_ready)                                    /* ② 这里是映射 + 打印 */
  {
    rc_ready = 0;
    g_out.vx  =  RC_MapRaw(rc.lx);                 /* 左摇杆左右：右为正 */
    g_out.vy  = -RC_MapRaw(rc.ly);                 /* 左摇杆前后：取反，前进为正 */
    g_out.wz  =  RC_MapRaw(rc.rx);                 /* 右摇杆左右：右为正 */
    g_out.pit = -RC_MapRaw(rc.ry);                 /* 右摇杆前后：取反，抬头为正 */
    g_out.btn   = rc.btn;
    g_out.stamp = now;                             /* 记心跳，失联靠它判断 */
    if (g_out.mode == 0) { g_out.mode = 1; printf("[RECOVER] link back\r\n"); }
    printf("[OK ] RAW %3u %3u %3u %3u -> VX=%5d VY=%5d WZ=%5d PIT=%5d btn=%02X mode=%u ok=%lu bad=%lu\r\n",
           rc.lx, rc.ly, rc.rx, rc.ry,
           g_out.vx, g_out.vy, g_out.wz, g_out.pit, g_out.btn, (unsigned)g_out.mode,
           (unsigned long)ok_cnt, (unsigned long)bad_cnt);
  }

  if (rc_err)                                       /* 中断记过错误码 */
    {
      uint8_t e = rc_err;                             /* 先存到局部变量 */
      rc_err = 0;                                     /* 清掉，避免同一条错误重复打印 */
      if      (e == 1) { printf("[ERR] bad length\r\n"); }
      else if (e == 2) { printf("[ERR] checksum  expect=%02X got=%02X\r\n", err_expect, err_got); }
      else if (e == 3) { printf("[ERR] timeout, frame incomplete\r\n"); }
    }

  if (g_out.mode == 1 && (now - g_out.stamp) > RC_LOST_MS)   /* ④ 失联保护，新写的 */
  {
    g_out.mode = 0;                                /* 关键：降 mode，不只是清零 */
    g_out.vx   = 0;
    g_out.vy   = 0;
    g_out.wz   = 0;
    g_out.pit  = 0;
    g_out.btn  = 0;
    printf("[LOST] no frame for %lu ms, output zeroed\r\n",
           (unsigned long)(now - g_out.stamp));
  }
}
static void Drive_Task(void)                          /* 把 g_out 变成舵机脉宽和马达占空比 */
{
  int32_t ccr;                                        /* 临时存脉宽，单位 us */

  if (g_out.mode == 0)                                /* 失联：舵机回中，马达停 */
  {
//    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 1500);      /* 1500us = 90 度中位 */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);    /* AIN1 = 0 */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);    /* AIN2 = 0，滑行停 */
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);         /* 占空比 0 */
    return;
  }

  ccr = 1500 + g_out.wz;                              /* -1000~+1000 → 500~2500us */
  if (ccr < 600)  { ccr = 600;  }                     /* 下限位，别撞机械限位堵转 */
  if (ccr > 2400) { ccr = 2400; }                     /* 上限位，同上 */
  __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (uint32_t)ccr);

  if (g_out.vy > RC_DEADZONE)                         /* 左摇杆前推 → 正转 */
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)g_out.vy * 49 / 1000);
  }
  else if (g_out.vy < -RC_DEADZONE)                   /* 后拉 → 反转 */
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, (uint32_t)(-g_out.vy) * 49 / 1000);
  }
  else                                                /* 回中 → 停 */
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
  }
}
/* ================= PS2 引脚定义（PB12~PB15） ================= */
#define PS2_CS_H()    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET)
#define PS2_CS_L()    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET)
#define PS2_CLK_H()   HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_SET)
#define PS2_CLK_L()   HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13, GPIO_PIN_RESET)
#define PS2_CMD_H()   HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET)
#define PS2_CMD_L()   HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET)
#define PS2_DAT_READ()  HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14)

/* 全局变量：9 字节原始数据 + 按键 16 位 */
uint8_t  g_ps2[9]  = {0};
uint16_t g_ps2_key = 0;

/* DWT 微秒延时：PS2 时序要求 10us 级，HAL_Delay 精度不够 */
static void Delay_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;  /* 使能 DWT 计数器 */
    DWT->CYCCNT = 0;                                  /* 清零 */
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;             /* 启动计数 */
}

static void delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);  /* 72MHz → 72 个计数 = 1us */
    while ((DWT->CYCCNT - start) < ticks);               /* 等到够数 */
}

/* GPIO 初始化：12/13/15 输出，14 输入 */
static void PS2_Pins_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    gpio.Pin   = GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_15;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin  = GPIO_PIN_14;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;      /* 上拉，防止悬空读成随机值 */
    HAL_GPIO_Init(GPIOB, &gpio);

    PS2_CS_H();                   /* 片选空闲拉高 */
    PS2_CLK_H();                  /* 时钟空闲拉高 */
    PS2_CMD_H();                  /* 命令线空闲拉高 */
}
/* 发一个字节命令，同时收回一个字节响应（全双工，边发边收） */
static uint8_t PS2_Cmd(uint8_t cmd)
{
    uint8_t  res = 0;
    uint16_t mask;

    for (mask = 0x01; mask < 0x100; mask <<= 1)     /* 8 位，低位先发 */
    {
        if (mask & cmd) PS2_CMD_H(); else PS2_CMD_L();  /* 1. 摆好这一位 */

        PS2_CLK_L();                                /* 2. 时钟拉低 */
        delay_us(10);                               /* 3. 等 10us，让接收器准备好 */

        if (PS2_DAT_READ()) res |= mask;            /* 4. 在低电平期间采样 */

        PS2_CLK_H();                                /* 5. 时钟拉高，完成一位 */
        delay_us(10);                               /* 6. 再等 10us */
    }
    return res;
}
void PS2_ReadData(void)
{
    PS2_CS_L();                     /* 片选拉低，一帧开始 */
    delay_us(16);

    g_ps2[0] = PS2_Cmd(0x01);       /* 字节0：起始，正常回 0xFF */
    g_ps2[1] = PS2_Cmd(0x42);       /* 字节1：模式，0x41 或 0x73 = 模拟模式；0xFF = 没开模拟 */

    for (uint8_t i = 2; i < 9; i++)
    {
        g_ps2[i] = PS2_Cmd(0x00);   /* 字节2~8：0x5A、按键低、按键高、RX、RY、LX、LY */
    }

    PS2_CS_H();                     /* 片选拉高，一帧结束 */
    delay_us(16);
}
/* 判断某个键是否按下：1=按下，0=松开 */
uint8_t PS2_IsKeyPressed(uint8_t key)
{
    g_ps2_key = (uint16_t)((g_ps2[4] << 8) | g_ps2[3]);
    /* PS2 的按键位是“按下变 0”，所以取反判断 */
    return ((g_ps2_key & (1U << (key - 1))) == 0) ? 1 : 0;
}

/* 读摇杆原始值 0~255，128 是中位 */
uint8_t PS2_Analog(uint8_t idx)
{
    return g_ps2[idx];
}

/* 四个摇杆在数组里的位置（记住这四个数，后面映射全靠它） */
#define PS2_RX  5
#define PS2_RY  6
#define PS2_LX  7
#define PS2_LY  8
void PS2_Init(void)
{
    Delay_Init();
    PS2_Pins_Init();

    HAL_Delay(1500);                /* 给接收器上电、无线配对留时间 */

    /* 唤醒：短轮询 3 次，让接收器从待机进入工作状态 */
    for (uint8_t n = 0; n < 3; n++)
    {
        PS2_CS_L();
        delay_us(16);
        PS2_Cmd(0x01);
        PS2_Cmd(0x42);
        PS2_Cmd(0x00);
        PS2_Cmd(0x00);
        PS2_Cmd(0x00);
        PS2_CS_H();
        delay_us(16);
    }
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
  MX_USART1_UART_Init();
	  MX_USART2_UART_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();

  /* USER CODE BEGIN 2 */
printf("\r\n=== BOOT OK ===\r\n");
printf("SYSCLK = %lu Hz\r\n", (unsigned long)HAL_RCC_GetHCLKFreq());
HAL_UART_Receive_IT(&huart1, &rc_byte, 1);   /* 启动"收满1个字节就进中断"，收到的字节存进 rc_byte */
HAL_UART_Receive_IT(&huart2, &rc_byte2, 1);   /* USART2 也开"收1字节就中断" */
  g_out.mode  = 1;                 /* 上电先"假装在线"，1 秒没帧就自动报 LOST */
  g_out.stamp = HAL_GetTick();
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);   /* 舵机：TIM2 CH1 = PA0，50Hz */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);   /* 马达：TIM3 CH1 = PA6，20kHz */
PS2_Init();
g_out.stamp = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    if ((int32_t)(HAL_GetTick() - ctrl_tick) >= 0)   /* 到点了吗，每 20ms 进一次 */
  {
    static uint8_t lx0 = 0, ly0 = 0, rx0 = 0, ry0 = 0;   /* 存上一次四轴的值 */

    ctrl_tick += RC_PERIOD_MS;                     /* 累加排下一周期 */
    PS2_ReadData();                                /* 读手柄 9 字节 */

    /* 四轴里任意一个变了才打印，静止时一行都不刷 */
    if (g_ps2[PS2_LX] != lx0 || g_ps2[PS2_LY] != ly0 ||
        g_ps2[PS2_RX] != rx0 || g_ps2[PS2_RY] != ry0)
    {
      lx0 = g_ps2[PS2_LX];  ly0 = g_ps2[PS2_LY];
      rx0 = g_ps2[PS2_RX];  ry0 = g_ps2[PS2_RY];

      printf("PS2 %02X %02X %02X %02X %02X %02X %02X %02X %02X | LX=%3d LY=%3d RX=%3d RY=%3d\r\n",
             g_ps2[0], g_ps2[1], g_ps2[2], g_ps2[3], g_ps2[4],
             g_ps2[5], g_ps2[6], g_ps2[7], g_ps2[8],
             g_ps2[PS2_LX], g_ps2[PS2_LY], g_ps2[PS2_RX], g_ps2[PS2_RY]);
    }

		RC_Task();
     /* 手柄在线才接管输出：0xFF + 非 FF/00 = 帧正常收到 */
    if (g_ps2[0] == 0xFF && g_ps2[1] != 0xFF && g_ps2[1] != 0x00)
    {
       if (g_out.mode == 0)                        /* 刚从失联里回来 */
      {
        printf("[RECOVER] ps2 link back\r\n");
      }
			g_out.vx    =  RC_MapRaw(g_ps2[PS2_LX]);   /* 左摇杆左右，右为正 */
      g_out.vy    = -RC_MapRaw(g_ps2[PS2_LY]);   /* 左摇杆前后，取反让前进为正 */
      g_out.wz    =  RC_MapRaw(g_ps2[PS2_RX]);   /* 右摇杆左右 → 舵机 */
      g_out.pit   = -RC_MapRaw(g_ps2[PS2_RY]);
      g_out.stamp =  HAL_GetTick();              /* 喂心跳，否则 1 秒后被判失联 */
      g_out.mode  =  1;
    }

		Drive_Task();                                  /* 驱动：g_out → 舵机和马达 */
	}

  /* USER CODE END 3 */
}
}
/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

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
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)                /* 有线调试口来的字节 */
  {
    Frame_Feed(rc_byte);
    HAL_UART_Receive_IT(&huart1, &rc_byte, 1);
  }
  else if (huart->Instance == USART2)           /* USART2 发来的字节 */
  {
    Frame_Feed(rc_byte2);
    HAL_UART_Receive_IT(&huart2, &rc_byte2, 1);
  }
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
