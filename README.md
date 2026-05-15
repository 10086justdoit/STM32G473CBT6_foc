# STM32G473 裸机 FOC 位置环闭环重写指南

>>> 1、首先缺失ST库的路径问题
>   文件路径包含我的这个DSP文件夹到 DSP/Include/ 
>>> 2、添加BSP文件，和User文件，同时main.c里调用App_Init()、App_Start()、App_Loop()，和头文件app_main.h
> 

> 目标：从 CubeMX 生成一个干净的裸机工程，然后手动加入 BSP 和 User 层代码，最终实现 **电机位置环闭环控制**。  
> 当前参考工程：STM32G473CBT6，三相 PWM + ADC 注入采样 + AS5048A 编码器 + INA240 电流采样 + 20 kHz FOC。

---

## 1. 最终要实现什么

最终系统是一个裸机 Superloop 架构：

```text
TIM1 产生三相 PWM，并在 PWM 中点触发 ADC 注入采样
        │
        ▼
ADC1 注入组采集 A/B 两相电流
        │
        ▼
TIM6 每 50 us 置位一次 FOC 标志
        │
        ▼
main while(1) 优先执行 FOC_Run_one_cycle()
        │
        ├─ 读取 AS5048A 机械角度
        ├─ 计算电角度 theta
        ├─ 相电流换算
        ├─ Clarke / Park 变换
        ├─ 位置环 500 Hz
        ├─ 速度环 2 kHz
        ├─ 电流环 20 kHz
        └─ SVPWM 更新 TIM1 CH1/CH2/CH3
```

闭环控制链路：

```text
angle_target
    │
    ▼
位置环 PID，500 Hz
输出 vel_target
    │
    ▼
速度环 PID，2 kHz
输出 Iq_target
    │
    ▼
电流环 PID，20 kHz
输出 vd / vq
    │
    ▼
SVPWM
输出三相 PWM
```

当前默认目标角度：

```c
#define MOTOR_DEFAULT_ANGLE_REF   (3.5f)
```

也就是说，工程启动并完成编码器零位对齐后，电机会尝试保持在 `3.5 rad` 附近。

---

## 2. 推荐工程目录

CubeMX 只负责生成 `Core`、`Drivers` 和 Keil 工程。你自己加入两个目录：

```text
ProjectRoot
├─ Core
├─ Drivers
├─ BSP
│  ├─ AS5048A.c / AS5048A.h
│  ├─ Delay.c / Delay.h
│  ├─ FOC.c / FOC.h
│  ├─ INA240.c / INA240.h
│  ├─ LowPassFilter.c / LowPassFilter.h
│  ├─ MyCAN.c / MyCAN.h
│  ├─ PID.c / PID.h
│  └─ VOFA.c / VOFA.h
└─ User
   ├─ app_main.c / app_main.h
   ├─ callbacks.c
   ├─ can_ring.c / can_ring.h
   ├─ foc_baremetal.c / foc_baremetal.h
   ├─ motor_config.h
   └─ uart_proc.c / uart_proc.h 
```
---
## 4. CubeMX 外设配置

## 4.1 GPIO

| 引脚 | 名称 | 模式 | 用途 |
|---|---|---|---|
| PC13 | LED | Output Push Pull | 状态灯 |
| PA4 | SPI1_NSS_ | Output Push Pull | AS5048A 片选 CS |
| PB15 | DRV_EN | Output Push Pull | 电机驱动使能 |

当前 `main.h` 中的宏：

```c
#define LED_Pin              GPIO_PIN_13
#define LED_GPIO_Port        GPIOC

#define SPI1_NSS__Pin        GPIO_PIN_4
#define SPI1_NSS__GPIO_Port  GPIOA

#define DRV_EN_Pin           GPIO_PIN_15
#define DRV_EN_GPIO_Port     GPIOB
```

注意：

- `PA4` 不使用 SPI 硬件 NSS，而是普通 GPIO 手动拉低/拉高。
- `PB15` 控制驱动芯片使能。零漂校准时先关闭，校准完再打开。

---

## 4.2 TIM1：三相 PWM + ADC 触发点

TIM1 是 FOC 的功率输出核心：

| 通道 | 引脚 | 用途 |
|---|---|---|
| TIM1_CH1 | PA8 | A 相 PWM |
| TIM1_CH2 | PA9 | B 相 PWM |
| TIM1_CH3 | PA10 | C 相 PWM |
| TIM1_CH4 | 不需要输出到引脚 | ADC 注入组触发点 |

CubeMX 参数：

| 项目 | 值 |
|---|---:|
| Prescaler | 0 |
| Counter Mode | Center Aligned Mode 1 |
| Period / ARR | 4249 |
| PWM Mode | PWM mode 1 |
| CH1 Pulse | 0 |
| CH2 Pulse | 0 |
| CH3 Pulse | 0 |
| CH4 Pulse | 2125 |
| Dead Time | 0 |

PWM 频率计算：

```text
TIM1_CLK = 170 MHz
Center-aligned PWM frequency = 170 MHz / (2 * (4249 + 1))
                             = 20 kHz
```

CH4 设置为 `2125`，大约在 PWM 半周期中点，用作 ADC 注入组触发点。

启动代码在 `App_Init()` 中：

```c
HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_4, 2125);
```

三相 PWM 在 `BLDC_Init()` 中启动：

```c
HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
```

---

## 4.3 TIM6：20 kHz FOC 控制节拍

TIM6 只负责产生 20 kHz 中断，不在中断里做 FOC 运算。

CubeMX 参数：

| 项目 | 值 |
|---|---:|
| Prescaler | 84 |
| Period / ARR | 99 |
| Counter Mode | Up |
| NVIC | Enable |
| NVIC Priority | 2 |

频率计算：

```text
TIM6_CLK = 170 MHz
Counter clock = 170 MHz / (84 + 1) = 2 MHz
Interrupt frequency = 2 MHz / (99 + 1) = 20 kHz
Period = 50 us
```

启动代码：

```c
HAL_TIM_Base_Start_IT(&htim6);
```

中断回调：

```c
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        if (g_foc_flag)
        {
            g_foc_lost_count++;
        }

        g_foc_flag = 1;
    }
}
```

含义：

- `g_foc_flag = 1`：通知主循环需要执行一次 FOC。
- `g_foc_lost_count++`：如果上一次 FOC 还没处理完，说明 50 us 周期已经丢失。

---

## 4.4 TIM7：微秒延时

TIM7 用于 `Delay_us()`，主要服务 AS5048A SPI 片选间隔。

CubeMX 参数：

| 项目 | 值 |
|---|---:|
| Prescaler | 169 |
| Period | 65535 |
| Counter Mode | Up |

频率计算：

```text
TIM7_CLK = 170 MHz
Counter clock = 170 MHz / (169 + 1) = 1 MHz
1 count = 1 us
```

初始化后在 `App_Init()` 中启动：

```c
HAL_TIM_Base_Start(&htim7);
```

当前 `Delay_us()` 每次会启动 TIM7、等待计数、停止 TIM7、清零计数。这个实现简单，但不是最高效。后续优化可以让 TIM7 一直运行，用差值计时。

---

## 4.5 ADC1：A/B 两相电流注入采样

ADC1 采样 INA240 输出的两相电流：

| ADC 通道 | 引脚 | 含义 |
|---|---|---|
| ADC1_IN1 | PA0 | A 相电流 |
| ADC1_IN2 | PA1 | B 相电流 |

CubeMX 参数：

| 项目 | 值 |
|---|---|
| Clock Prescaler | Synchronous clock mode divided by 4 |
| Resolution | 12 bit |
| Scan Conversion Mode | Enable |
| Continuous Conversion | Disable |
| DMA | Disable |
| ADC Mode | Independent |
| Injected Number Of Conversion | 2 |
| Injected Rank 1 | ADC_CHANNEL_1 |
| Injected Rank 2 | ADC_CHANNEL_2 |
| Sampling Time | 12.5 cycles |
| External Trigger | TIM1_CC4 |
| Trigger Edge | Rising Edge |
| NVIC | ADC1_2 IRQ Enable |
| NVIC Priority | 1 |

初始化后启动流程：

```c
HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
HAL_Delay(10);

__HAL_ADC_ENABLE_IT(&hadc1, ADC_IT_JEOC);
HAL_ADCEx_InjectedStart(&hadc1);
```

注入组完成回调：

```c
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {
        AD_JCon_Data[0] = (uint16_t)hadc->Instance->JDR1;
        AD_JCon_Data[1] = (uint16_t)hadc->Instance->JDR2;
    }
}
```

`AD_JCon_Data[]` 是 FOC 运算使用的最新电流 ADC 原始值。

---

## 4.6 SPI1：AS5048A 编码器

AS5048A 使用 SPI1：

| 引脚 | 功能 |
|---|---|
| PA5 | SPI1_SCK |
| PA6 | SPI1_MISO |
| PA7 | SPI1_MOSI |
| PA4 | 手动 CS |

CubeMX 参数：

| 项目 | 值 |
|---|---|
| Mode | Full-Duplex Master |
| Data Size | 16 bit |
| CPOL | Low |
| CPHA | 2 Edge |
| NSS | Software |
| Baud Rate Prescaler | 16 |
| First Bit | MSB First |

当前读取流程：

```c
SPI_CS_LOW;
HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)&Read_Angle,
                        (uint8_t *)&SPI_Rx_Data1[2], 1, timeout);
SPI_CS_HIGH;
Delay_us(1);

SPI_CS_LOW;
HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)&Read_NOP,
                        (uint8_t *)&SPI_Rx_Data1[3], 1, timeout);
SPI_CS_HIGH;
Delay_us(1);

return SPI_Rx_Data1[3] & 0x3FFF;
```

AS5048A 的有效角度是 14 bit，所以用 `0x3FFF` 屏蔽高两位。

---

## 4.7 USART1：VOFA 调试输出

VOFA 使用 USART1：

| 引脚 | 功能 |
|---|---|
| PB6 | USART1_TX |
| PB7 | USART1_RX |

CubeMX 参数：

| 项目 | 值 |
|---|---|
| Baud Rate | 3000000 |
| Word Length | 8 bit |
| Stop Bits | 1 |
| Parity | None |
| Mode | TX/RX |
| Hardware Flow Control | None |

当前工程已经改为 FireWater 文本协议：

```c
Vofa_FireWater("%.6f,%.6f,%.6f,%.6f,%.6f,%.6f",
               Id_target, i_d, Iq_target, i_q, vd, vq);
```

VOFA+ 设置：

| 项目 | 配置 |
|---|---|
| 数据引擎 | FireWater |
| 串口 | 对应 COM 口 |
| 波特率 | 3000000 |
| 数据位 | 8 |
| 停止位 | 1 |
| 校验 | None |

注意：

- FireWater 是文本协议，下方串口窗口可读。
- JustFloat 是二进制协议，下方文本窗口会显示乱码，但波形解析效率更高。
- FireWater 使用 `vsnprintf` 和阻塞串口发送，调试方便但耗时较大。正式闭环验证时建议降低发送频率，或者改 DMA。

---

## 4.8 FDCAN3：接收目标角度

当前工程用 FDCAN3 接收目标数据：

| 引脚 | 功能 |
|---|---|
| PA15 | FDCAN3_TX |
| PB3 | FDCAN3_RX |

CubeMX 参数：

| 项目 | 值 |
|---|---|
| Frame Format | FD with BRS |
| Mode | Normal |
| Auto Retransmission | Disable |
| Nominal Prescaler | 10 |
| Nominal TimeSeg1 | 12 |
| Nominal TimeSeg2 | 4 |
| Nominal SJW | 4 |
| Data Prescaler | 2 |
| Data TimeSeg1 | 12 |
| Data TimeSeg2 | 4 |
| Data SJW | 4 |
| Standard Filters | 1 |
| Extended Filters | 0 |
| Tx Mode | FIFO |
| NVIC | FDCAN3_IT0 Enable |
| NVIC Priority | 3 |

位率：

```text
Nominal bit rate = 170 MHz / (10 * (1 + 12 + 4)) = 1 Mbps
Data bit rate    = 170 MHz / ( 2 * (1 + 12 + 4)) = 5 Mbps
```

过滤器：

```c
FilterID1 = 0x088;
FilterID2 = 0x123;
FilterType = FDCAN_FILTER_DUAL;
FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
```

启动流程：

```c
Init_Filter();
HAL_FDCAN_Start(&hfdcan3);
HAL_FDCAN_ActivateNotification(&hfdcan3,
                                FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
                                0);
```

接收中断只搬运数据，不解析：

```c
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan,
                               uint32_t RxFifo0ITs)
{
    CAN_Rx_Msg rx_msg;

    if (hfdcan->Instance != FDCAN3)
        return;

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
        return;

    MyCAN_Receive(&rx_msg);
    CAN_Ring_Push_FromISR(&rx_msg);
}
```

主循环里解析：

```c
if (rx_msg.Length >= 16U &&
    rx_msg.Data[0] == 0xFF &&
    rx_msg.Data[13] == 0xFF)
{
    int16_t joint_value = (int16_t)((rx_msg.Data[9] << 8) | rx_msg.Data[10]);
    float last_joint_rad = (float)joint_value / 10000.0f;

    angle_target = last_joint_rad * 21.0f + 3.5f;
}
```

---

## 5. User 层主逻辑

## 5.1 `main.c` 应该保持很薄

CubeMX 生成的 `main.c` 只做三件事：

```c
int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_ADC1_Init();
    MX_SPI1_Init();
    MX_TIM1_Init();
    MX_TIM6_Init();
    MX_TIM7_Init();
    MX_USART1_UART_Init();
    MX_FDCAN3_Init();

    App_Init();
    App_Start();

    while (1)
    {
        App_Loop();
    }
}
```

原则：

- CubeMX 生成的初始化留在 `main.c`。
- 你自己的启动顺序和业务逻辑放到 `User/app_main.c`。
- 以后重新生成 CubeMX 时，尽量不影响 User/BSP 代码。

---

## 5.2 `App_Init()` 初始化顺序

`App_Init()` 是电机控制业务初始化：

```text
App_Init()
  ├─ 启动 TIM7，供 Delay_us 使用
  ├─ 初始化 CAN 过滤器
  ├─ 启动 FDCAN3
  ├─ 开启 FDCAN RX FIFO0 中断
  ├─ 初始化 AS5048A CS
  ├─ 启动 TIM1_CH4 作为 ADC 触发点
  ├─ ADC 自校准
  ├─ 开启 ADC 注入组中断
  ├─ 启动 ADC 注入组
  ├─ INA240 零漂校准
  ├─ 启动三相 PWM
  ├─ 编码器零位对齐
  ├─ 设置 Id/Iq/速度/位置 PID 参数
  ├─ 初始化 FOC 变量
  └─ 初始化 CAN Ring Buffer
```

关键点：

- ADC 必须先启动，`INA240_Init()` 才能读取 `AD_JCon_Data[]` 做零漂校准。
- 三相 PWM 必须在 `alignSensor()` 前启动，因为对齐过程要调用 `SetSVPWM()`。
- TIM6 最后启动，避免系统还没初始化完就开始跑 FOC。

---

## 5.3 `App_Start()` 启动控制节拍

```c
void App_Start(void)
{
    g_foc_flag = 0;
    g_foc_lost_count = 0;

    HAL_TIM_Base_Start_IT(&htim6);
}
```

从这一刻开始，TIM6 每 50 us 触发一次中断。

---

## 5.4 `App_Loop()` 裸机调度

```c
void App_Loop(void)
{
    uint8_t run_foc = 0;

    __disable_irq();
    if (g_foc_flag)
    {
        g_foc_flag = 0;
        run_foc = 1;
    }
    __enable_irq();

    if (run_foc)
    {
        FOC_Run_one_cycle();
    }

    UART_Proc();
    CAN_Rx_Process_from_Ring();
}
```

调度优先级：

| 优先级 | 函数 | 说明 |
|---:|---|---|
| 1 | `FOC_Run_one_cycle()` | 最高优先级，20 kHz |
| 2 | `UART_Proc()` | 低优先级，调试输出 |
| 3 | `CAN_Rx_Process_from_Ring()` | 低优先级，解析目标角度 |

注意：

- `__disable_irq()` 只包住读写 `g_foc_flag` 的几行，临界区必须很短。
- 不能在临界区里执行 FOC。
- 串口和 CAN 必须放在 FOC 后面。

---

## 6. 控制核心：`FOC_Run_one_cycle()`

这个函数每 50 us 目标执行一次。

## 6.1 Step 1：读取机械角度

```c
get_angle = Get_Angle(2);
Angle_el_lala = get_angle;
```

`Get_Angle(2)` 返回连续机械角度，单位 rad。它会处理 0 到 2π 跳变，内部维护圈数偏移。

`Angle_el_lala` 只是一个观测变量，常用于 VOFA 或 CAN 上报。

---

## 6.2 Step 2：机械角度转电角度

```c
Real_angle_el = _normalizeAngle(get_angle * MOTOR_POLE_PAIRS - zero_electric_angle);
theta         = _normalizeAngle((float)dir * Real_angle_el);
```

变量含义：

| 变量 | 含义 |
|---|---|
| `get_angle` | 编码器机械角度，连续 rad |
| `MOTOR_POLE_PAIRS` | 电机极对数，当前 11 |
| `zero_electric_angle` | 编码器零位对齐得到的电角度偏移 |
| `dir` | 电机旋转方向，`alignSensor()` 自动判断 |
| `Real_angle_el` | 未乘方向的电角度 |
| `theta` | Park 变换用电角度 |

公式：

```text
电角度 = 机械角度 * 极对数 - 零位偏移
```

---

## 6.3 Step 3：ADC 原始值转相电流

```c
current_a = ((float)AD_JCon_Data[0] * 3.3f / 4096.0f - offset_ia) * Gain_A;
current_b = ((float)AD_JCon_Data[1] * 3.3f / 4096.0f - offset_ib) * Gain_B;
```

变量含义：

| 变量 | 含义 |
|---|---|
| `AD_JCon_Data[0]` | A 相 ADC 原始值 |
| `AD_JCon_Data[1]` | B 相 ADC 原始值 |
| `offset_ia` | A 相零电流偏置电压 |
| `offset_ib` | B 相零电流偏置电压 |
| `Gain_A/Gain_B` | 电压转电流增益 |

INA240 当前参数：

```c
const float Res = 0.010f;     // 10 mΩ
const uint8_t amp_gain = 50;  // INA240 放大倍数
```

换算增益：

```text
Gain = 1 / (0.010 * 50) = 2.0 A/V
```

---

## 6.4 Step 4：电流低通滤波

```c
current_a = LPF_Current_a(current_a);
current_b = LPF_Current_b(current_b);
```

当前滤波形式：

```c
y = 0.95f * y_prev + 0.05f * x;
```

说明：

- 优点：电流曲线更平滑。
- 缺点：相位滞后较大，电流环响应变慢。
- 调试初期可以保守使用；如果电流环发软，后续可以提高输入权重，例如 `0.90/0.10`。

---

## 6.5 Step 5：Clarke 变换

```c
i_alpha = current_a;
i_beta  = (current_a + 2.0f * current_b) * 0.57735026919f;
```

在两电阻采样下，用 A/B 两相推导 α/β 坐标。

变量：

| 变量 | 含义 |
|---|---|
| `i_alpha` | 静止坐标系 α 轴电流 |
| `i_beta` | 静止坐标系 β 轴电流 |

---

## 6.6 Step 6：Park 变换

```c
cos_theta = arm_cos_f32(theta);
sin_theta = arm_sin_f32(theta);

i_d =  i_alpha * cos_theta + i_beta * sin_theta;
i_q = -i_alpha * sin_theta + i_beta * cos_theta;

i_d = LPF_Current_d(i_d);
i_q = LPF_Current_q(i_q);
```

变量：

| 变量 | 含义 |
|---|---|
| `i_d` | d 轴电流，通常希望为 0 |
| `i_q` | q 轴电流，产生转矩 |

使用 CMSIS-DSP：

```c
#include "arm_math.h"
```

工程里必须加入 `arm_sin_f32.c`、`arm_cos_f32.c` 和相关表文件。

---

## 6.7 Step 7：位置环，500 Hz

```c
s_pos_loop_cnt++;

if (s_pos_loop_cnt >= POSITION_LOOP_DIV)
{
    s_pos_loop_cnt = 0;

    angle_error = angle_target - get_angle;
    vel_target  = PID_Control_angle(angle_error);
}
```

配置：

```c
#define POSITION_LOOP_DIV  (40U)
```

频率：

```text
20 kHz / 40 = 500 Hz
```

当前位置环 PID：

```c
#define PID_ANGLE_KP     (1.0f)
#define PID_ANGLE_KI     (0.0f)
#define PID_ANGLE_KD     (0.0f)
#define PID_ANGLE_LIMIT  (5.0f)
```

输出：

```text
vel_target ∈ [-5.0, +5.0]
```

调试建议：

- 位置环先只用 P，不要急着加 I/D。
- `P` 可以从 `0.2`、`0.5`、`1.0` 慢慢试。
- 如果电机到目标附近来回摆动，先降低 `PID_ANGLE_KP`。

---

## 6.8 Step 8：速度环，2 kHz

```c
s_speed_loop_cnt++;

if (s_speed_loop_cnt >= SPEED_LOOP_DIV)
{
    s_speed_loop_cnt = 0;

    vel_now   = Get_Velocity2(_normalizeAngle(get_angle));
    vel_now   = LPF_Vel(vel_now);
    vel_error = vel_target - vel_now;
    Iq_target = PID_Control_vel(vel_error);
}
```

配置：

```c
#define SPEED_LOOP_DIV  (10U)
```

频率：

```text
20 kHz / 10 = 2 kHz
```

当前速度环 PID：

```c
#define PID_SPEED_KP     (0.25f)
#define PID_SPEED_KI     (15.0f)
#define PID_SPEED_KD     (0.0f)
#define PID_SPEED_LIMIT  (0.6f)
```

输出：

```text
Iq_target ∈ [-0.6, +0.6]
```

注意：

当前 `Get_Velocity2()` 内部先计算 `rad/s`，最后除以 `2π` 返回 `rps`。因此当前 `vel_now` 实际更接近 `rps`，不是 `rad/s`。如果你以后改成返回 `rad/s`，速度环和位置环参数需要重新调。

---

## 6.9 Step 9：电流环，20 kHz

```c
Id_target = 0.0f;

Id_error = Id_target - i_d;
Iq_error = Iq_target - i_q;

vd = PID_Control_Id(Id_error);
vq = PID_Control_Iq(Iq_error);
```

当前电流环 PID：

```c
#define PID_ID_KP      (4.1f)
#define PID_ID_KI      (2300.0f)
#define PID_ID_KD      (0.0f)
#define PID_ID_LIMIT   (6.7f)

#define PID_IQ_KP      (4.1f)
#define PID_IQ_KI      (2300.0f)
#define PID_IQ_KD      (0.0f)
#define PID_IQ_LIMIT   (6.7f)
```

输出：

```text
vd ∈ [-6.7, +6.7]
vq ∈ [-6.7, +6.7]
```

含义：

- `Id_target = 0`：不做弱磁，d 轴电流目标为 0。
- `Iq_target` 由速度环输出，决定转矩大小。

---

## 6.10 Step 10：SVPWM 更新

```c
SetSVPWM(vq, vd, Real_angle_el);
```

注意参数顺序：

```c
void SetSVPWM(float Uq, float Ud, float angle_el);
```

所以调用时是：

```text
SetSVPWM(q轴电压, d轴电压, 电角度)
```

`SetSVPWM()` 内部完成：

```text
Uq 限幅
计算合成电压 Uref
计算修正后的角度
判断扇区 sector
计算 T1/T2/T0
分配 Ta/Tb/Tc
写入 TIM1 CCR1/CCR2/CCR3
```

更新占空比：

```c
__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, Ta * PWM_Period);
__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, Tb * PWM_Period);
__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, Tc * PWM_Period);
```

---

## 7. BSP 模块说明

## 7.1 `BSP/AS5048A`

职责：读取磁编码器角度，计算连续角度和速度。

重要变量：

| 变量 | 说明 |
|---|---|
| `Read_Angle` | AS5048A 读角度命令，`0xFFFF` |
| `Read_NOP` | 空命令，`0xC000` |
| `SPI_Rx_Data1[]` | SPI 接收缓存 |
| `Angle_el_lala` | 连续机械角度观测变量 |
| `angle_old` | 上一次角度 |
| `cycle` | 圈数累计 |
| `angle_Ts` | 速度计算采样周期，当前 0.0005 s |

重要函数：

| 函数 | 功能 | 何时调用 |
|---|---|---|
| `AS5048A_Init()` | 拉高 CS，初始化编码器片选状态 | `App_Init()` |
| `AS5048A_SwapData()` | SPI 读一次原始 14 bit 角度 | `Get_Angle()` 内部 |
| `Get_Angle(1)` | 返回 0~360 度 | 调试用 |
| `Get_Angle(2)` | 返回连续机械角度 rad | 每次 FOC |
| `Get_Velocity2(angle_rad)` | 根据角度差计算速度 | 速度环 |

---

## 7.2 `BSP/INA240`

职责：电流采样增益、零漂校准、电流变量归属。

重要变量：

| 变量 | 说明 |
|---|---|
| `Res` | 采样电阻，10 mΩ |
| `amp_gain` | INA240 放大倍数，50 |
| `Gain_A/B/C` | 电压转电流增益 |
| `offset_ia/ib` | A/B 相零漂电压 |
| `current_a/b/c` | 相电流 |

重要函数：

| 函数 | 功能 | 何时调用 |
|---|---|---|
| `INA240_Init()` | 关闭驱动、计算增益、执行零漂校准、重新使能驱动 | `App_Init()` |
| `ADC_Zero_Drift()` | 采样 1000 次 ADC，计算零电流偏置 | `INA240_Init()` 内部 |

零漂校准逻辑：

```text
DRV_EN = LOW
采样 AD_JCon_Data[0/1] 各 1000 次
每次间隔 2 ms
计算 offset_ia / offset_ib
DRV_EN = HIGH
```

---

## 7.3 `BSP/FOC`

职责：三相 PWM 启动、SVPWM、编码器零位对齐、角度归一化。

重要变量：

| 变量 | 说明 |
|---|---|
| `i_alpha/i_beta` | Clarke 输出 |
| `i_d/i_q` | Park 输出 |
| `theta` | Park 变换电角度 |
| `zero_electric_angle` | 零位对齐得到的电角度偏移 |
| `dir` | 电机方向，`1` 或 `-1` |
| `sector` | SVPWM 扇区 |
| `T0/T1/T2` | SVPWM 矢量作用时间 |
| `Ta/Tb/Tc` | 三相占空比比例 |

重要函数：

| 函数 | 功能 | 何时调用 |
|---|---|---|
| `BLDC_Init()` | 使能驱动，启动 TIM1 CH1/2/3 PWM | `App_Init()` |
| `SetSVPWM(Uq, Ud, angle_el)` | 根据 d/q 电压和电角度输出三相 PWM | 对齐和每次 FOC |
| `alignSensor()` | 电机正反转对齐，计算 `dir` 和 `zero_electric_angle` | `App_Init()` |
| `_normalizeAngle(angle)` | 把角度归一化到 0~2π | 多处使用 |

`alignSensor()` 现象：

```text
正向缓慢转一圈电角度
记录 Angle_mid
反向转回
记录 Angle_end
判断电机是否真的动了
判断方向 dir
固定到 270 度电角度
读取编码器角度并计算 zero_electric_angle
停止输出
```

---

## 7.4 `BSP/PID`

职责：Id/Iq 电流环、速度环、位置环 PID。

采样周期：

| 变量 | 值 | 对应环 |
|---|---:|---|
| `Ts1` | 0.00005 s | 电流环 20 kHz |
| `Ts2` | 0.0005 s | 速度环 2 kHz |
| `Ts` | 0.002 s | 位置环 500 Hz |

设置函数：

| 函数 | 功能 |
|---|---|
| `Set_PID_Id(P, I, D, limit)` | 设置 d 轴电流环 |
| `Set_PID_Iq(P, I, D, limit)` | 设置 q 轴电流环 |
| `Set_PID_vel(P, I, D, limit)` | 设置速度环 |
| `Set_PID_angle(P, I, D, limit)` | 设置位置环 |

控制函数：

| 函数 | 输入 | 输出 |
|---|---|---|
| `PID_Control_Id(error)` | `Id_target - i_d` | `vd` |
| `PID_Control_Iq(error)` | `Iq_target - i_q` | `vq` |
| `PID_Control_vel(error)` | `vel_target - vel_now` | `Iq_target` |
| `PID_Control_angle(error)` | `angle_target - get_angle` | `vel_target` |

限幅：

| 环 | 输出限幅 |
|---|---:|
| Id | ±6.7 |
| Iq | ±6.7 |
| 速度 | ±0.6 |
| 位置 | ±5.0 |

---

## 7.5 `BSP/LowPassFilter`

职责：对相电流、d/q 电流和速度做一阶低通。

当前电流滤波：

```c
y = 0.95f * y_prev + 0.05f * x;
```

当前速度滤波：

```c
y = 0.70f * y_prev + 0.30f * x;
```

函数：

```c
LPF_Current_a()
LPF_Current_b()
LPF_Current_c()
LPF_Current_alpha()
LPF_Current_beta()
LPF_Current_d()
LPF_Current_q()
LPF_Vel()
```

---

## 7.6 `BSP/VOFA`

职责：串口调试输出。

函数：

| 函数 | 协议 | 说明 |
|---|---|---|
| `Vofa_FireWater(format, ...)` | FireWater 文本 | 可读，耗时较大 |
| `Vofa_FireWater2(format, ...)` | 文本，`\n` 结尾 | 备用 |
| `Vofa_JustFloat(data, num)` | JustFloat 二进制 | 效率高，文本窗口乱码正常 |

当前 `UART_Proc()` 每约 1 ms 输出一次：

```text
Id_target, i_d, Iq_target, i_q, vd, vq
```

---

## 7.7 `BSP/MyCAN` 与 `User/can_ring`

`MyCAN` 职责：

- 配置过滤器。
- 发送 CAN 报文。
- 接收 FIFO0 数据。
- DLC 转字节数。

注意：当前 `CAN_Tx_Msg` 的 `Data` 数组是 8 字节，虽然 `MyCAN_Transmit()` 里写了 CAN FD 长度映射，但如果你要发送 12/16/32/64 字节，必须先把 `CAN_Tx_Msg.Data[8]` 扩大到足够长度。当前位置闭环主要用接收，不受这个限制。

`can_ring` 职责：

- 中断中只把 CAN 帧写入环形缓冲。
- 主循环里每次最多处理 2 帧，避免影响 FOC。
- 解析协议后更新 `angle_target`。

关键函数：

| 函数 | 功能 |
|---|---|
| `Init_Filter()` | 配置 FDCAN 标准 ID 过滤器 |
| `MyCAN_Receive()` | 从 RX FIFO0 读取一帧 |
| `CAN_Ring_Push_FromISR()` | 中断中写入 ring buffer |
| `CAN_Rx_Process_from_Ring()` | 主循环中解析并更新目标角度 |

---

## 8. 核心变量总表

## 8.1 调度变量

| 变量 | 类型 | 说明 |
|---|---|---|
| `g_foc_flag` | `volatile uint8_t` | TIM6 中断置位，主循环清零 |
| `g_foc_lost_count` | `volatile uint32_t` | FOC 丢周期计数 |

## 8.2 ADC 与电流变量

| 变量 | 说明 |
|---|---|
| `AD_JCon_Data[0]` | A 相 ADC 注入采样原始值 |
| `AD_JCon_Data[1]` | B 相 ADC 注入采样原始值 |
| `offset_ia` | A 相零漂电压 |
| `offset_ib` | B 相零漂电压 |
| `Gain_A` | A 相电压转电流增益 |
| `Gain_B` | B 相电压转电流增益 |
| `current_a` | A 相电流 |
| `current_b` | B 相电流 |
| `i_alpha` | α 轴电流 |
| `i_beta` | β 轴电流 |
| `i_d` | d 轴电流 |
| `i_q` | q 轴电流 |

## 8.3 角度与目标变量

| 变量 | 说明 |
|---|---|
| `angle_target` | 位置环目标机械角度 |
| `angle_error` | 位置误差 |
| `get_angle` | 当前机械角度，函数局部变量 |
| `Angle_el_lala` | 当前连续机械角度观测变量 |
| `Real_angle_el` | 电角度，不含方向修正 |
| `theta` | Park 变换电角度 |
| `zero_electric_angle` | 编码器零位偏移 |
| `dir` | 电机方向 |

## 8.4 三闭环变量

| 变量 | 说明 |
|---|---|
| `vel_target` | 位置环输出，速度目标 |
| `vel_now` | 当前速度 |
| `vel_error` | 速度误差 |
| `Id_target` | d 轴电流目标，当前固定 0 |
| `Id_error` | d 轴电流误差 |
| `Iq_target` | q 轴电流目标，速度环输出 |
| `Iq_error` | q 轴电流误差 |
| `vd` | d 轴电压输出 |
| `vq` | q 轴电压输出 |

-------------------------------------------------------------------------------------------------------------------
>>>一步一步加东西，每一步都确认目标和验证方式<<<
## 9. 上板调试步骤   

## 9.2 第二步：加入 `Delay` 和 `AS5048A`

目标：

- 能读到编码器原始角度。
- 转动电机，角度连续变化。

验证方式：

- 用 VOFA 或串口打印 `Get_Angle(2)`。
- 手转电机，角度应该连续增减。
- 如果角度乱跳，优先检查 SPI 模式、CS、磁铁距离。

---
>>>已经了解到AS5048A编码器spi通信。delay_us是TIM7配置。
>  
## 9.3 第三步：加入 `VOFA`

目标：

- FireWater 可以显示可读数字。
- 后续每一步都能用 VOFA 看变量。

建议先输出：

```text
Angle_el_lala
angle_target
```

---

## 9.4 第四步：加入 TIM1 PWM 和 `FOC/BLDC_Init`

目标：

- TIM1 CH1/CH2/CH3 有 PWM。
- `SetSVPWM()` 能更新占空比。

先不要直接闭环。可以用很小电压做开环测试：

```c
SetSVPWM(1.0f, 0.0f, test_angle);
```

确认：

- 三相 PWM 占空比会变化。
- 电机没有异常大电流。

---

## 9.5 第五步：加入 ADC 和 INA240

目标：

- ADC 注入组被 TIM1_CH4 触发。
- `AD_JCon_Data[0/1]` 有稳定数值。
- `offset_ia/offset_ib` 校准合理。

验证：

- 驱动关闭时，电流应接近 0。
- `current_a/current_b` 静止时应接近 0。

---

## 9.6 第六步：加入 TIM6 裸机调度

目标：

- TIM6 每 50 us 置位 `g_foc_flag`。
- 主循环优先响应。
- `g_foc_lost_count` 不增长。

先不要跑完整 FOC，可以先在 `FOC_Run_one_cycle()` 里翻转一个 GPIO，用示波器确认频率。

---

## 9.7 第七步：加入完整 FOC 电流环

目标：

- `i_d/i_q` 正常。
- `vd/vq` 正常。
- SVPWM 能根据电流环输出更新。

建议：

- 先降低 `Iq_target` 限幅。
- 架空电机。
- 使用限流电源。

---

## 9.8 第八步：加入速度环

目标：

- `vel_now` 符号正确。
- 给小的 `vel_target`，电机能稳定转。

如果速度环一给目标就飞转或反向：

- 检查 `dir`。
- 检查 `Get_Velocity2()` 符号。
- 检查电机相序。

---

## 9.9 第九步：加入位置环

目标：

- `angle_target` 改变后，电机移动到目标位置。
- 到位后不剧烈抖动。

建议参数起点：

```c
PID_ANGLE_KP = 0.2f ~ 1.0f;
PID_ANGLE_KI = 0.0f;
PID_ANGLE_KD = 0.0f;
PID_ANGLE_LIMIT = 1.0f ~ 5.0f;
```

位置环成功现象：

```text
电机启动后完成 alignSensor()
随后转到 angle_target
手轻轻拨动转子，电机会回到目标位置
VOFA 中 angle_error 接近 0
g_foc_lost_count 不持续增长
```

---

## 9.10 第十步：加入 CAN 目标更新

目标：

- 接收到有效帧后更新 `angle_target`。
- 电机跟随新的目标角度。

当前协议：

```text
Data[0]  == 0xFF
Data[13] == 0xFF
joint_value = Data[9] << 8 | Data[10]
last_joint_rad = joint_value / 10000.0
angle_target = last_joint_rad * 21.0 + 3.5
```

---

## 10. 上板调试 checklist

## 10.1 第一次上电前

确认：

- 电源限流打开。
- 电机架空。
- 驱动芯片使能脚 PB15 逻辑正确。
- 编码器磁铁距离合适。
- 三相线顺序已记录，方便调换。
- VOFA 串口能连接。

## 10.2 先看静态变量

VOFA 推荐先看：

```text
AD_JCon_Data[0]
AD_JCon_Data[1]
current_a
current_b
Angle_el_lala
g_foc_lost_count
```

## 10.3 再看闭环变量

进入闭环后看：

```text
angle_target
angle_error
vel_target
vel_now
Iq_target
i_q
vd
vq
```

## 10.4 异常现象判断

| 现象 | 可能原因 |
|---|---|
| 上电马上大电流 | PWM 互补/使能逻辑/相序/电流采样方向错误 |
| `alignSensor()` 电机不动 | 驱动未使能、PWM 未输出、对齐电压太低、相线问题 |
| 角度读数乱跳 | SPI 模式、CS、磁铁位置、编码器供电问题 |
| 闭环后剧烈抖动 | `dir` 错、相序错、零位错、电流方向错、PID 太大 |
| 能转但到不了位置 | 位置环 P 太小、速度/电流限幅太小、负载过大 |
| `g_foc_lost_count` 增长 | FOC 超时，UART/CAN/SPI/SVPWM 太耗时 |
| VOFA 文本乱码 | VOFA 协议选错；FireWater 才是文本，JustFloat 是二进制 |

---

## 11. 关键安全原则

1. 第一次闭环一定限流。
2. 电机先架空，不要带机械负载。
3. 先验证编码器方向，再跑位置环。
4. 先小电压开环，再电流环，再速度环，最后位置环。
5. `g_foc_lost_count` 如果持续增长，不要继续加功能，先优化耗时。
6. FireWater 调试方便，但会占用 CPU；正式测试建议降低发送频率或改回 JustFloat/DMA。

---

## 12. 最小闭环成功标准

当下面条件都满足，可以认为位置环闭环基本跑通：

```text
1. 工程 0 error / 0 warning
2. AS5048A 角度连续、无明显跳变
3. ADC 零漂后 current_a/current_b 接近 0
4. alignSensor() 能完成，dir 与 zero_electric_angle 有效
5. TIM6 20 kHz 运行，g_foc_lost_count 不持续增长
6. i_d 能被压在 0 附近
7. i_q 能跟随 Iq_target
8. 电机能移动到 angle_target
9. 手动扰动后能回到目标位置
10. 电机不异常发热、不啸叫、不大电流
```

---

## 13. 推荐最终文件调用关系

```text
Core/Src/main.c
  └─ App_Init()
      ├─ Init_Filter()
      ├─ HAL_FDCAN_Start()
      ├─ HAL_FDCAN_ActivateNotification()
      ├─ AS5048A_Init()
      ├─ HAL_TIM_PWM_Start(TIM1_CH4)
      ├─ HAL_ADCEx_Calibration_Start()
      ├─ HAL_ADCEx_InjectedStart()
      ├─ INA240_Init()
      ├─ BLDC_Init()
      ├─ alignSensor()
      ├─ Set_PID_Id/Iq/vel/angle()
      ├─ FOC_BareMetal_Init()
      └─ CAN_Ring_Init()

  └─ App_Start()
      └─ HAL_TIM_Base_Start_IT(TIM6)

  └─ while(1)
      └─ App_Loop()
          ├─ FOC_Run_one_cycle()
          │  ├─ Get_Angle(2)
          │  ├─ Clarke / Park
          │  ├─ PID_Control_angle()
          │  ├─ PID_Control_vel()
          │  ├─ PID_Control_Id/Iq()
          │  └─ SetSVPWM()
          ├─ UART_Proc()
          └─ CAN_Rx_Process_from_Ring()

User/callbacks.c
  ├─ HAL_TIM_PeriodElapsedCallback()
  ├─ HAL_ADCEx_InjectedConvCpltCallback()
  └─ HAL_FDCAN_RxFifo0Callback()
```

---

## 14. 一句话记忆

这个裸机 FOC 工程的核心不是“while 里一直算”，而是：

```text
TIM6 定时给节拍，主循环最高优先级跑 FOC，
ADC 在 PWM 中点采样，编码器给角度，
位置环给速度，速度环给 Iq，电流环给 vd/vq，
最后 SVPWM 写入 TIM1 三相占空比。
```
