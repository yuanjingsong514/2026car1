# 循迹小车接线文档（权威单一事实源）

> **MSPM0G3507 + TB6612 + MG513Xp28 + 12 路灰度传感器**
>
> ⚠️ 本文档以 **`empty.syscfg`**（SysConfig 真值）为准，与生成的 `Debug/ti_msp_dl_config.h` 一致。
> 早期版本的 `WIRING.md` 与 `SYSCFG_GUIDE.md` 引脚号已过时，**切勿参照**（见文末"过时文档勘误"）。
> 接线时**只看本表**，与 `.c` 源码里的 `MOTOR_*_PIN` 宏完全对应。

---

## 一、TB6612 电机驱动

| TB6612 | MSPM0 引脚 | 代码符号 | 功能 |
|--------|-----------|----------|------|
| **PWMA** | **PA29** | `MotorPWM_Left` / TIMG6 CCP0 | 左电机 PWM |
| **AIN1** | **PA12** | `MOTOR_AIN1` | 左电机 方向 |
| **AIN2** | **PA13** | `MOTOR_AIN2` | 左电机 方向 |
| **PWMB** | **PA7**  | `MotorPWM_Right` / TIMG8 CCP0 | 右电机 PWM |
| **BIN1** | **PB0**  | `MOTOR_BIN1` | 右电机 方向 |
| **BIN2** | **PB1**  | `MOTOR_BIN2` | 右电机 方向 |
| **STBY** | **PB12** | `MOTOR_STBY` | 待机使能（高有效，启动时拉高） |
| VCC | 3.3V | — | 逻辑电源 |
| VM  | 电池 + | 7.2~12V | 电机电源 |
| GND  | GND | — | 公共地（须与 MSPM0 共地） |

PWM 参数：Period = 1600，20 kHz，Edge-aligned，INIT_VAL_LOW。
占空比方向：`CC=1600 → 0% duty`，`CC=0 → 100% duty`（见 `motor.c`）。

---

## 二、编码器（MG513，330 PPR）

| 编码器线 | MSPM0 引脚 | 代码符号 | 说明 |
|----------|-----------|----------|------|
| 左 A 相 | **PB18** | `ENC_LEFT_A` | **上升沿中断**（GROUP2_IRQHandler）|
| 左 B 相 | **PB17** | `ENC_LEFT_B` | 中断里读电平判方向 |
| 右 A 相 | **PB21** | `ENC_RIGHT_A` | **上升沿中断**（GROUP2_IRQHandler）|
| 右 B 相 | **PB22** | `ENC_RIGHT_B` | 中断里读电平判方向 |

- PB18/PB21/PB17/PB22 属于 PORTB 的 **Upper 段**（Pin ≥ 16），中断走 `GROUP2_IRQHandler`。
- 方向判定：A 相上升沿时，B 相=HIGH → 正转(count++)，B 相=LOW → 反转(count--)（见 `system.c:84`）。
- 编码器中断由 `encoder_interrupt_init()`（在 `system.c`）手动使能，**不在 SysConfig 自动使能**。

---

## 三、12 路灰度传感器

> **重要：传感器实际通过 UART 通信，不走 GPIO 直读。**

| 项 | 配置 |
|----|------|
| 通信方式 | **UART1**，115200 8N1 |
| RX（收传感器）| **PB7** |
| TX（发遥测） | **PB6** |
| 协议 | `#` + 12 字节(`'0'`=白 / `'1'`=黑) + `!`，每帧 14 字节，传感器主动发送 |
| 解析入口 | `sensor_feed_byte()`（`sensor.c`），由 UART1 RX 中断逐字节喂入 |

⚠️ `.syscfg` 中仍保留 `SENSOR_S1..S11` 共 11 个 GPIO 输入（PA15/16/17/24/25/26/27/0/28/1/31），**但这些 GPIO 当前没有任何代码读取**——是历史遗留配置，不影响运行。传感器接线**只需接 PB7(RX)**，无需接这 11 个 GPIO。

---

## 四、OLED 显示（SSD1306）

| 项 | 配置 |
|----|------|
| 通信方式 | 软件 I2C（不占硬件 I2C，避免与 UART 冲突）|
| SDA | **PA10** |
| SCL | **PA11** |
| 地址 | 0x3C |

> MPU6050 复用同一组软件 I2C（PA10/PA11）。当前 `mpu6050_init()` 已调用，但读数函数未使用。

---

## 五、按键

| 项 | 配置 |
|----|------|
| 引脚 | **PB16** |
| 内部上拉 | 是（SysConfig PULL_UP）|
| 电平 | 释放=HIGH，按下=GND（`button_is_down()` 读到 0 即按下）|
| 功能 | 短按切圈数 1~5；长按 1s 进入标定模式 |

---

## 六、完整引脚速查表

```
┌─ TB6612 电机 ─────────────────────────────┐
│  左: PA29=PWMA  PA12=AIN1  PA13=AIN2      │
│  右: PA7 =PWMB  PB0 =BIN1  PB1 =BIN2      │
│  STBY: PB12                                │
├─ 编码器 (PORTB Upper, GROUP2 中断) ────────┤
│  左: PB18=A  PB17=B                        │
│  右: PB21=A  PB22=B                        │
├─ UART1 (传感器 RX + 遥测 TX) ──────────────┤
│  PB6=TX   PB7=RX   115200                  │
├─ OLED / MPU6050 (软件 I2C) ────────────────┤
│  PA10=SDA  PA11=SCL                        │
├─ 按键 ─────────────────────────────────────┤
│  PB16 (内部上拉, 按下=GND)                  │
├─ 调试 SWD ─────────────────────────────────┤
│  PA20=SWCLK  PA19=SWDIO                    │
└────────────────────────────────────────────┘
```

---

## 七、过时文档勘误（勿用）

以下两份文档的引脚号**已过时**，与 `.syscfg` 不符，**请勿作为接线依据**：

| 信号 | `.syscfg`（正确） | 旧 `WIRING.md`（错） | `SYSCFG_GUIDE.md`（错） |
|------|----------|-------------|-------------------|
| 左 PWM | PA29 / TIMG6 | ❌ PA5 / TIMG0 | ❌ PA5 / TIMG0 |
| 右 PWM | PA7 / TIMG8 | ✅ PA7 / TIMG8 | ❌ PA6 / TIMG0 |
| BIN1 | PB0 | ✅ PB0 | ❌ PA14 |
| BIN2 | PB1 | ✅ PB1 | ❌ PA15 |
| STBY | PB12 | ✅ PB12 | ❌ PB1 |
| 左编码 A/B | PB18 / PB17 | ❌ PA10 / PA11 | ❌ PA10 / PA11 |
| 右编码 A/B | PB21 / PB22 | ❌ PB10 / PB11 | ❌ PB6 / PB7 |

> `SYSCFG_GUIDE.md` 误差最大（PWM 定时器、方向引脚、编码器全错），照其接线小车不会正常运转。
> 完整权威配置请以本文档 + `empty.syscfg` 为准。
