# SysConfig 配置清单 — ⚠️ 已过时（勿直接照用）

> **本文件内容已严重过时，与当前 `empty.syscfg` 不一致。**
>
> 此文档中给出的引脚号（PWM 定时器 TIMG0、BIN1/BIN2=PA14/PA15、STBY=PB1、编码器 PA10/PA11/PB6/PB7 等）
> **全部与实际配置不符**。若照此文档在 SysConfig 中配置或接线，小车将无法正常运转。
>
> ✅ **正确做法：**
> - 接线请看 **`WIRING.md`**（权威单一事实源，与 `empty.syscfg` 一致）。
> - 需要查看当前真实 SysConfig 配置，直接打开 `empty.syscfg`，或在 CCS Theia 中双击该文件以图形方式查看。
>
> 本文件仅作历史记录保留，不再维护。
>

---

## 当前实际配置摘要（来自 `empty.syscfg`，以此为准）

| 模块 | 实际配置 |
|------|----------|
| 电机方向 AIN1/AIN2 | PA12 / PA13 |
| 电机方向 BIN1/BIN2 | PB0 / PB1 |
| 电机 STBY | PB12（Output High） |
| 左 PWM | **TIMG6 / PA29**（`MotorPWM_Left`，Period=1600，20kHz） |
| 右 PWM | **TIMG8 / PA7**（`MotorPWM_Right`，Period=1600，20kHz） |
| 编码器 左 A/B | PB18 / PB17（PORTB Upper，GROUP2 中断） |
| 编码器 右 A/B | PB21 / PB22 |
| 按键 | PB16（内部上拉，Input） |
| UART1 | PB6=TX / PB7=RX，115200（`PID_UART`） |
| 传感器 | **实际走 UART1，非 GPIO**（`.syscfg` 中残留的 SENSOR GPIO 未被代码使用） |
| OLED / MPU6050 | 软件 I2C，PA10=SDA / PA11=SCL（由代码直接操作 GPIO，非 SysConfig 模块） |

> 注：PWM 与编码器的定时器/中断细节在 `.syscfg` 中通过 `$suggestSolution` 固定（左=TIMG6、右=TIMG8），
> 与本文件下方过时表格里的 TIMG0/TIMG12 等均不一致。

---

<!--
  ========== 以下为过时内容，仅作历史记录，切勿照用 ==========
-->

## （已过时）原始清单 — 错误对照

> 下面这张表是本文档的原始版本，**引脚号多数错误**，保留仅为说明"为什么不能用它"。

| 模块 | 本表（错） | 实际 `.syscfg`（对） |
|------|-----------|----------------------|
| Motor_AIN1 | PA12 | PA12 ✅ |
| Motor_AIN2 | PA13 | PA13 ✅ |
| Motor_BIN1 | PA14 | ❌ 实际 PB0 |
| Motor_BIN2 | PA15 | ❌ 实际 PB1 |
| Motor_STBY | PB1 | ❌ 实际 PB12 |
| Enc_LeftA | PA10 IntRise | ❌ 实际 PB18 |
| Enc_LeftB | PA11 | ❌ 实际 PB17 |
| Enc_RightA | PB6 IntRise | ❌ 实际 PB21 |
| Enc_RightB | PB7 | ❌ 实际 PB22 |
| PWM | TIMG0 PA5/PA6 | ❌ 实际 TIMG6 PA29 / TIMG8 PA7 |
| CtrlTimer | TIMG12 | （TIMG12 控制定时器配置存在，但当前 main.c 未启用 `control_timer_init()`） |
| Sensor_S0~S11 | PA16~PA29, PB2~PB3 | 实际传感器走 UART，这些 GPIO 未被代码使用 |
