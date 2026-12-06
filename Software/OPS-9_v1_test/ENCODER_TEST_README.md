# AS5045B X/Y 双编码器测试

本文说明 BSP 诊断模式。将 `User/Tests/ops9_test_mode.h` 中的 `OPS9_TEST_MODE` 设为 `OPS9_TEST_BSP_DIAGNOSTICS` 并重新编译，即可运行本文的诊断流程。脉冲数与位移换算见 [VOFA+ 编码器标定测试](ENCODER_CALIBRATION_README.md)。

## 当前版本：双通道测试

以下本节替代后文旧版单Y通道说明中的通道选择和磁场警告行为。

- 现在一个任务先读X、再读Y，然后分别打印 `[ENC-X]`、`[ENC-Y]`；每轮读取后等待200ms。不是严格同时采样。
- X片选PB12、Y片选PB0，共用PB13时钟和PB14数据。每帧开始先释放两路片选，再仅选中一路，结束后释放。
- 本轮不再打印FIELD_WARNING；MI/MD仍显示但不影响测试。保留OCF、COF、LIN、偶校验和全零/全一帧检查。OK不代表磁场和精度合格。
- 两路独立统计n和err，一路无效仍继续读取另一轴。
- 所有encoder开头的诊断变量均改为双元素数组：`[0]`表示X，`[1]`表示Y。
- IMU仍停用，LED与串口回显保留。无需重新生成CubeMX代码。
- 验收：先静止，再只转X、只转Y，最后同时缓慢转动。应只有被转动的轴明显变化，两路P=OK、valid=1，err不持续增加。
- X主板接口与编码器端1/3脚功能相反：主板1(CS)接编码器3，主板2(CLK)接编码器2，主板3(DO)接编码器1；两板共地。供电仍按已核对方案，不能将5V接回主板3V3。
- 驱动位于 `User/BSP/AS5045`，引脚与延时由 `User/BSP/Board` 适配。迁移和测试入口见 `User/README.md`。

## 旧版字段与测试参考

## 运行

用 Keil 打开 MDK-ARM/OPS-9_v1_test.uvprojx，编译并通过 ST-LINK 下载。
串口使用 USART1，115200、8N1、无流控、文本显示；先打开串口再复位。
本轮仅启动编码器测试输出、LED 闪烁和串口回显。IMU 任务等待运行开关，旧代码保留。
将 `User/Tests/bsp_test.c` 的 `IMU_TEST_ENABLED` 改成 `1` 并重新编译，可同时运行 IMU 测试。

Y 口：PB0=CSn、PB13=CLK、PB14=DO。PB12 的 X 片选始终为高。
根据两张原理图，Y 口与编码器的信号针序为 1=DO、2=CLK、3=CSn、5=GND。
但主板接口 4 脚为 3V3，编码器接口 4 脚为进入板载稳压器的 5V。
请按已核对的供电方案连接，不能将外部 5V 接回主板的 3V3。
原理图 U3 标注 TPS73230，需核对实装稳压器及芯片供电实测值。

## 串口字段

示例仅说明格式，不代表实测：

```text
[ENC-Y] n=1 frame=10020 raw=1024 deg=90.000 OCF=1 COF=0 LIN=0 MI=0 MD=0 P=OK valid=1 OK err=0
```

- n：累计读取帧数，约每 200ms 读取并输出一帧。
- frame：完整 18 位帧的十六进制值，便于排查时序/接线问题。
- raw：12 位角度码，0..4095。deg=raw*360/4096，范围 0..359.912 度。
- 小数显示三位不表示千分之一度精度；每码约 0.0879 度。
- OCF=1：芯片上电偏移补偿完成。
- COF=0：没有 CORDIC 溢出标志。COF=1 时不能采信角度。
- LIN=0：没有线性度报警。本测试将 LIN=1 也标记为无效供排查。
- MI/MD：磁场状态位 MagINC/MagDEC。两者同时为 1 时给出 FIELD_WARNING；其具体含义受芯片 OTP 磁场比较模式影响，不能简单解释成转动方向。
- P=OK：18 位（含末位校验位）的偶校验通过。
- valid=1：非全零/全一帧，校验通过，OCF=1、COF=0、LIN=0。
- valid=0 时 raw/deg 仍显示用于诊断，但不能作为有效角度。
- err：累计无效帧数；不是所有磁场警告的计数。FIELD_WARNING 可与 valid=1 并存，提示仍需检查磁铁位置/强度。

## 测试步骤

1. 静止：有效角度应基本稳定，允许边界处小幅抖动。
2. 缓慢转动磁铁一圈：角度应随转动变化；跨越零点时 359.x 与 0.x 之间跳变正常。
3. 反向转动：角度变化方向应反转。初始零点任意，本程序不烧写 OTP 或改变零位。
4. 检查全圈 OCF/COF/LIN/MI/MD/P；仅数字变化不足以证明磁铁安装正确。
5. 本测试约 5Hz 读取，用于慢速检查，不用于高速转速测量或可靠多圈计数。

## 错误提示

- LINE_OR_POWER：全零或全一帧。检查传感器电源、共地、DO、CS 和 CLK；不是确定的损坏诊断。
- PARITY_FAIL：偶校验失败，检查接线、信号质量和 SSI 时序。
- NOT_READY：OCF=0，上电补偿尚未完成或数据异常。
- CORDIC_ERROR：COF=1，检查磁铁位置、距离、磁场及供电。
- MAGNET_ALIGNMENT：LIN=1，存在精度报警，需要检查磁场和安装。
- FIELD_WARNING：MI=MD=1，磁场相关提示；结合 LIN 和实际芯片配置判断。

Keil Watch：encoderReadCount、encoderErrorCount、encoderParityErrorCount、encoderLastFrame、encoderSampleValid、encoderLastValidAngle。
最后有效角度在无效帧期间保持旧值，必须同时看 encoderSampleValid，避免误认成当前值。

## 实现与验证范围

main.c USER CODE 区域中的 EncoderReadY 使用 GPIO 模拟 SSI。CLK 空闲高，CSn 拉低后等待，
首个下降沿锁存数据，之后各上升沿输出一位，等待后采样 DO，共 18 位。
最短半周期设置为 2us，HAL 调用和中断会延长实际周期。依据 PCB/AS5045.pdf 第 12、14、15 页。
用 Cortex-M4 DWT 计数器提供微秒延时，不使用毫秒 osDelay 生成位时钟，也不关闭串口中断。
沿用串口发送互斥锁，防止任务之间同时调用 HAL_UART_Transmit。
已进行 Keil 编译及主机端解码/校验测试；真实 GPIO 时序、电压和磁场效果需上板验证。
