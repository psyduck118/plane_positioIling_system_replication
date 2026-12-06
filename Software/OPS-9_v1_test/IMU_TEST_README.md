# 主板 IMU 串口测试

在 `User/Tests/ops9_test_mode.h` 中选择 `OPS9_TEST_IMU_RAW` 可直接读取 IMU 寄存器和六轴数据，用于核对芯片通信及原始数据。

## 原始数据测试

1. 用 Keil 打开 `MDK-ARM/OPS-9_v1_test.uvprojx`，Rebuild 后下载。打开 VOFA+ 的串口接收窗口，设置 **115200、8N1、无流控**，再复位主板以捕获启动日志。
2. 查看 `[IMU]` 启动日志。成功时应看到 `ID[1F]=A1/A1` 和 `Config readback OK`。在 VOFA+ 选择 **FireWater**，将通道 0、1、2 加到曲线控件。
3. 主板平放静止几秒，观察三轴角速度接近静止基线，加速度合量约为 1 g。然后依次绕 IMU 的 X、Y、Z 轴转动，观察对应角速度明显变化。沿相反方向转回时偏离基线的方向应相反，停稳后回到基线附近。

数据格式示例为 `imu:0.122,-0.244,0.061,0.003,-0.008,0.998,1,0`。

| VOFA+ 通道 | 数据 |
| --- | --- |
| 0–2 | X/Y/Z 三轴角速度，单位 °/s |
| 3–5 | X/Y/Z 三轴加速度，单位 g |
| 6 | 成功读取次数 |
| 7 | 六轴原始字全为零或全为 `0xFFFF` 的次数 |

芯片 ID 和配置读回正常、数据帧持续更新、三个轴均随转动响应，才算通过这次基础验证。若 `ID[1F]` 持续为 `00` 或 `FF`，记录完整启动日志以排查 SPI 或供电。若提示 `ID[75]=47`，核对实装芯片料号与所用寄存器表。若配置成功但通道 7 持续增加，或转动时角速度完全不响应，保留日志及曲线用于排查采样。

## BSP 诊断模式参考

以下为旧式文本诊断。需要连同编码器回显测试时，在 `User/Tests/ops9_test_mode.h` 中选择 `OPS9_TEST_BSP_DIAGNOSTICS`，再按下文打开 IMU 开关。VOFA+ Cube 的操作见 [姿态测试](IMU_ATTITUDE_TEST_README.md)。

## 本程序采用的资料

依据工作区 `PCB/ICM42688.pdf` 中的 TOKMAS 寄存器表：

- CHIP_ID：地址 `0x1F`，预期 `0xA1`。
- 数据从 `0x00` 开始，依次是加速度 XYZ、角速度 XYZ；每轴低字节在前。
- 这份资料与常见 TDK ICM-42688-P 的寄存器表不同，不能混用驱动。
- 程序先连续两次读取 ID，匹配后才写初始化寄存器。未知 ID 只打印诊断，不写配置。
- 初始化按手册第 12、14 页流程；访问 `0xD1` 时通过 `0x7F` 切换页。

## 工程中的位置

- `User/BSP/ICM42688` 封装寄存器初始化和数据转换，`User/BSP/Board` 实现 SPI 事务。
- `User/Tests/bsp_test.c` 保存测试流程。将其中的 `IMU_TEST_ENABLED` 改为 `1` 并重新编译即可显示 IMU 日志。
- SPI1：PA5 SCK、PA6 MISO、PA7 MOSI，Mode 0，8 位，MSB 优先，软件片选 PA4。
- SPI1 时钟：84 MHz / 64 = 1.3125 MHz。原 /2 得到 42 MHz，超出所附资料的 SPI 上限。
- IMU：加速度 ±2g，角速度 ±500°/s，传感器 ODR 110 Hz，低通约 44 Hz。
- IMU 任务栈为 512 words（2048 字节）。
- 串口由互斥锁保护，避免 IMU 日志和原来的串口回显同时发送。
- LED 继续闪烁；INT1/INT2 此测试不使用；没有启用 FIFO、DMA 或姿态解算。

## 烧录与观察

1. 用 Keil 打开 `MDK-ARM/OPS-9_v1_test.uvprojx`，Build 后通过 ST-LINK Download。
2. 串口助手选择正确 COM，115200 波特率、8 数据位、无校验、1 停止位、无流控；使用文本接收。
3. 板上 PA9/TX 接 USB-TTL 的 RX，PA10/RX 接 USB-TTL 的 TX，并共地。适配器使用 3.3V TTL 电平。
4. 打开串口，再按主板复位键。上电初始化完成后应出现以下信息：

```text
[IMU] ID[1F]=A1/A1, Config readback OK: +/-2g, +/-500dps, ODR=110Hz
```

下面只是数据格式示例，不是实测结果：

```text
[IMU] n=1 A_mg(X,Y,Z)=3,-8,998 G_mdps(X,Y,Z)=122,-244,61
```

`A_mg` 是三轴加速度，1000 表示 1g；`G_mdps` 是三轴角速度，1000 表示 1°/s。
使用整数打印，不依赖浮点 printf。串口约每 200ms 显示最新值，不记录传感器的每个采样点。

## 如何判断

- 静止放置：角速度应接近 0，允许存在零偏和噪声；加速度向量模长应接近 1000mg。
- 缓慢翻转主板：对应轴的重力分量和符号应改变，哪个轴接近 ±1000 取决于安装方向。
- 绕各轴转动：对应角速度应明显变化，停止后回到零附近。角速度不是转过的角度。
- 正常打印只能初步验证 SPI、寄存器配置及六轴响应，不能代替完整精度标定或芯片内建自检。

## 失败信息

- `Unsupported ID`：报告 `0x1F` 的两次读值，同时读取 `0x75` 提供型号排查线索。应核对实物丝印与供应商资料；如果 `0x75=0x47`，需要进一步核对是否应采用 TDK 驱动，不能直接断言板子损坏。
- ID 总是 `00`、`FF` 或不稳定：优先检查传感器供电、地、片选、SPI 连线和焊接。
- `Config mismatch`：配置写入后读回不符，日志包含寄存器、读值和预期值；重点核对 MOSI/片选、型号和手册。
- `SPI ... FAILED`：HAL 传输失败；可在 Keil 观察 `imuErrorCount` 和 HAL SPI 错误。
- 数据始终全零或完全不随转动变化：不能因出现 `Config readback OK` 就认定传感器正常，需要继续检查工作模式、实物型号和响应。
- 如果只收到 USART1 启动文字，检查 Keil 是否下载了最新程序，再提供复位后的完整串口日志。

Keil 可观察 `imuChipId`、`imuReadCount`、`imuErrorCount`，以及 `bsp_debug_uart` 中的串口计数。

## 已做的验证

使用本机 Keil ARMCC 5.06 编译、链接并生成 HEX：0 errors，0 warnings。
编译日志为 `MDK-ARM/imu-test-build.log`。尚未执行实板烧录或采集实测数据。

以后重新生成代码时，确认 CubeMX 保留 USER CODE，SPI1 分频为 /64，USART1 global interrupt 开启，imuTestTask 栈为 512 words。
