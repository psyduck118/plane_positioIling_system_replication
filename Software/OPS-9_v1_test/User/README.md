# OPS-9 V1 BSP

```text
User/
├── BSP/
│   ├── Board/       OPS-9 V1 引脚、SPI 事务、微秒延时和共享 SSI 总线
│   ├── UART/        STM32 HAL 串口收发
│   ├── AS5045/      AS5045B 的 SSI 时序、帧解析和角度换算
│   └── ICM42688/    项目配套 IMU 的初始化、六轴读取和单位换算
├── Algorithm/     陀螺仪误差补偿、四元数姿态解算、平面坐标推算
├── APP/           OPS-9 采样、位姿更新、串口发布及参数配置
└── Tests/         姿态、编码器标定和 BSP 上板诊断
```

CubeMX 的 `Core` 初始化外设并创建任务。调度器启动前，`main.c` 调用 `BSP_Board_Init` 绑定已有外设句柄。USART1 的 HAL 回调也从 `main.c` 转发给 BSP。Keil 工程已添加源文件组和头文件搜索路径。重新生成 CubeMX 工程后，检查这些 Keil 条目和 `main.c` 的 USER CODE 区。

## 串口

- V1 使用 USART1，PA9/TX、PA10/RX，115200、8N1、无流控。
- `BSP_UART_Read` 由一个任务从中断接收缓冲区取数据。256 字节环形缓冲区可存 255 字节，满时丢弃新字节并增加 `rx_overflows`。
- `BSP_UART_Write` 在任务中阻塞发送，多任务共用发送互斥锁。`timeout_ms` 用于 HAL 发送，任务获取互斥锁时等待当前发送结束。
- 在 Keil 可查看 `bsp_debug_uart` 的接收、溢出、错误、重新挂接失败和发送错误计数。USART 中断由 CubeMX 配置。

## AS5045B

- V1 的 X 片选为 PB12，Y 片选为 PB0，两路共用 PB13/CLK 和 PB14/DO。`BSP_Board_EncoderRead` 用同一互斥锁保护每次 SSI 事务。
- `BSP_Board_EncoderRead` 返回 `true` 表示已读取一帧。使用角度前检查 `sample.valid`。帧包含 12 位角度码、OCF、COF、LIN、MagINC、MagDEC 和偶校验。MagINC/MagDEC 随采样返回，当前有效性规则依据全零或全一帧、偶校验、OCF、COF、LIN。
- 移植时保留 `as5045.c/.h`，提供片选、时钟、数据输入和微秒延时回调。GPIO 初始化时将 CLK 和各路片选置高，共享总线时由调用方串行化访问。STM32F401 上的 DWT 延时位于 `Board`，其他 MCU 可使用硬件定时器。

## ICM42688

- V1 使用 SPI1，PA4/CS、PA5/SCK、PA6/MISO、PA7/MOSI，Mode 0，时钟 1.3125 MHz。驱动依据项目配套的 TOKMAS 寄存器表，要求两次读到 `CHIP_ID(0x1F) = 0xA1`。TDK 寄存器版本需要对应的器件驱动。
- 在同一采样任务中先调用 `ICM42688_Init`，成功后调用 `ICM42688_Read`。读取返回有符号三轴加速度和三轴角速度原始值，量程为 ±2 g、±500 °/s，传感器输出速率为 110 Hz。换算函数分别返回 mg 和千分之一度每秒。
- 移植时保留 `icm42688.c/.h`，提供寄存器连续读取、单寄存器写入和毫秒延时回调。板级 SPI 回调负责在一次事务内保持 CS 有效。同一器件的初始化和读取由一个任务管理，或由调用方加锁。

## 上板测试

在 Keil 打开 `MDK-ARM/OPS-9_v1_test.uvprojx`，执行 Rebuild 后下载。用 `User/Tests/ops9_test_mode.h` 中的 `OPS9_TEST_MODE` 选择模式。

- `OPS9_TEST_PLANAR_POSE` 为默认模式，输出 [VOFA+ 平面航迹数据](../PLANAR_POSE_TEST_README.md)。
- `OPS9_TEST_IMU_ATTITUDE` 输出 [VOFA+ Cube 姿态数据](../IMU_ATTITUDE_TEST_README.md)。
- `OPS9_TEST_IMU_RAW` 用于 [IMU 芯片 ID 与原始数据诊断](../IMU_TEST_README.md)。
- `OPS9_TEST_ENCODER_CALIBRATION` 运行 [VOFA+ 编码器标定测试](../ENCODER_CALIBRATION_README.md)。
- `OPS9_TEST_BSP_DIAGNOSTICS` 运行串口回显和 X/Y 编码器诊断。此模式下，将 `User/Tests/bsp_test.c` 的 `IMU_TEST_ENABLED` 改为 `1` 可查看 IMU 原始数据诊断。

APP 的采样与姿态诊断共用一条数据链，位姿模式增加双编码器及航向融合坐标推算。论文使用 5 ms 周期，本工程依据实装 IMU 的 110 Hz 配置采用约 10 ms 更新周期。
