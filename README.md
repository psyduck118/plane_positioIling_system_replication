# OPS-9复刻项目

#### 本项目仅为学习参考



  最开始在做智能车的时候了解到惯性导航的方法。用惯性导航可以在无视觉的情况下实现打点跑图，不过误差容易累积，对传感器的精度要求较高，对算法也有较高的要求。后来了解到东北大学Action的平面定位系统，很厉害，很有意思，但是成品较贵，于是跟着东大的论文试着复刻了一版较低成本的编码轮。



#### 1.实物图

<img src="./image_of_markdown/复刻编码论实物图 (1).jpg" style="zoom:10%;"/>

<img src="./image_of_markdown/复刻编码论实物图 (2).jpg" alt="复刻编码论实物图 (2)" style="zoom:10%;" />

<img src="./image_of_markdown/复刻编码论实物图 (3).jpg" alt="复刻编码论实物图 (3)" style="zoom:10%;" />

<img src="./image_of_markdown/复刻编码论实物图 (4).jpg" alt="复刻编码论实物图 (4)" style="zoom:10%;" />

#### 2.Solidwork模型

<img src="./image_of_markdown/Solidwork模型 (3).png" style="zoom:50%;" />

<img src="./image_of_markdown/Solidwork模型 (1).png" style="zoom:50%;" />

<img src="./image_of_markdown/Solidwork模型 (2).png" alt="Solidwork模型 (2)" style="zoom:50%;" />

<img src="./image_of_markdown/Solidwork模型 (4).png" alt="Solidwork模型 (4)" style="zoom:50%;" />

#### 3.硬件电路

##### (1)编码器AS5045

<img src="./image_of_markdown/编码器PCB.png" style="zoom:50%;" />

##### (2)主板

<img src="./image_of_markdown/主板PCB.png" style="zoom:50%;" />

#### 4.软件部分

##### (1)陀螺仪滤波及误差补偿

1.未进行滤波补偿的陀螺仪输出【静止下】

![](./image_of_markdown/静止下的原始陀螺仪输出.png)

2.进行滤波补偿后的陀螺仪输出【静止下】(Yaw,Pitch,Roll轴基本上是重合的)

![校正后，静止下的陀螺仪输出](./image_of_markdown/校正后，静止下的陀螺仪输出.png)

##### (2)陀螺仪与编码器数据融合处理

粗略的轨迹绘制(后续还需要改进，将坐标系矫正)

<img src="./image_of_markdown/粗略的轨迹绘制.png" style="zoom:75%;" />

#### 5.日志

2026.12.8 第一次上传初始版本，后续还有很多优化空间:(1)机械部分:可以增加编码轮的重量。更换k值更大的弹簧，使编码轮运行时尽量地紧贴地面。另外还可以优化轴承配合部分，提高磁铁与编码器的对中性准确度，减小编码器的误差  (2)硬件部分，可以更换不同型号的磁编码器，磁编码器PCB设计还可以优化，减小干扰。进行数据处理的主板可以进一步优化，例如增加加热电路以处理温漂。可以将串口改为RS232，电路还可以进一步做得更小巧。(3)软件部分完成程度较低，之后会继续完善。
