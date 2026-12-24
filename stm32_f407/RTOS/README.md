# MPU6050 的 FreeRTOS 采样

本版本只修改 STM32F407 的任务调度和 IMU 访问方式，采集量仍为 MPU6050 的 Z 轴角速度。尚未上板验证。通信超时和轮速异常只上报，断联保持最后有效速度。

## 编译

Keil 只使用原工程 [guangdiansheji.uvprojx](../MDK-ARM/guangdiansheji.uvprojx)。目标 `guangdiansheji` 已启用 `IMU_FREERTOS=1`，保留 ARM Compiler 5 和原下载器配置。执行 Rebuild 后生成 `MDK-ARM/guangdiansheji/guangdiansheji.hex`。HAL 配置中的 `USE_RTOS` 保持 0。

在 stm32_f407 目录使用 GCC 时，`pwsh -File ./build.ps1 -ImuRtos` 生成 `build/car_imu_rtos.hex`。不带参数运行保留原主循环，输出 `build/car.hex`。

## 调度与失效处理

- 采样任务优先级 3，按 5 ms 周期调度。I²C1 事件和错误中断在优先级 6 通知任务。总线忙时让出一个节拍再检查。启动传输后最多等待四个节拍，超时清理中断和外设状态。等待时串口任务（优先级 2）和电量显示任务（优先级 1）可以执行。
- 原 SysTick 仍维护 HAL 毫秒时基和每 10 ms 一次的底盘控制。控制中断只读最新缓存，样本超过 30 ms 失效后使用编码器估计角速度。连续三次采样失败会进入 IMU 错误状态，本次上电期间保持编码器回退，不在行驶中重新校准。
- 上电探测后仍需静止完成零偏校准。调度不能修复断线、供电异常或持续低电平。设备没有就绪时不能据此声称达到 200 Hz。

## 静止验收

先保持驱动电源断开或车轮可靠悬空，车身静止。用 115200 8N1 只读观察原串口的 D 帧，无需发送运动指令。校准完成后记录至少 30 秒，检查 `V` 和 `ccr` 均为零，并检查下列字段。

| 字段 | 含义 |
|---|---|
| `rtos=1` | 确认已运行此试验版 |
| `imu=2` | IMU 数据有效。1 表示校准中，3 表示失效 |
| `izn` | 校准后发布的有效角速度样本累计数 |
| `izage` | 最近一次有效发布距今的毫秒数。无有效数据时为 4294967295 |
| `izmax` | 本次启动以来，相邻两次有效发布的最大间隔，单位为毫秒 |
| `izto` | I²C1 等待完成通知的超时次数，包含启动阶段。总线忙或收到错误回调不计入此项 |
| `oledbusy` | OLED 总线忙导致跳过访问的次数 |

对同一次上电、校准后的两帧，按 `1000 × Δizn / Δup` 估算发布频率，目标约为 200 Hz。串口仍约 20 Hz，常见相邻帧的 `izn` 相差约 10。关注 `izto` 是否持续增长、`izmax` 是否超过 30 ms，以及每两秒一次的 `why=6` 是否仍出现。串口间隔与 IMU 发布间隔应分开判断。

## 依赖

内核来自本机 STM32Cube_FW_F4_V1.28.3 随附的 [FreeRTOS V10.3.1 源代码及许可证](../Middlewares/FreeRTOS/LICENSE)。调度与通知接口见 [FreeRTOS task.h](https://github.com/FreeRTOS/FreeRTOS-Kernel/blob/V10.3.1-kernel-only/include/task.h)，I²C 中断收发使用工程随附的 [STM32F4 HAL 驱动](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c)。
