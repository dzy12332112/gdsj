# CH340C USART3 烧录
将 flash_uart.bat 放在 guangdiansheji.ioc 所在目录（已放好），与 MDK-ARM 同级。使用本机 Keil 和 STM32CubeProgrammer 2.20.0。
1. 架空车轮，主板独立供电，插入 CH340C 的 Type-C 数据线。关闭串口助手和其他占用设备的程序，保存工程。
2. 双击 flash_uart.bat，等待 Keil 重新编译。脚本检测当前 CH340，多个设备时请输入准确的 COM 编号。
3. 按提示设 BOOT0=1、BOOT1=0，按 RESET，确认端口后输入 Y 回车。保持连接至写入和校验结束。无需 ST-Link。
4. 仅在校验成功后恢复 BOOT0=0 并复位。full1 默认上电静止。先关闭运动指令源，检查反馈中的 fw=full1、fault=0 和 ccr=0/0/0。调试串口正常运行时为115200 8N1，内置引导程序为115200 8E1。
5. 找不到 CH340 或串口消失请检查 USB 数据线、USB 口、主板电源和驱动。能打开但无响应时检查 BOOT 电平、复位、共地及 TXD→PB11、RXD→PB10。禁止在写入时断电。
日志在 MDK-ARM 下的 uart_build.log 和 uart_flash.log。命令行执行 flash_uart.bat --check 可只编译、检查 HEX 和端口，不会写入。

