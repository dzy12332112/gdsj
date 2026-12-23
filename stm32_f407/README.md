# STM32F407VET6 三轮全向底盘
BOOT_TEST=1 时上电等待校准后执行四段定位，中间点不驻停。fault 仅报警。串口断联或节点退出仍保持最后速度，退出前请发送 V,0,0,0 换行帧并确认停车。架空调试，准备独立断电开关。
## 接线与标定
- L298N 两块驱动板 ENA/ENB 按接线保持使能，逻辑共地。PD0~7 和 PE8 输出低，不参与换向。使能常开时建议在驱动输入加下拉，避免复位期间悬空。
- 正/反/编码器分别是 PE9/PB14/PA0+PA1、PE11/PB15/PA6+PA7、PE14/PB9/PC6+PC7。PE13、PB8、PD12/13 备用。TIM9 舵机50Hz仅初始化。检查I2C及开漏编码器有适当外部上拉。
- HSI 16MHz，两个APB均不分频。TIM1/10/11/12 PSC=0 ARR=1599。编码器TI12四倍频，ARR=65535。首次运行用示波器核对10 kHz。SWD保留。
- 修改 Core/Inc/config.h，默认轮半径32.5mm、底盘半径130mm、减速比30、CPR=44均为示例。若已知轮轴一圈总计数，则CPR直接写总数、GEAR填1。轮1默认在车头，轮2、3逆时针排列，驱动方向为逆时针切向。先断驱动手动正转各轮核对ENC_SIGNS，再低占空比核对MOTOR_SIGNS，最后整定每轮PID。反馈反向会使输出饱和。默认前进时轮1目标0、轮2负、轮3正。
## 串口
USART2 PA2 TX / PA3 RX 接3.3V TTL上位机 RX/TX 并共地。115200 8N1。例 V,0.20,0.00,0.00 加LF结束。20Hz返回 O,vx,vy,wz，单位m/s、m/s、rad/s。USART3 PB10/PB11 接CH340C，同波特率，每轮依次为目标RPM、实际RPM、带符号PWM百分比、最近10ms编码器增量。ROS采用X前、Y左、逆时针为正。
## 编译
保留 EWARM/Project.eww。Windows PowerShell 在工程根目录执行 ./build.ps1，使用 STM32CubeIDE 的 ARM GCC 或 PATH 中的 arm-none-eabi-gcc。输出 build/car.hex，适配512KB Flash。CubeMX重新生成时保留USER CODE，并检查EWARM工程内五个自定义源文件是否仍在。
## ROS 1 Noetic
安装 python3-serial，复制 ../jetson_nano/ros/omni_chassis 到 catkin 工作区 src 下，在工作区根目录执行
```bash
chmod +x src/omni_chassis/scripts/chassis_node.py
catkin_make
source devel/setup.bash
rosrun omni_chassis chassis_node.py _port:=/dev/ttyUSB0
```
先启动 roscore，设备名改为 USART2 对应的适配器。持续运动需周期发布 /cmd_vel，推荐20Hz。节点不重发旧命令。只启动节点不会取消上电测试，请提前关闭测试宏或发送零速度。/odom 为轮速积分，没有融合IMU或发布TF。
