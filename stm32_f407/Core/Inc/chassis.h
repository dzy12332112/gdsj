#pragma once
#include <stdint.h>
typedef struct {float x,y,w;} Twist;
typedef struct {
 uint32_t dt_us; // TIM5实测速度采样周期
 unsigned fault; // 4..6: sustained low signed speed on M1..M3
 unsigned rolling; // zero command: bits 0..2 until each encoder settles
 unsigned imu; // 0未检测到/关闭，1校准中，2正常，3异常
 float gyro_z; // 校准后的Z轴角速度 rad/s
 Twist actual; // 车体速度，m/s、rad/s
 float pos_x,pos_y,yaw; // 相对上电坐标系的位置(m)和航向(rad)
 float target[3],rpm[3],duty[3];
 float pulse_peak[3]; // 当前或上一次定时脉冲的各轮绝对转速峰值
 int ccr[3];
 int stop_demand[3]; // 仅用于停车诊断，未进入 PWM 或轮速目标
 int32_t count[3]; // 每10ms编码器增量
 uint32_t sample_us,total[3]; // 累计时间与有符号计数，按 2^32 回绕
 uint32_t m1_pulses;
 uint32_t m1_rejected; // rejected 10 ms samples, raw counters remain available
 uint32_t m2_pulses,m2_dir_edges;
} Report;
void Chassis_Init(void);
int Chassis_Command(Twist v);
int Chassis_CommandAt(Twist v,uint32_t received);
int Chassis_Expired(void);
int Chassis_StillForIMU(void);
void Chassis_Tick(void);
Report Chassis_Report(void);
Report Chassis_OdomReport(void);

int Chassis_M1Test(int rpm,int compensated);
