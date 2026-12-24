#pragma once
#include <stdint.h>
typedef struct {float x,y,w;} Twist;
typedef struct {
 uint32_t dt_us; // TIM5实测速度采样周期
 unsigned bench_rows,bench_done; // 已完成档数、台架结束标记
 unsigned fault; // 0正常，1~3反向、4~6疑似堵转、7一号轮方向计数异常锁停；21~24定位超时、25偏航仅报警
 unsigned imu; // 0未检测到/关闭，1校准中，2正常，3异常
 float gyro_z; // 校准后的Z轴角速度 rad/s
 Twist actual; // 车体速度，m/s、rad/s
 float pos_x,pos_y,yaw; // 相对上电坐标系的位置(m)和航向(rad)
 float target[3],rpm[3],duty[3];
 float pulse_peak[3]; // 当前或上一次定时脉冲的各轮绝对转速峰值
 int ccr[3];
 int32_t count[3]; // 每10ms编码器增量
 uint32_t sample_us,total[3]; // 累计时间与有符号计数，按 2^32 回绕
 uint32_t m1_pulses;
 unsigned expired;
} Report;
typedef struct {
 float rpm[3];
 unsigned percent,samples;
} BenchRow;
BenchRow Chassis_BenchRow(unsigned index);
void Chassis_Init(void);
void Chassis_Command(Twist v);
void Chassis_Tick(void);
Report Chassis_Report(void);

void Chassis_WireTest(int direction,unsigned percent);
void Chassis_LiftedTest(unsigned motor,int permille,int extended);
void Chassis_M1Test(int rpm,int compensated);
void Chassis_GroundTest(char action,unsigned percent);
