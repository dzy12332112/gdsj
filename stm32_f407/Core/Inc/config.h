#pragma once
/* 首次闭环测试架空车轮，核对反馈符号和每圈计数。 */
#define ENCODER_ONLY 0 // 2: 三轮10圈标定；1: 四路验线；0: 底盘和ROS
#define USE_MPU6050 1 // PB6 SCL、PB7 SDA，上电保持静止
#define IMU_SETTLE_MS 1500U // 上电后先静置，避开复位操作引起的晃动
#define IMU_CAL_TRIES 5U // 每次200个样本，重试期间禁止电机运动
#define IMU_MAX_STD_DPS 1.0f // 校准标准差上限，度/秒
#define GYRO_Z_SIGN (-1.0f) // 按轮速与陀螺仪对比修正，实测逆时针应为正
#define GYRO_DEAD_DPS 0.15f // 去除静止微小漂移，单位度/秒
// 所有运动指令均使用轮速反馈。禁止旧版占空比标定构建。
#if defined(PWM_BENCH_TEST) && PWM_BENCH_TEST
#error Direct PWM calibration is not supported
#endif
#define BOOT_TEST 0    // 上电执行一次前进、后退、左移、右移
#define START_MIN_RPM 10.0f // 微小纠偏不触发起步补偿
// PWM+DIR 落地短测初值。逐轮按正、反两行，每行三个速度点。
#define ROT_RPM {{12.72f,58.25f,117.7f},{21.88f,92.62f,136.17f},{14.43f,53.52f,94.25f},{16.2f,87.02f,119.7f},{14.25f,64.6f,125.8f},{25.7f,104.92f,142.47f}}
#define ROT_PWM {0.08f,0.12f,0.15f}
// 前后主轮20%和横移主轮20%、从轮10%的末段平均值，顺序 M1+/M1-/M2+/M2-/M3+/M3-
#define MOVE_REF_RPM {44.92f,43.12f,57.95f,53.12f,59.2f,67.42f}
#define SIDE_REF_RPM {44.92f,43.12f,19.45f,28.45f,16.27f,25.5f}
#define MOVE_REF_DUTY 0.20f
#define SIDE_REF_DUTY 0.10f
#define MOVE_EXTRA_PER_RPM 0.00035f // 高速实测前的保守估计
// 20261223 三轮闭环短测的候选修正。行：旋转、前后、横移。列：M1+/-、M2+/-、M3+/-。
// 三次末四帧均超过目标15%才降低前馈，最大降低10%。待烧录复测。
#define FF_TRIM {{.90f,.90f,.90f,.90f,.90f,.90f},{1.f,1.f,.94f,.90f,.90f,1.f},{1.f,1.f,1.f,1.f,1.f,1.f}}
#define BOOST_DELAY_MS 30U
#define BOOST_RAMP_MS 140.f
#define BOOST_RELEASE_MS 90.f
#define RPM_ALPHA 0.55f
#define TEST_WAIT_MS 2000U // 上电等待
#define TEST_X_M 0.90f // 前进目标X，后退回原点
#define TEST_Y_M 0.90f // 左移目标Y，右移回原点
#define POINT_TOL_M 0.0020f // 两轴均进入2mm后停止驱动
#define POINT_KP 1.8f // 位置误差转为平移速度
#define HEADING_KP 1.5f // 航向纠偏增益
#define CONTROL_MS 10U
#define CMD_TIMEOUT_MS 200U  // 10 Hz planner. Only fresh V frames renew drive.
#define WHEEL_R 0.028f // 车轮直径56mm，半径以米为单位
#define BASE_R 0.130f
// Chassis tracking, tuned from manual straight/strafe logs at 0.5 m/s.
#define TRACK_HEADING_KP 3.3f
#define TRACK_RATE_KP .38f
#define TRACK_CROSS_KP 1.45f
#define TRACK_SIDE_SHEAR .11f
// Pure strafe: equal rear targets through launch, then restore line tracking.
#define SIDE_EQUAL_MS 200.f
#define SIDE_STEER_RAMP_MS 150.f
#define SIDE_LEAD_DEADBAND_DEG 1.f
#define SIDE_LEAD_CUT_PER_DEG .04f
#define SIDE_LEAD_MAX_CUT .20f
// 每轮转一圈的 B 上升沿总数，含齿轮比。按各车轮手转10圈的净计数绝对值除以10。
// 理论值 = 1024 * 车轮齿数 / 编码器齿数（单级啮合）。
#define WHEEL_COUNTS {7545.6f,7480.8f,7476.5f}
/* 俯视，暂定上方1号轮为车头，右下2号，左下3号。径向角逆时针为正。 */
#define ANGLE_DEG 0.0f
#define WHEEL_STEP_DEG (-120.0f) // 电机编号沿顺时针递增
#define MOTOR_SIGNS {1,1,1}
#define ENC_SIGNS {-1,-1,-1} // 正向驱动时反馈应为正，反向的轮改为 -1
// 归一化占空比的物理范围为 -1 到 +1。V 帧和轮速目标不设固定上限。
#define PWM_FULL 1.0f
/* 每行对应一路，依次为 Kp Ki Kd，输出为带符号占空比 */
#define PID_GAINS {{0.00035f,0.004f,0.f},{0.00055f,0.006f,0.f},{0.00040f,0.0045f,0.f}}
// Short ground moves only. Blend back to nominal gains from 100 to 150 RPM.
#define SHORT_MOVE_GAINS {{0.00039f,0.0032f},{0.00054f,0.0032f},{0.00044f,0.0036f}}
// Pure strafe launch only. Multipliers apply after RPM interpolation.
#define SIDE_START_KP_SCALE {0.88f,1.50f,0.95f}
#define SIDE_PROGRESS_GAP 0.15f
// M2 reverse translation only. Reduce the existing directional FF scale
// near the measured 56 RPM point, retaining the same interpolation band.
#define M2_REVERSE_FF_SCALE 0.84f
// Candidate rolling duties for M2 reverse on profile 1 only. The low end
// covers right-rear diagonal travel; the upper points cover reverse and
// left-rear travel. Recheck under load before treating these as calibrated.
#define M2_REV_ROLL_POINTS {{10.f,.072f},{16.f,.090f},{22.f,.099f},{30.f,.106f},{45.f,.116f},{60.f,.128f},{70.f,.140f}}
// 重载低速平移，按 M1/M2 分开。起步前馈最多保持 130ms，
// 随后 90ms 退回滚动前馈。断续反馈不重新计时。
#define M1_START_FF .185f
#define M2_START_FF .155f
#define LOW_START_HOLD_MS 130.f
#define LOW_START_FADE_MS 90.f
#define M1_START_CAP .20f
#define M2_START_CAP .17f
// M2 反向低速起步试调。仅在持续同向运动时短时增加余量。
#define M2_REV_ASSIST_CAP .18f
#define M2_REV_ASSIST_RISE_MS 40.f
#define M2_REV_ASSIST_END_MS 150.f
// 正向在起步窗口结束后接管，反向在首个 50ms 窗口后逐步接管。
#define M2_ROLL_BASE .107f
#define M2_REV_ROLL_BASE .115f
#define M2_ROLL_LAG .136f
#define M2_ROLL_BLEND_MS 60.f
// 由同向脉冲确认的负载补偿。停止计数后只短时保留，不累计误差。
#define M2_LOAD_HOLD_MS 60.f
#define M2_LOAD_FADE_MS 100.f
#define M2_LOAD_GAIN .065f

// PC0 分压倍率=(上电阻+下电阻)/下电阻。0 表示只显示 ADC 引脚电压。
#define BAT_DIVIDER 0.0f
#define BAT_VREF_MV 3300U
#define BAT_EMPTY_MV 9900U // 示例：3串锂电池，需按实物校准
#define BAT_FULL_MV 12600U

#define ROS_CH340 1 // 1: USART3 接 Jetson，USART2 调试；0: 恢复原分配
