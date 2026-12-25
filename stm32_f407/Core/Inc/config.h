#pragma once
// 首次闭环测试先架空车轮，核对反馈符号和每圈计数。三轮数组按 M1、M2、M3 排列。
#define ENCODER_ONLY 0                   // 编码器模式。0 正常底盘与 ROS，1 四路验线，2 三轮各转 10 圈标定
#define USE_MPU6050 1                    // 1 启用惯性传感器，0 禁用。PB6 接 SCL，PB7 接 SDA
#define IMU_SETTLE_MS 1500U              // 上电后首次校准前的静置时间（毫秒），避开复位时的晃动
#define IMU_CAL_TRIES 5U                 // 零偏校准最多尝试次数，每次 200 个样本，校准期间保持静止
#define IMU_RETRY_MS 2000U               // 持续故障时，两组探测之间的最短等待时间
#define IMU_QUIET_MS 800U                // 自动重校前连续无指令、无驱动且三轮低速的时间
#define IMU_REJOIN_MS 2000U              // 短时读故障允许沿用已验证零偏的最长间隔
#define IMU_MAX_STD_DPS 1.0f             // 静止校准允许的角速度标准差上限（度/秒），超出则重试
#define GYRO_Z_SIGN (-1.0f)              // 陀螺仪 Z 轴方向系数（±1），按轮速对照实测，逆时针应为正
#define GYRO_DEAD_DPS 0.15f              // 去除零偏后低于此幅值的角速度按零处理（度/秒）
// 所有运动指令均使用轮速反馈。禁止旧版占空比标定构建。
#if defined(PWM_BENCH_TEST) && PWM_BENCH_TEST
#error Direct PWM calibration is not supported
#endif
#define BOOT_TEST 0                      // 0 关闭上电自测，1 自动执行一次前进、后退、左移、右移
#define START_MIN_RPM 10.0f              // 单轮起步补偿的目标转速门槛（转/分），小幅纠偏不触发，整车导航下限另在上位机设置

// PWM+DIR 落地短测参考值。占空比用小数表示，0.20 即 20%。
// 六个轮向依次为 M1 正、M1 反、M2 正、M2 反、M3 正、M3 反。
// 旋转时的实测转速（转/分），每个轮向一行，三列对应 ROT_PWM
#define ROT_RPM {{12.72f,58.25f,117.7f},{21.88f,92.62f,136.17f},{14.43f,53.52f,94.25f},{16.2f,87.02f,119.7f},{14.25f,64.6f,125.8f},{25.7f,104.92f,142.47f}}
#define ROT_PWM {0.08f,0.12f,0.15f}      // 旋转前馈插值使用的三档占空比
// 前后及斜向平移时各轮向的参考转速（转/分）
#define MOVE_REF_RPM {44.92f,43.12f,57.95f,53.12f,59.2f,67.42f}
// 横移时各轮向的参考转速（转/分），M1 用主轮占空比，M2、M3 用从轮占空比
#define SIDE_REF_RPM {44.92f,43.12f,19.45f,28.45f,16.27f,25.5f}
#define MOVE_REF_DUTY 0.20f              // 前后及斜向平移时三轮的基准占空比，横移时仅用于主轮 M1
#define SIDE_REF_DUTY 0.10f              // 横移从轮 M2、M3 的基准占空比
#define MOVE_EXTRA_PER_RPM 0.00035f      // 超过平移参考转速后，每增加 1 转/分追加的占空比，待高速实测
// 20261223 三轮闭环短测候选值。三次末四帧均超过目标 15% 才降低前馈，最大降低 10%，待烧录复测。
// 前馈倍率，行依次为旋转、前后、横移，列按六个轮向排列。当前仅前两行参与修正
#define FF_TRIM {{.90f,.90f,.90f,.90f,.90f,.90f},{1.f,1.f,.94f,.90f,.90f,1.f},{1.f,1.f,1.f,1.f,1.f,1.f}}

// 轮速反馈与失速补偿
#define BOOST_DELAY_MS 30U               // 转速持续偏低多久后开始抬高输出下限（毫秒）
#define BOOST_RAMP_MS 140.f              // 补偿爬升的基准时间（毫秒），实际增幅还随转速误差变化
#define BOOST_RELEASE_MS 90.f            // 转速恢复时撤去补偿的基准时间（毫秒）
#define RPM_ALPHA 0.55f                  // 轮速低通滤波中新样本的权重（0 至 1），越大响应越快，平滑作用越弱

// 上电四段定位自测，仅 BOOT_TEST 开启且尚未收到串口控制时使用
#define TEST_WAIT_MS 2000U               // 自测开始前等待时间（毫秒）
#define TEST_X_M 0.90f                   // 前进目标 X 坐标（米），第二段后退回原点
#define TEST_Y_M 0.90f                   // 左移目标 Y 坐标（米），第四段右移回原点
#define POINT_TOL_M 0.0020f              // 单轴位置容差（米），两轴同时达标后切换目标或结束自测
#define POINT_KP 1.8f                    // 位置比例增益（1/秒），乘位置误差得到平移速度
#define HEADING_KP 1.5f                  // 自测航向比例增益（1/秒），将偏航角误差转换为角速度

// 控制周期和底盘尺寸
#define CONTROL_MS 10U                   // 编码器采样与轮速闭环控制周期（毫秒）
#define CMD_TIMEOUT_MS 200U              // 速度指令看门狗超时（毫秒），仅新鲜的 V 帧续期，修改时同步上位机诊断检查
#define WHEEL_R 0.028f                   // 车轮半径（米），直径 56 毫米，用于线速度和转速换算
#define BASE_R 0.130f                    // 底盘中心到轮心的安装半径（米），用于运动学解算，与导航碰撞半径分别设置

// 直行和横移纠偏，依据 0.5 m/s 手动行驶日志调整
#define TRACK_HEADING_KP 3.3f            // 航向误差比例增益（1/秒），决定偏航后的回正力度
#define TRACK_RATE_KP .38f               // 角速度误差反馈增益，抑制转动偏差
#define TRACK_CROSS_KP 1.45f             // 横向位置误差比例增益（1/秒），决定向参考线回归的速度
#define TRACK_SIDE_SHEAR .11f            // 横移时的纵向偏移补偿比例，同时用于指令纠偏和里程计修正
#define SIDE_EQUAL_MS 200.f              // 纯横移起步时暂停方向微调的时长（毫秒），保持两后轮目标一致
#define SIDE_STEER_RAMP_MS 150.f         // 横移起步后逐渐恢复方向微调所用的时间（毫秒）
#define SIDE_LEAD_DEADBAND_DEG 1.f       // 两后轮累计转角差的死区（度），在此范围内不减力
#define SIDE_LEAD_CUT_PER_DEG .04f       // 超出死区后每领先一度削减的驱动比例
#define SIDE_LEAD_MAX_CUT .20f           // 领先后轮的最大驱动削减比例，0.20 表示最多减去 20%

// 编码器与电机方向。俯视时 M1 位于车头，M2 在右后，M3 在左后。
// 每圈计数取手转 10 圈的净计数绝对值除以 10。单级啮合理论值为 1024 × 车轮齿数 / 编码器齿数。
#define WHEEL_COUNTS {7545.6f,7480.8f,7476.5f} // 每个车轮转一圈的编码器 B 相上升沿计数，已包含齿轮比
#define ANGLE_DEG 0.0f                   // M1 径向安装角（度），从车体 X 正轴起算，逆时针为正
#define WHEEL_STEP_DEG (-120.0f)         // 相邻轮按编号递增的角度差（度），负值表示顺时针
#define MOTOR_SIGNS {1,1,1}              // 各电机驱动方向系数（±1），改变对应电机的正反转
#define ENC_SIGNS {-1,-1,-1}             // 各编码器计数方向系数（±1），应使正向驱动时反馈转速为正

// 归一化占空比的物理范围为 -1 到 +1。V 帧和轮速目标不设固定上限。
#define PWM_FULL 1.0f                    // 电机 PWM 占空比的最大绝对值，1.0 表示满幅
// 常规轮速闭环增益，每轮一行，依次为比例 Kp、积分 Ki、微分 Kd，输出为带符号占空比
#define PID_GAINS {{0.00035f,0.004f,0.f},{0.00055f,0.006f,0.f},{0.00040f,0.0045f,0.f}}
// 短程低速增益，每轮一行，依次为 Kp、Ki，100 至 150 转/分之间逐渐切回常规增益
#define SHORT_MOVE_GAINS {{0.00039f,0.0032f},{0.00054f,0.0032f},{0.00044f,0.0036f}}
#define SIDE_START_KP_SCALE {0.88f,1.50f,0.95f} // 纯横移起步时各轮 Kp 的倍率，在转速插值后应用
#define SIDE_PROGRESS_GAP 0.15f          // 从轮相对 M1 的目标达成率领先到此差值时，横移起步偏置完全退出

// M2 反向前后及斜向平移，低转速点覆盖右后斜行，较高转速点覆盖后退和左后斜行
#define M2_REVERSE_FF_SCALE 0.84f        // M2 反向在约 56 转/分处的前馈倍率，替代 FF_TRIM 中对应项
// M2 反向行驶的候选插值点，每组为转速幅值（转/分）和滚动占空比，需带载复测
#define M2_REV_ROLL_POINTS {{10.f,.072f},{16.f,.090f},{22.f,.099f},{30.f,.106f},{45.f,.116f},{60.f,.128f},{70.f,.140f}}

// 重载低速起步，M1 用于平移，M2 用于前后及斜向平移。断续反馈不重新计时。
#define M1_START_FF .185f                // M1 低速起步前馈占空比
#define M2_START_FF .155f                // M2 低速起步前馈占空比
#define LOW_START_HOLD_MS 130.f          // 低速起步前馈的最长保持时间（毫秒）
#define LOW_START_FADE_MS 90.f           // 从起步前馈过渡到滚动前馈的时间（毫秒），也用于横移领先轮减力淡出
#define M1_START_CAP .20f                // M1 低速起步的占空比限幅
#define M2_START_CAP .17f                // M2 低速起步的常规占空比限幅

// M2 反向低速起步试调，仅在持续同向运动时短时增加余量
#define M2_REV_ASSIST_CAP .18f           // M2 反向起步附加助力后的占空比上限
#define M2_REV_ASSIST_RISE_MS 40.f       // 附加助力的爬升和结束前淡出时间（毫秒）
#define M2_REV_ASSIST_END_MS 150.f       // 从起步计时到结束附加助力的时间（毫秒）

// M2 滚动前馈和负载补偿，停止计数后只短时保留，不累计误差
#define M2_ROLL_BASE .107f               // 正向低速滚动时的基准占空比
#define M2_REV_ROLL_BASE .115f           // 反向低速负载补偿的基准占空比
#define M2_ROLL_LAG .136f                // 正向低速明显落后目标时的滚动参考占空比
#define M2_ROLL_BLEND_MS 60.f            // 起步窗口结束后逐渐引入正向滚动补偿的时间（毫秒）
#define M2_LOAD_HOLD_MS 60.f             // 失去有效同向脉冲后保持反向负载补偿的时间（毫秒）
#define M2_LOAD_FADE_MS 100.f            // 保持期后逐渐撤去反向负载补偿的时间（毫秒）
#define M2_LOAD_GAIN .065f               // 反向负载补偿增益，按相对转速缺口增加占空比

// 电池电压显示，空电与满电按三串锂电池给出示例，需按实物校准
#define BAT_DIVIDER 0.0f                 // PC0 分压倍率（上、下电阻之和除以下电阻），设为 0 时只显示 ADC 引脚电压
#define BAT_VREF_MV 3300U                // ADC 参考电压（毫伏）
#define BAT_EMPTY_MV 9900U               // 电量显示为 0% 对应的电池电压（毫伏）
#define BAT_FULL_MV 12600U               // 电量显示为 100% 对应的电池电压（毫伏）

#define ROS_CH340 1                      // 串口分配。1 用 USART3 接 Jetson、USART2 调试，0 则对调
