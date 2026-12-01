/**
 * @file    robot_config.h
 * @brief   全机可调参数的唯一来源；标定时只改本文件。
 *
 * 规则：
 *   1. 浮点常量必须带 f 后缀（Cortex-M4F 上按 double 会慢几倍）。
 *   2. 单位写在注释里：_MM _MS _DEG _PERMILLE(‰) _US _CDEG(0.01°)。
 *   3. _MIN_/_MAX_ 成对修改；被 #if 引用的开关改完必须重新编译确认。
 *   4. 待标定项登记在文件末尾 ROBOT_PENDING_CFG_LIST，定值后删行，
 *      启动日志的 CFG pending=<n> 会自动减一。
 */

#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * ★★★ 台架调参区 ★★★
 * 只改这一区；改完重新编译烧录。待标定项定值后，删除文件末尾
 * ROBOT_PENDING_CFG_LIST 中对应的一行。
 * ========================================================================== */

/* ---- 1. 发射轮速度（占空比千分比，600 = 60%） ---------------------------- */
#define ROBOT_LAUNCH_DUTY_PERMILLE      600   /* 共模基准占空比 */
#define ROBOT_LAUNCH_DUTY_MIN_PERMILLE  200   /* 允许下限（待标定：静摩擦）；越界拒绝 */
#define ROBOT_LAUNCH_DUTY_MAX_PERMILLE  850   /* 允许上限（待标定：电池电压） */
#define ROBOT_LAUNCH_DUTY_AUTO           1    /* 1 = 锁定目标后按距离表调速，覆盖基准 */
/* 距离（m）→ 共模占空比（‰），区间线性插值，≥3.0 m 取 480‰。 */
#define ROBOT_LAUNCH_DUTY_TABLE(X) \
    X(0.0f, 200) X(1.0f, 220) X(1.2f, 240) X(1.5f, 280) X(1.8f, 300) \
    X(2.0f, 320) X(2.2f, 340) X(2.4f, 360) X(2.6f, 400) X(2.8f, 430) \
    X(3.0f, 480)

/* ---- 2. 发射云台俯仰（舵机脉宽 µs，PULSE_0→6 必须递增） ------------------
 * 视觉模式用本表；ROBOT_AIM_PITCH_ZONE_*_DEG 不生效。 */
#define ROBOT_SERVO_GIMBAL_PITCH_INVERT    1    /* 安装方向：1 = 反向 */
#define ROBOT_AIM_PITCH_PULSE_0   1010U   /* 区域 7（画面底部） */
#define ROBOT_AIM_PITCH_PULSE_1   1020U   /* 区域 6 */
#define ROBOT_AIM_PITCH_PULSE_2   1040U   /* 区域 5：弯腰 */
#define ROBOT_AIM_PITCH_PULSE_3   1200U   /* 区域 4：常态，对准躯干 */
#define ROBOT_AIM_PITCH_PULSE_4   1210U   /* 区域 3 */
#define ROBOT_AIM_PITCH_PULSE_5   1220U   /* 区域 2 */
#define ROBOT_AIM_PITCH_PULSE_6   1235U   /* 区域 1（顶部）；顶死就收 20–40 µs */
#define ROBOT_LAUNCH_FAR_PITCH_DIST_M    3.0f   /* 超过此距离改用远距脉宽 */
#define ROBOT_LAUNCH_FAR_PITCH_US        1240U  /* 远距固定俯仰脉宽 */

/* ---- 3. 水平（偏航）云台（舵机脉宽 µs，0..6 为 7 个区） ------------------ */
#define ROBOT_SERVO_GIMBAL_YAW_INVERT       1    /* 1 = 翻转 0..6 区索引 */
#define ROBOT_SERVO_GIMBAL_YAW_ZONE_0_US  1500U  /* 区 0 端点 */
#define ROBOT_SERVO_GIMBAL_YAW_ZONE_1_US  1400U  /* 区 1 */
#define ROBOT_SERVO_GIMBAL_YAW_ZONE_2_US  1300U  /* 区 2 */
#define ROBOT_SERVO_GIMBAL_YAW_ZONE_3_US  1160U  /* 区 3：视觉中位 */
#define ROBOT_SERVO_GIMBAL_YAW_ZONE_4_US  1060U  /* 区 4 */
#define ROBOT_SERVO_GIMBAL_YAW_ZONE_5_US   960U  /* 区 5 */
#define ROBOT_SERVO_GIMBAL_YAW_ZONE_6_US   860U  /* 区 6 端点 */

/* ---- 4. 雷达俯仰（软件角，0 = 中位） -------------------------------------- */
#define ROBOT_LIDAR_TILT_MODE           2     /* 0=按距离闭环 1=固定中位 2=往返扫描 */
#define ROBOT_LIDAR_TILT_SCAN_MIN_DEG   (-7.0f) /* 扫描下限 */
#define ROBOT_LIDAR_TILT_SCAN_MAX_DEG   (7.0f)   /* 扫描上限 */
#define ROBOT_LIDAR_TILT_SCAN_PERIOD_MS 2000U    /* 一个完整往返周期 */
#define ROBOT_LIDAR_TILT_CALIB          0     /* 1 = 钉在 HOLD_DEG 标定 */
#define ROBOT_LIDAR_TILT_HOLD_DEG       0.0f  /* 标定角度（0 = 机械中位） */
#define ROBOT_SERVO_LIDAR_TILT_INVERT      1  /* 1 = 脉宽增大波束降低 */
#define ROBOT_SERVO_LIDAR_TILT_MID_US      1444U /* 中位脉宽（2026-11-25 台架确认） */

/* ---- 5/6. 送料 / 推球速度（基准占空比‰；两路必须同转，快慢按同一比例缩放） - */
#define ROBOT_FEED_RUN_FEEDER_DUTY     700		/* 送料基准（‰）；SZDLT HM-CGM-25-370 12 V/330 RPM */
#define ROBOT_FEED_RUN_PUSHER_DUTY     300		/* 推球基准（‰）；与送料同通同断，按同一档位百分比缩放 */

/* ---- 7. 底盘 / 移动电机（履带两路 AT8236） ------------------------------- */
#define ROBOT_CHASSIS_PWM_PERIOD    8400    /* 定时器周期计数（占空比基准）；
                                             * 必须与 BSP/bsp_pwm.c 的 TRACK_ARR=8399U 同步 */
#define ROBOT_CHASSIS_TASK_MS       10U     /* 控制任务周期 */
#define ROBOT_CHASSIS_PI_KP         0.8f    /* 速度环 P（按 mm/s 缩放） */
#define ROBOT_CHASSIS_PI_KI         0.2f    /* 速度环 I */

/* 语音点动：开环，按标称速度把 mm/s 换成千分比；
 * 时长由命令自带，F407 到点自刹车并钳到上限。 */
#define ROBOT_CHASSIS_NOMINAL_MMPS      600   /* 满占空比对应标称速度（mm/s） */
#define ROBOT_CHASSIS_JOG_MAX_MMPS      400   /* 点动速度上限（mm/s） */
#define ROBOT_CHASSIS_JOG_MAX_MS        1000U /* 单次点动时长上限 */
#define ROBOT_CHASSIS_JOG_COOLDOWN_MS   400U  /* 两次点动最小间隔 */

/* App 文本摇杆 [joystick,LX,LY,RX,RY]（短格式 [j,...] 也认），每轴 -100~100：
 * LY 前后、RX 转向（正 = 右）；App 约 100 ms 重发，必须快于 200 ms 死区
 * （速度流停止多久清设定值见 ROBOT_VEL_DEADMAN_MS）。 */
#define ROBOT_CHASSIS_VEL_MAX_MMPS       250   /* 摇杆满量程速度（mm/s），2026-11-24 400→250 */
#define ROBOT_CHASSIS_APP_FWD_FULL_MMPS  250   /* LY=±100 → ±250 mm/s */
#define ROBOT_CHASSIS_APP_TURN_FULL_MMPS 250   /* RX=±100 → ±250 mm/s 差速 */
#define ROBOT_CHASSIS_APP_TURN_SIGN      (+1)  /* 转向反了改 -1 */

/* 履带安装方向：正命令应让车前进。符号同时乘在 PWM 与编码器回读上，
 * 只改这里就能翻正，不用动接线。2026-11-22 台架：右履带倒转。 */
#define ROBOT_CHASSIS_LEFT_SIGN   (+1)  /* +1 = 正常 */
#define ROBOT_CHASSIS_RIGHT_SIGN  (-1)  /* 实测倒转，取反 */

/* 每米编码器计数（B14 手转 10 圈标定）；也登记在 ROBOT_PENDING_CFG_LIST。 */
#define ROBOT_ENC_COUNTS_PER_M      1000.0f /* 每米编码器计数 */

/* ========================= 台架调参区结束 ================================= */

/* ---------------------------------------------------------------- 调试 -- */

#define ROBOT_DEBUG_ENABLE          1      /* 1 = 输出调试行 */
#define ROBOT_DEBUG_PERIOD_MS       1000U  /* 调试行周期 */

/* 手机 App 兼容文本行（App 只认省赛纯文本，不认 AA55 帧） */
#define ROBOT_APP_TEXT_ENABLE       1      /* 1 = 发送 [X] S1:... 文本 */
#define ROBOT_APP_TEXT_PERIOD_MS    100U   /* 事件驱动，两行最小间隔 */

/* App 文本按钮 [V,TOKEN]：与语音词条等价的点动/步进量。
 * 冷却防 App 按钮连点：FIRE 1 s（防连发两球），其余 250 ms。 */
#define ROBOT_APP_CMD_JOG_FWD_MMPS      150   /* 前进/后退点动速度 */
#define ROBOT_APP_CMD_JOG_TURN_MMPS      75   /* 左转/右转差速 */
#define ROBOT_APP_CMD_LONG_100MS         10U  /* 前进/后退时长（×100 ms） */
#define ROBOT_APP_CMD_TURN_100MS          8U  /* 左转/右转时长 */
#define ROBOT_APP_CMD_SHORT_100MS         4U  /* 往左/右一点时长 */
#define ROBOT_APP_CMD_COOLDOWN_MS       250U  /* 一般按钮冷却 */
#define ROBOT_APP_CMD_FIRE_COOLDOWN_MS 1000U  /* 发射按钮冷却 */
/* 1 = App 多一个 [V,FEED] 台架送球按钮（0x17 arg=1，无瞄准联锁）。
 * 只用于换电机/查线路；比赛构建必须改 0，送球只走 FIRE 预检。 */
#define ROBOT_APP_FEED_TEST_TOKEN          1

/* ------------------------------------------------------ 链路监控 -- */
#define ROBOT_VEL_DEADMAN_MS        200U   /* 速度流停止多久清设定值 */
#define ROBOT_LINK_LOSS_MS          500U   /* 对端消失判失联；心跳需 ≤200 ms */
#define ROBOT_K230_LINK_LOSS_MS     300U   /* K230 失联阈值 */
#define ROBOT_K230_LINE_TIMEOUT_MS  100U   /* 一行超时即丢弃，避免吞后续数据 */

/* ------------------------------------------------------------- 发射机构 -- */

#define ROBOT_LAUNCHER_RAMP_STEP    25      /* 每 10 ms 的占空比步进（‰） */

/* 发射轮基准/上下限见顶部调参区；AUTO 会覆盖基准。
 * 启停只由「发射」/「停止」控制，改旋球或偏置不会自转。 */

/* 上压力 / 鸭梨山大对基准的累加 */
#define ROBOT_LAUNCH_DUTY_OFFSET_STEP_PERMILLE  50   /* 每步 ±‰ */
#define ROBOT_LAUNCH_DUTY_OFFSET_MAX_PERMILLE   250  /* 总偏移上限 ±‰ */

#define ROBOT_LAUNCHER_SETTLE_MS    100U    /* 发球前需稳定的时间 */
/* 首次「发射」等四路发射轮到速的上限。距离表最高 480‰ 斜坡 200 ms +
 * 稳定 100 ms；手动 850‰ 为 340 + 100 ms，留余量。超时则中止本次发射。 */
#define ROBOT_LAUNCH_READY_TIMEOUT_MS 500U

/* 旧 FireSeq 时序（fire_seq.c 仍引用；占空比只在顶部 §5/6 定义） */
#define ROBOT_FEEDER_PRE_MS         300U
#define ROBOT_PUSH_MS               300U
#define ROBOT_FIRE_ARM_TIMEOUT_MS   800U    /* 等轮子到位的超时 */

/* 台架首次上电自检：供弹+推球（本构建固定 0） */
#define ROBOT_FEED_PUSH_TEST        0       /* 1 会直接编译报错 */
#define ROBOT_FEED_TEST_DUTY        400     /* 首次用低占空比 */
#define ROBOT_FEED_TEST_MS          1200U
#define ROBOT_FEED_TEST_REV_MS      0U      /* 确认可反转再开 */
#define ROBOT_PUSH_TEST_DUTY        400
#define ROBOT_PUSH_TEST_MS          350U    /* 短点动，防顶死 */
#define ROBOT_PUSH_TEST_REV_MS      0U
#define ROBOT_FEED_PUSH_PAUSE_MS    800U
#define ROBOT_FEED_PUSH_REPEAT      0       /* 0 = 每次上电一遍 */

#if ROBOT_FEED_PUSH_TEST
#error "ROBOT_FEED_PUSH_TEST must stay 0 in this build (no fixed-spin bench mode)"
#endif

/* 刚性管道送球：两路必须同通同断；基准见顶部调参区 */
#define ROBOT_FEED_RUN_AUTO_START      0     /* 1 = 上电自动常转 */
#define ROBOT_FEED_RUN_LINK_GRACE_MS   3000U /* 上电后失联宽限 */
#define ROBOT_FEED_RATE_LEVEL_MIN_PCT  40    /* 快慢下限：送料基准 × 40% */
#define ROBOT_FEED_RATE_LEVEL_MAX_PCT  150   /* 快慢上限：送料基准 × 150% */
#define ROBOT_FEED_RATE_LEVEL_STEP_PCT 10    /* 快/慢一点：档位每次 ±10% */
#define ROBOT_FEED_RATE_LEVEL_DEFAULT_PCT 100 /* 默认挡位：等于基准 */

#if ROBOT_FEED_PUSH_TEST && ROBOT_FEED_RUN_AUTO_START
#error "ROBOT_FEED_PUSH_TEST conflicts with the continuous feed run"
#endif

/* 连发（0x13 已拒绝；仅 repeat.c 单测使用） */
#define ROBOT_REPEAT_MAX            12U
#define ROBOT_REPEAT_PERIOD_MIN_MS  800U
#define ROBOT_REPEAT_PERIOD_MAX_MS  5000U

#define ROBOT_TABLE_ARM_TIMEOUT_MS  10000U  /* 桌面模式二次确认解锁超时 */
#define ROBOT_VOICE_CONFIRM_MS      3000U   /* 语音请求等待确认键的窗口 */

/* ------------------------------------------------------------ 发射联锁 -- */
#define ROBOT_FIRE_MIN_DIST_M       1.5f    /* 最近可发球距离（m） */
#define ROBOT_FIRE_MAX_DIST_M       4.0f    /* 最远可发球距离（m） */
#define ROBOT_FIRE_MIN_BINS         6U      /* 雷达最少回波数，不足拒绝 FIRE */

/* -------------------------------------------------------------- 底盘 -- */
/* 底盘参数（履带方向符号、标称/点动/摇杆速度、PI、PWM 周期、编码器计数）
 * 见顶部台架调参区 §7。 */

/* ---------------------------------------------------------------- 雷达 -- */
#define ROBOT_LIDAR_DMA_SIZE        2048U  /* 串口 DMA 环缓冲（字节） */
#define ROBOT_LIDAR_FORWARD_OFFSET_DEG 0.0f /* 待标定：雷达坐标系机械零点 */
#define ROBOT_LIDAR_ANGLE_INVERT    1      /* 1 = 角度取反（镜像安装）；换装后复核 */
#define ROBOT_LIDAR_SECTOR_HALF_DEG 45.0f  /* 扇区半角（仅调试行/统计用，与偏航 ±45° 对齐） */
#define ROBOT_LIDAR_MIN_DIST_M      0.6f   /* 最近可用回波；再近会滤掉走近的人 */
#define ROBOT_LIDAR_MAX_DIST_M      4.0f   /* 最远可用回波 */
#define ROBOT_LIDAR_MIN_CLUSTER_BINS   6U  /* 有效簇最少格数（更少 = 细杆/噪声） */
#define ROBOT_LIDAR_MAX_CLUSTER_BINS   35U /* 有效簇最多格数（更多 = 墙/背景） */
#define ROBOT_LIDAR_DEBOUNCE_FRAMES    3U  /* 目标需连续出现的帧数 */
#define ROBOT_LIDAR_TARGET_HOLD_MS     300U /* 丢失后保持目标的时间 */

/* ----------------------------------------------------------- 感知融合 -- */
/* 目标统一由 perception.c 用连续方位角生成（旧的 K230 分区号对雷达角度粗门限已删）。 */
#define ROBOT_ASSOC_GATE_DEG        15.0f   /* 雷达关联窗半角；机械换算标定后可收小 */
#define ROBOT_TARGET_MIN_SEP_DEG    8.0f    /* 两目标最小可分辨间隔 */

/* 候选目标只要驻留够久 + 链路新鲜就能瞄准；雷达只决定"能不能打"。 */
#define ROBOT_PERC_DWELL_MS         350U    /* 成为候选前需存在的时间 */
#define ROBOT_PERC_STABLE_FRAMES    3U      /* 诊断用（B12 的 st），不参与确认 */
#define ROBOT_PERC_BEARING_TOL_DEG  3.0f    /* 仅用于累加 stable 计数 */
#define ROBOT_PERC_RADAR_FRAMES     2U      /* 雷达确认阈值（命中+1，漏检−1） */
#define ROBOT_PERC_USE_RADAR        1       /* 1 = FIRE 用雷达实测距离；0 = 用 VISION_FIRE_* 假设值 */
#define ROBOT_PERC_RADAR_PERIOD_MS  160U    /* 雷达探针节拍；须 ≥ 一圈扫描（≈156 ms） */

/* 测距提示的新鲜窗口：只认窗口内的新命中，过期回落到仰角保持/搜索阶梯。 */
#define ROBOT_PERC_RANGE_HINT_MS    800U    /* ≈5 圈扫描 */
#define ROBOT_PERC_RANGE_STABLE_M       0.6f  /* 连续两次测距互差上限（m） */
#define ROBOT_PERC_RANGE_STABLE_FRAMES  2U    /* 连续一致次数才判"已确认" */

/* 无雷达固定靶发射：仅 ROBOT_PERC_USE_RADAR=0 时生效，替代雷达测距。
 * 这是配置假设而非测量值；换靶距必须改 RANGE_M。 */
#define ROBOT_VISION_FIRE_ENABLE    1       /* 1 = 允许无雷达按固定值发球 */
#define ROBOT_VISION_FIRE_RANGE_M   2.5f    /* 固定假设靶距（m） */
#define ROBOT_VISION_FIRE_BINS      6U      /* 固定假设回波数（过 FIRE_MIN_BINS） */
#define ROBOT_PERC_MIN_BINS         4U      /* 确认所需最少回波（小腿约 3–4，躯干 7–8） */
#define ROBOT_PERC_HOLD_MS          2000U   /* 目标身份保持窗口 */
#define ROBOT_PERC_AMBIG_RANGE_M    0.5f    /* 两目标近于此距离判为歧义 */
#define ROBOT_PERC_DUAL_ROTATE_MS   1000U   /* 双人模式瞄准目标对调周期 */
#define ROBOT_PERC_DUAL_HOLD_MS     500U    /* 对调目标只剩他一人未见时，保持原瞄准不切人的窗口 */
#define ROBOT_PERC_KF_LEAD_MS       100.0f  /* 卡尔曼预测提前量；冲过头就降到 60–80 */

/* 省赛旧协议直连（无雷达）：只有 K230 仍只发 7 档字符时才改回 1。
 * 打开后横向 '0'..'6' → 方位角、纵向 'a'..'g' → 俯仰，距离用固定值；
 * 雷达/雷达俯仰/弹道表完全不参与，且不检查感知失联（已知降级）。 */
#define ROBOT_PERC_VISION_ONLY        0     /* 1 = 旧协议直连模式 */
#define ROBOT_VISION_DEFAULT_RANGE_M  2.5f  /* 旧协议固定距离（仅发射前置校验） */

/* ------------------------------------------------------ 机械链 -- */
/* 嵌套结构：偏航舵机 → 俯仰舵机 → 发射头，发射头随两轴同时运动。
 * 偏航用普通舵机（TIM9_CH2 / PE6），无位置回读，到位靠脉宽 + 驻留判定
 * （见 yaw_servo.c）；yaw_stepper.c 的步进版不参与当前构建。 */

/* present=0 时 servo.c 只维护状态，不往引脚打脉宽。 */
#define ROBOT_LIDAR_TILT_SERVO_PRESENT  1   /* 雷达俯仰舵机 PB14 / TIM12_CH1；0 = TIM12 不参与编译 */
#define ROBOT_SERVO_YAW_PRESENT         1   /* 偏航舵机 TIM9_CH2 / PE6，50 Hz */

/* 雷达俯仰策略：MODE 与扫描范围见顶部调参区。
 *   0 = 按距离闭环（下面 BOOTSTRAP/HOLD/ALT/AIM_MIN_R 只在本模式参与编译）
 *   1 = 固定中位 0°    2 = 往返扫描 */
#define ROBOT_LIDAR_TILT_FIXED_MID      (ROBOT_LIDAR_TILT_MODE == 1)
#define ROBOT_LIDAR_TILT_SWEEP          (ROBOT_LIDAR_TILT_MODE == 2)

/* 闭环参数：默认距离让波束先落在人身上，否则看不到人→算不出仰角→死锁。 */
#define ROBOT_LIDAR_TILT_BOOTSTRAP_M    2.5f    /* 无距离时的默认仰角距离（m） */
#define ROBOT_LIDAR_TILT_AIM_MIN_R_M    1.5f    /* 算仰角时距离下限（m），截住近距高仰角 */
#define ROBOT_LIDAR_TILT_HOLD_MS        3000U   /* 目标丢失后保持上次仰角的时间 */
#define ROBOT_LIDAR_TILT_BOOT_NEAR_M    1.6f    /* 冷启动搜索阶梯：近档距离（m） */
#define ROBOT_LIDAR_TILT_BOOT_FAR_M     3.0f    /* 冷启动搜索阶梯：远档距离（m） */
#define ROBOT_LIDAR_TILT_ALT_MS         900U    /* 两档交替驻留时间 */

/* ------------------------------------------- 安装几何 [待标定] -- */
/* 以下安装几何量目前均为占位值，需卷尺实测回填。 */
#define ROBOT_LIDAR_HEIGHT_M        0.31f   /* 地面 → 扫描平面（m） */
#define ROBOT_LIDAR_FORWARD_M       0.0f    /* 偏航轴 → 雷达轴，前向（m）；台架先按 0 */
#define ROBOT_LIDAR_LATERAL_M       0.0f    /* 偏航轴 → 雷达轴，横向向右为正（m） */
#define ROBOT_LIDAR_AIM_HEIGHT_M     0.85f  /* 地面 → 雷达瞄准点（腰部）（m） */
#define ROBOT_CAM_HFOV_DEG          60.0f   /* 相机水平视场角；K230 挪开 >10 cm 需补视差 */
#define ROBOT_CAM_BEARING_INVERT    1       /* 1 = 画面左右镜像；人物在左却为正角度改 1 */
#define ROBOT_CAM_YAW_OFFSET_DEG    0.0f    /* 相机光轴与偏航零位偏差 */
/* ROBOT_ENC_COUNTS_PER_M（每米编码器计数）见顶部台架调参区 §7。 */

/* -------------------- 偏航步进参考参数（不参与当前编译） ----------------- */
/* 仅 yaw_stepper.c 使用；当前偏航是舵机（yaw_servo.c）。换回步进需把
 * yaw_stepper.c 加回 Keil 工程、移除 yaw_servo.c，并恢复 app_main 的 USART2 应答。
 * 步进为 42 闭环直驱（PA2/PA3，ZDT Emm 固件，校验 0x6B），无机械硬限位，
 * 只能单圈回零，零点设在行程中间。 */

#define ROBOT_YAW_ADDR              1U      /* 驱动器 ID（出厂 1） */
#define ROBOT_YAW_STEPS_PER_REV     3200U   /* 每圈脉冲 = 360/步距角×细分；上机核对 */
#define ROBOT_YAW_GEAR_RATIO        1.0f    /* 直驱，无减速 */

/* 物理方向：1 = 命令与编码器回读同时取反（必须两边一起翻）。 */
#define ROBOT_YAW_DIR_INVERT        0

#define ROBOT_YAW_MIN_DEG           -60.0f  /* 仅步进：软限位下限；舵机行程看 GIMBAL_YAW_* */
#define ROBOT_YAW_MAX_DEG            60.0f  /* 仅步进：软限位上限 */

/* 定位速度：600 RPM 直驱会"打过去"，视觉跟随时用 300 RPM + ACC。 */
#define ROBOT_YAW_RPM               300U    /* 定位速度（RPM） */
#define ROBOT_YAW_ACC               230U    /* 加速度档（0 = 直接启停） */

/* 到位判定：差 ≤ 窗口且稳定 SETTLE_MS。OK_WINDOW_US / SETTLE_MS 舵机也用。 */
#define ROBOT_YAW_OK_WINDOW_DEG     1.0f    /* 待标定：实测后收紧（仅步进） */
#define ROBOT_YAW_OK_WINDOW_US      20U     /* 舵机偏航软件到位窗口 */
#define ROBOT_YAW_SETTLE_MS         50U     /* 到位稳定时间 */

/* 通信看门狗：超时无回复即判驱动器掉线，拒绝发射。 */
#define ROBOT_YAW_REPLY_TIMEOUT_MS  1000U   /* 回复超时 */
#define ROBOT_YAW_READ_PERIOD_MS     50U    /* 位置轮询周期 */
#define ROBOT_YAW_FLAGS_PERIOD_MS   2000U   /* 0x3B 状态标志轮询周期（诊断） */
#define ROBOT_YAW_HOME_TIMEOUT_MS   20000U  /* 回零超时 */

/* 相邻两帧至少间隔；主循环 10 ms 档下 1 ms 等价"同一拍只发一帧"，
 * 避免驱动器把使能+回零并包回 01 00 EE 6B。 */
#define ROBOT_YAW_CMD_GAP_MS        1U      /* 帧间隔（ms） */

/* 回零模式（手册 5.4.2）：0 就近 / 1 方向 / 2 碰撞 / 3 限位 / 4 绝对零点。
 * 步进无硬限位不能用 2；0 配合一次性 Set O（01 93 88 01 6B）把零点设在中位。 */
#define ROBOT_YAW_HOME_MODE         0U

/* 回零完成需再读一次位置确认在零点附近，防驱动器把上电位置当零点误报。 */
#define ROBOT_YAW_HOME_VERIFY_DEG       1.0f    /* 零点附近容差（°） */
#define ROBOT_YAW_HOME_VERIFY_TIMEOUT_MS 1000U  /* 校验超时 */

/* 无目标/歧义时是否回 0°（两后端都用）：0 = 保持，1 = 回中。
 * 现场取 0，避免雷达掉一拍时"锁定—回正—再锁定"循环。 */
#define ROBOT_YAW_RETURN_ZERO_ON_LOSS 0

#define ROBOT_YAW_RETURN_ZERO_DELAY_MS 1000U /* 丢目标后延迟回零（ms） */

/* 回零重试：上电时驱动器可能未就绪而丢帧，超时/被拒后间隔重试，
 * 次数用完仍失败才锁存故障（故障态不会自恢复）。 */
#define ROBOT_YAW_HOME_RETRY_MS     2000U   /* 重试间隔 */
#define ROBOT_YAW_HOME_MAX_TRIES    5U      /* 最多尝试次数 */

/* ------------------------------------------------------ 舵机 [待标定] -- */
/* TIM9（APB2 / 168 MHz，167 分频 → 1 µs）驱动发射云台，
 * TIM12（APB1 / 84 MHz，83 分频 → 1 µs）驱动雷达塔；
 * 两者 ARR=19999 → 50 Hz，一个 CCR 值即脉宽微秒数。 */
#define ROBOT_SERVO_FRAME_US        20000U  /* 帧周期（µs） */

#define ROBOT_SERVO_GIMBAL_YAW_MID_US      1160U  /* 水平中位（F103 实测 58×20µs） */
#define ROBOT_SERVO_GIMBAL_PITCH_MID_US    1120U  /* 俯仰中位（F103 实测 56×20µs） */

/* 俯仰安装方向与雷达俯仰中位/方向/斜率见顶部调参区。 */

/* 上电姿态：直接进工作角，避免先回 0 再推导致舵机俯仰两下。
 * 雷达启动角 = bootstrap 2.5 m 的腰部仰角 12.2° + 软件偏移；
 * 它是字面量（进 static const 表），改 H_LIDAR/H_AIM/OFFSET 后要手算。 */
#define ROBOT_AIM_PITCH_BOOT_DEG            0.0f  /* 俯仰上电角（°） */
#define ROBOT_LIDAR_TILT_OFFSET_DEG         -6.5f /* 雷达仰角软件偏移，负 = 下压（待标定） */
#if (ROBOT_LIDAR_TILT_FIXED_MID || ROBOT_LIDAR_TILT_SWEEP)
/* 中位/扫描模式：上电停在 0°（1444 µs）。 */
#define ROBOT_LIDAR_TILT_BOOT_DEG           0.0f
#else
#define ROBOT_LIDAR_TILT_BOOT_DEG   (12.2f + ROBOT_LIDAR_TILT_OFFSET_DEG)   /* = 5.7° */
#endif
#define ROBOT_SERVO_PITCH_BOOT_US          1120U  /* 俯仰上电脉宽 */

/* 脉宽 → 角度斜率：2000 µs / 180° = 11.11 µs/°。
 * 中位偏了改 mid_us，不要改斜率（斜率是舵机物理特性）。 */
#define ROBOT_SERVO_US_PER_DEG      11.11f        /* 每度脉宽（µs/°） */

/* 雷达俯仰上电脉宽：与 servo.c 的 pulse_for() 同套换算，由 BOOT_DEG 现算。
 * MODE=1/2：BOOT_DEG=0 → 1444 µs；MODE=0：1444 − 11.11×5.7 = 1381 µs。 */
#if ROBOT_SERVO_LIDAR_TILT_INVERT
#define ROBOT_SERVO_LIDAR_BOOT_US \
    ((uint16_t)(ROBOT_SERVO_LIDAR_TILT_MID_US - \
                ROBOT_SERVO_US_PER_DEG * ROBOT_LIDAR_TILT_BOOT_DEG + 0.5f))
#else
#define ROBOT_SERVO_LIDAR_BOOT_US \
    ((uint16_t)(ROBOT_SERVO_LIDAR_TILT_MID_US + \
                ROBOT_SERVO_US_PER_DEG * ROBOT_LIDAR_TILT_BOOT_DEG + 0.5f))
#endif

/* 写进定时器的脉宽硬限位（µs）；配置层与 bsp_pwm.c 双重钳位，
 * 防超范围顶死舵机持续堵转烧毁。 */
#define ROBOT_SERVO_MIN_US          500U
#define ROBOT_SERVO_MAX_US          2500U

/* 斜坡与死区：50 Hz 帧 20 ms 才锁存一次，无斜坡的 40° 阶跃会撞限位；
 * 死区避免量化噪声导致持续嗡鸣。 */
#define ROBOT_SERVO_SLEW_DEG_S      300.0f  /* 最大角速度（°/s） */
#define ROBOT_SERVO_DEADBAND_US     2U      /* 脉宽死区（µs） */

/* 台架自检开关：1 = 发射俯仰舵机在行程内往返扫，验证 PE5 波形/供电/连杆。
 * 调试行 S目标/当前/脉宽 会变；数值在变而舵机不动 = 硬件问题。
 * ★ 只台架用，不装球、前方无人；验证完改回 0。 */
#define ROBOT_SERVO_SWEEP_TEST      0
#define ROBOT_SERVO_SWEEP_PERIOD_MS 6000U   /* 往返周期（ms） */

/* 台架台阶测试：15/13/10/5/0/-5 逐档保持，量每档实际角度；验证完改回 0。 */
#define ROBOT_SERVO_STEP_TEST       0
#define ROBOT_SERVO_STEP_PERIOD_MS  2000U   /* 每档保持时间 */

/* 台架自检：1 = 雷达俯仰舵机慢速往返扫，用 B11 的 sin/smin 找"打到腰部"的仰角。
 * 打开后 App_Loop 不再调 AimControl_Task，由扫掠独占舵机目标。 */
#define ROBOT_LIDAR_TILT_SWEEP_TEST      0
#define ROBOT_LIDAR_TILT_SWEEP_PERIOD_MS 8000U  /* 往返周期（ms） */

/* 无弹道解时的云台俯仰默认角；真实值由打靶扫掠得到。 */
#define ROBOT_AIM_PITCH_DEFAULT_DEG 0.0f

/* 弹道表为空时 PERSON 模式是否允许用默认俯仰发射：
 * 0 = 拒绝（最保守，但表扫完前一球都发不出去）；1 = 允许（台架/赛前演示）。
 * 让"现在能不能发球"是写死的决定，而非默认行为。 */
#define ROBOT_ALLOW_UNCALIBRATED_PITCH 1

/* ---- 视觉俯仰映射 ----
 * 相机固定在立柱上（不在云台上），K230 的 v 只反映目标画内高度；
 * 7 区表是经验高度映射：人落在哪区就把炮口放到该区预标定位。
 * v（0=顶，1=底）取躯干质心；站立约 4 区、弯腰 5 区，6/7 基本不出现。
 * 弹道表有解时以弹道俯仰为准，本映射让位。V_GAIN/V_STEP 为旧增量闭环
 * 常数，改直接映射后不再使用，仅保留旧引用。 */
#define ROBOT_AIM_PITCH_FROM_VISION  1      /* 1 = 视觉俯仰走脉宽表 */
#define ROBOT_CAM_VFOV_DEG           45.0f  /* 待标定：相机竖直视场角 */
#define ROBOT_AIM_PITCH_V_GAIN       0.5f   /* 旧增量闭环，已不用 */
#define ROBOT_AIM_PITCH_V_DEADBAND   0.02f  /* 旧增量闭环，已不用 */
#define ROBOT_AIM_PITCH_V_STEP_DEG   0.5f   /* 旧增量闭环，已不用 */

/* K230 纵向 7 区 → 俯仰角度（区 1=顶，7=底），仅弹道表有解时用。
 * 视觉路径直接用顶部脉宽表，两组数值不一一对应；改这里不影响视觉俯仰。
 * 历史值（F103）：1=+20 2=+15 3=+10 4=+5 5=+2 6=0 7=0。 */
#define ROBOT_AIM_PITCH_ZONE_0_DEG   20.0f
#define ROBOT_AIM_PITCH_ZONE_1_DEG   15.0f
#define ROBOT_AIM_PITCH_ZONE_2_DEG   10.0f
#define ROBOT_AIM_PITCH_ZONE_3_DEG    5.0f
#define ROBOT_AIM_PITCH_ZONE_4_DEG    2.0f
#define ROBOT_AIM_PITCH_ZONE_5_DEG    0.0f
#define ROBOT_AIM_PITCH_ZONE_6_DEG    0.0f

/* 7 区脉宽表（PULSE_0 = 区域 7 底部 … PULSE_6 = 区域 1 顶部），数值见顶部调参区。 */

/* 方向配错时编译期就报错，不要等上电把舵机顶死。 */
#if !(ROBOT_AIM_PITCH_PULSE_0 < ROBOT_AIM_PITCH_PULSE_1 && \
      ROBOT_AIM_PITCH_PULSE_1 < ROBOT_AIM_PITCH_PULSE_2 && \
      ROBOT_AIM_PITCH_PULSE_2 < ROBOT_AIM_PITCH_PULSE_3 && \
      ROBOT_AIM_PITCH_PULSE_3 < ROBOT_AIM_PITCH_PULSE_4 && \
      ROBOT_AIM_PITCH_PULSE_4 < ROBOT_AIM_PITCH_PULSE_5 && \
      ROBOT_AIM_PITCH_PULSE_5 < ROBOT_AIM_PITCH_PULSE_6)
#error "俯仰 7 区脉宽必须递增（PULSE_0 = 区域 7）"
#endif

/* 台架轮转：1 = 无目标时按 1.5 s 轮转区域 4/5/6/7/3/2/1，确认顶部不顶死。 */
#define ROBOT_GIMBAL_PITCH_ZONE_TEST 0
#define ROBOT_AIM_PITCH_TOLERANCE_US 20U    /* 脉宽到位容差（µs） */

/* 语音「抬头/低头」对自动瞄准脉宽的叠加偏移：每次 ±3°，连续累加。
 * 外限取整张 7 区脉宽表的跨度（区域 7→1 = 270 µs ≈ 24°）；
 * 实际偏移在 NudgePitchCdeg 里按当前基准钳到 PULSE_0..PULSE_6，
 * 保证抬头最多到区域 1（1280 µs）、低头最多到区域 7（1010 µs），
 * 不会顶出机械行程。只有「默认模式」清零，「停止」/超时不改。 */
#define ROBOT_AIM_MANUAL_PITCH_MAX_US \
    (ROBOT_AIM_PITCH_PULSE_6 - ROBOT_AIM_PITCH_PULSE_0) /* 270 µs */
#define ROBOT_AIM_MANUAL_PITCH_MAX_CDEG 300   /* 单次命令最多 ±3° */

/* ---- 距离 → 出球速度（弹道表为空时的回退）----
 * 表为近慢远快、区间线性插值、≥3.0 m 取 480‰；数值见顶部调参区。
 * 这是占空比而非物理速度（无轮速传感器）；>3.0 m 时俯仰固定到远距脉宽。 */

/* 远距锁存：进入需连续 RANGE_STABLE_FRAMES 次测距 >3.0 m；
 * 回差 3.0→2.8 m 防抖动；雷达不新鲜时保持 1500 ms 后才放弃。 */
#define ROBOT_AIM_FAR_EXIT_M            2.8f    /* 退出距离（m） */
#define ROBOT_AIM_FAR_HOLD_MS           1500U   /* 断流保持（ms） */

/* 远距锁存需视觉同意：K230 纵向中心须在画面上半部（v 小 = 目标高/远）。
 * 蹲低的人 v ≥0.66，站立远目标 v≈0.28–0.47；0.52 进入 / 0.60 退出 形成回差。 */
#define ROBOT_AIM_FAR_ENTER_VERT        0.52f   /* 进入：v 上限 */
#define ROBOT_AIM_FAR_EXIT_VERT         0.60f   /* 退出：v 上限 */

/* 丢目标后保持最后俯仰脉宽的时间；雷达仍有新鲜测距时持续刷新，
 * 所以衡量的是"视觉和雷达都看不见"的时长。 */
#define ROBOT_AIM_PITCH_HOLD_MS         1000U

/* 占空比死区（‰）：每次写目标都重启稳定计时，写得过勤会让 IsReady 恒假；
 * 10‰ ≈ 2.5 m 处 7 cm。 */
#define ROBOT_LAUNCH_DUTY_QUANT          10

/* 测距调速低通与野值门限：雷达 160 ms 原始测距抖动 ±0.5 m，
 * 中段斜率会放大成 5% 转速；先一阶低通，大跳变需连续 N 帧才认。 */
#define ROBOT_LAUNCH_DUTY_RANGE_EMA_SHIFT   2     /* 一阶低通，alpha=1/4，τ≈0.6 s */
#define ROBOT_LAUNCH_DUTY_RANGE_JUMP_M      0.8f  /* 单帧野值门限（m） */
#define ROBOT_LAUNCH_DUTY_RANGE_JUMP_N      2U    /* 大跳变需连续帧数 */
/* 自动调速死区：低通后残留抖动不改写目标（每次写都会重启稳定计时）；
 * 20‰ ≈ 2.5 m 处 14 cm。 */
#define ROBOT_LAUNCH_DUTY_AUTO_QUANT        20

/* 瞄准就绪：云台未到位就发球会打偏，必须等舵机真正到位。 */
#define ROBOT_AIM_TOLERANCE_DEG     1.5f    /* 方位到位容差（°） */
#define ROBOT_AIM_SETTLE_MS         50U     /* 到位稳定时间 */

/* 水平 7 区表端点 860..1500 µs（相对 1160 中位右侧 340、左侧 300，不对称），
 * 数值见顶部调参区。角度按 6.67 µs/° 折算并饱和到 ±45°，控制/到位只看脉宽。
 * ★ MIN/MAX_DEG 供 aim_control 判断"目标是否在行程内"，不能按脉宽收窄，
 *   否则最左目标会被误判够不着。 */
#define ROBOT_SERVO_GIMBAL_YAW_MIN_DEG    -45.0f /* 行程下限（°） */
#define ROBOT_SERVO_GIMBAL_YAW_MAX_DEG     45.0f /* 行程上限（°） */
#define ROBOT_SERVO_GIMBAL_YAW_US_PER_DEG   6.67f /* 脉宽→角度斜率（µs/°） */
#define ROBOT_SERVO_GIMBAL_YAW_PULSE_MIN   860U   /* 左端不顶死脉宽（2026-11-25 台架确认） */
#define ROBOT_SERVO_GIMBAL_YAW_PULSE_MAX  1800U   /* 右端不顶死脉宽（2026-11-25 台架确认） */
#define ROBOT_SERVO_GIMBAL_YAW_BOOT_US    1160U   /* 上电脉宽 */

/* 水平区切换滞回与防抖：防人在白线附近时分区来回跳。 */
#define ROBOT_YAW_ZONE_HYST_DEG       1.5f  /* 分区滞回（°） */
#define ROBOT_YAW_ZONE_DEBOUNCE       2U    /* 防抖帧数 */

#define ROBOT_SERVO_GIMBAL_PITCH_MIN_DEG    0.0f  /* 最低 0° */
#define ROBOT_SERVO_GIMBAL_PITCH_MAX_DEG   20.0f  /* 最高仰 20° */

/* 雷达俯仰软限位（°）；扫描要求 -10~+5°，上限按支架留 35°。
 * 2026-11-25 台架确认 -10° 端不顶支架、不持续嗡鸣。 */
#define ROBOT_SERVO_LIDAR_TILT_MIN_DEG     (-10.0f) /* 下限；2026-11-25 台架确认不撞支架 */
#define ROBOT_SERVO_LIDAR_TILT_MAX_DEG      35.0f   /* 上限；2026-11-25 台架确认不顶支架 */

/* --------------------------------------------------- 待标定项 -- */
/* X-macro 自计数列表：每项一行，启动日志打印各项名与 CFG pending=<n>。
 * 某项量出真值后删掉对应那行，计数自动减一；不要手改数字。目标清零。 */
#define ROBOT_PENDING_CFG_LIST(X)              \
    X(ROBOT_LIDAR_HEIGHT_M)                    \
    X(ROBOT_LIDAR_FORWARD_M)                   \
    X(ROBOT_LIDAR_LATERAL_M)                   \
    X(ROBOT_LIDAR_FORWARD_OFFSET_DEG)          \
    X(ROBOT_LAUNCH_DUTY_MIN_PERMILLE)          \
    X(ROBOT_LAUNCH_DUTY_MAX_PERMILLE)          \
    X(ROBOT_LIDAR_AIM_HEIGHT_M)                \
    X(ROBOT_CAM_HFOV_DEG)                      \
    X(ROBOT_CAM_VFOV_DEG)                      \
    X(ROBOT_CAM_YAW_OFFSET_DEG)                \
    X(ROBOT_ENC_COUNTS_PER_M)                  \
    X(ROBOT_SERVO_GIMBAL_PITCH_MID_US)         \
    X(ROBOT_SERVO_LIDAR_TILT_MID_US)           \
    X(ROBOT_SERVO_GIMBAL_YAW_PULSE_MIN)        \
    X(ROBOT_SERVO_GIMBAL_YAW_PULSE_MAX)        \
    X(ROBOT_YAW_OK_WINDOW_US)                  \
    X(ROBOT_SERVO_GIMBAL_PITCH_MIN_DEG)        \
    X(ROBOT_SERVO_GIMBAL_PITCH_MAX_DEG)        \
    X(ROBOT_SERVO_LIDAR_TILT_MIN_DEG)          \
    X(ROBOT_SERVO_LIDAR_TILT_MAX_DEG)          \
    X(ROBOT_LIDAR_TILT_OFFSET_DEG)             \
    X(ROBOT_AIM_PITCH_DEFAULT_DEG)

#define ROBOT_CFG_ADD_ONE(name) + 1
#define ROBOT_CFG_PENDING_COUNT \
    (0 ROBOT_PENDING_CFG_LIST(ROBOT_CFG_ADD_ONE))

#ifdef __cplusplus
}
#endif

#endif /* ROBOT_CONFIG_H */
