/**
 * @file    yaw_stepper.h
 * @brief   偏航轴接口（Yaw_*）。
 *
 * ============================================================================
 * 〇、★ 当前构建用的是舵机后端，不是步进
 * ============================================================================
 *   参与编译的实现是 yaw_servo.c（普通舵机，TIM9_CH2 / PE6）：
 *   没有位置回读，Yaw_Init 直接把状态置为"已在中位、在线"，
 *   不需要回零；"到位"是脉宽写入后驻留 ROBOT_YAW_SETTLE_MS 的软件判定。
 *   同理，舵机后端下 Yaw_GetMeasuredDeg() 是由**已写入的脉宽**反算的
 *   标称角，不是传感器实测。
 *
 *   本文件后面的步进内容（yaw_stepper.c）保留在磁盘上作参考，
 *   **没有加入 Keil 工程**。要换回步进时：把 yaw_stepper.c 加回工程、
 *   从工程里移除 yaw_servo.c，并恢复 app_main 里 USART2 的应答路径。
 *
 * ============================================================================
 * 一、步进版本的说明（仅在换回步进时适用）
 * ============================================================================
 * 为什么偏航曾经不用舵机，改用步进：
 * 舵机没有位置回读，"到位"只能靠等够时间再假设它到了。
 * 这台 42 步进自带磁编码器，能把**真实角度**读回来：
 *
 *   - "云台到位"从"假设"变成"测量"
 *   - 掉步可以查出来（读数对不上目标就是没到）
 *   - 不占定时器通道（走串口）
 *
 * 代价是要处理：串口协议、回零、驱动器掉线、故障锁存。也就是本文件的内容。
 *
 * ============================================================================
 * 二、硬件与协议
 * ============================================================================
 *   接线：USART2  PA2(F407_TX → 电机 R/A/H) / PA3(F407_RX ← 电机 T/B/L)
 *   参数：115200 8N1，地址 1，Emm 固件，校验固定 0x6B
 *
 * 帧格式（手册第 5 章，多字节字段一律**大端**，最后字节固定 0x6B）：
 *   位置模式  地址 | FD | 方向 | 转速(2) | 加速度(1) | 脉冲数(4) | 运动模式(1) | 同步(1) | 6B
 *   读位置    地址 | 36 | 6B
 *             回：地址 | 36 | 符号(1) | 脉冲数(4) | 6B
 *   回零      地址 | 9A | 回零模式(1) | 同步(1) | 6B
 *   立即停止  地址 | FE | 98 | 同步(1) | 6B
 *   使能      地址 | F3 | AB | 使能(1) | 同步(1) | 6B
 *
 * ============================================================================
 * 三、★★ 两套完全不同的"角度单位"——这是本项目最容易搞错的地方
 * ============================================================================
 *
 *   ① 命令里的"脉冲数"（Yaw_DegToPulses 用这套）
 *      细分 16 × 1.8°电机 = 每圈 3200 个脉冲
 *      1 个脉冲 = 360/3200 = 0.1125°
 *      对应 robot_config.h 的 ROBOT_YAW_STEPS_PER_REV = 3200
 *
 *   ② 回读里的"位置"（Yaw_RawReplyDeg 用这套）
 *      驱动器返回的是**编码器计数**，不是脉冲数！
 *      每圈 65536 个计数，1 个计数 = 360/65536 = 0.0055°
 *      ★ 两者相差 65536/3200 = 20.48 倍。
 *        把回读值当脉冲数换算，角度会大 20 倍，
 *        表现是"命令转 30°，读回来 614°"，非常迷惑。
 *
 * ============================================================================
 * 四、回零的特殊约束
 * ============================================================================
 * 偏航轴上**没有机械硬限位**，所以：
 *   - 只能用单圈回零（ROBOT_YAW_HOME_MODE = 0，单圈就近）
 *   - 零点必须放在行程中位，这样整个行程都落在一圈之内，
 *     读回来的角度不会在 0/360 之间跳变
 *
 * ★ 驱动器掉线 = 位置参考丢失。急停切断 VM_BUS 时正是这种情况。
 *   所以一旦检测到掉线，固件会主动把"已回零"标记作废，等它回来后
 *   自动重新回零。**绝不能把"已回零"当成永久状态**，否则急停之后
 *   会在一个未知角度上允许发射。
 *
 * ★ 上电回零必须"等握手"：F407 起来得比驱动器早得多，开机那一帧回零
 *   会被整个丢掉。所以 Yaw_Init 只记下"需要回零"，真正发出要等
 *   Yaw_Task 看到驱动器回过话（在线）之后。回零超时或驱动器拒绝后，
 *   隔 ROBOT_YAW_HOME_RETRY_MS 自动重试，最多 ROBOT_YAW_HOME_MAX_TRIES 次，
 *   用完仍失败才锁存故障。没有这套重试，一次开机丢帧就会永久停在
 *   "锁着当前角度、不许发射"。
 *
 * ============================================================================
 * 五、上机前必须确认的驱动器参数（任一不对都会表现为"用不了"）
 * ============================================================================
 *   P_Serial   = UART_FUN   否则 R/A/H、T/B/L 不是串口，一帧都收不到
 *   MStep      = 16         即 3200 脉冲/圈，和 STEPS_PER_REV 对上
 *   UartBaud   = 115200
 *   Checksum   = 0x6B
 *   ID_Addr    = 1          和 ROBOT_YAW_ADDR 对上
 *   控制模式    = 闭环 FOC   开环最高只有 200–400 RPM，而我们命令 600 RPM
 *
 * ★ 还有一条血的教训：**编码器必须先做过校准**。
 *   新驱动器/重装过电机的板子如果没校准，编码器反馈是错的，
 *   闭环会变成正反馈 → 命令它转一点，它就一直转、停不下来（飞车）。
 *   校准命令是 01 06 45 6B，校准期间驱动器不回应任何串口命令（约 20 s）。
 *
 * ★ 判断驱动器有没有电，只看总线电压（读 0x24）。屏幕亮、串口能回话
 *   都不代表有电——USB-TTL 的漏电流足以点亮屏幕和维持串口。
 */

#ifndef YAW_STEPPER_H
#define YAW_STEPPER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- 协议常量 ---------------------------------------------------------- */
#define YAW_ZDT_TAIL        0x6BU   /* 帧尾校验字节，Emm 固件固定值 */
#define YAW_CAP_LEN         48U     /* 调试用原始字节捕获长度（见 Yaw_GetCapture） */

#define YAW_ZDT_FUNC_POS    0xFDU   /* 功能码：位置模式 */
#define YAW_ZDT_FUNC_READ   0x36U   /* 功能码：读取实时位置 */
#define YAW_ZDT_FUNC_HOME   0x9AU   /* 功能码：触发回零 */
#define YAW_ZDT_FUNC_FLAGS  0x3BU   /* 功能码：读状态标志（编码器/回零） */
#define YAW_ZDT_FUNC_STOP   0xFEU   /* 功能码：立即停止 */
#define YAW_ZDT_SUB_STOP    0x98U   /* 立即停止的辅助码 */
#define YAW_ZDT_FUNC_ENABLE 0xF3U   /* 功能码：电机使能 */
#define YAW_ZDT_SUB_ENABLE  0xABU   /* 使能的辅助码 */
#define YAW_ZDT_FUNC_SET_ZERO 0x93U /* 功能码：设置单圈回零零点 */
#define YAW_ZDT_SUB_SET_ZERO  0x88U /* 辅助码：当前位置设为零点 */

/* ---- 驱动器回包的"状态字节"含义 ---------------------------------------- */
#define YAW_ZDT_ACK         0x02U   /* 命令被接受 */
#define YAW_ZDT_AT_ZERO     0x12U   /* 回零时：本来就在零点 */
#define YAW_ZDT_AT_LIMIT    0x22U   /* 回零时：限位已触发 */
#define YAW_ZDT_DONE        0x9FU   /* 动作完成（到位） */
#define YAW_ZDT_ERR_PARAM   0xE2U   /* 条件不满足 / 参数非法（如没上电、开环模式） */
#define YAW_ZDT_ERR_FORMAT  0xEEU   /* 帧格式错误 */

/* 运动模式：脉冲数是"相对于坐标零点的绝对位置" */
#define YAW_ZDT_MOVE_ABS_ZERO  1U

/* ---- 帧构造：返回写进 out 的字节数 ------------------------------------- */
/**
 * @brief  构造位置模式帧（13 字节）。
 * @param  out       输出缓冲，至少 13 字节
 * @param  addr      驱动器地址（本项目固定 1）
 * @param  cw        true = 顺时针，false = 逆时针
 * @param  rpm       转速，0~3000
 * @param  acc       加速度档位 0~255，0 = 直接启停、不做加减速曲线
 * @param  pulses    脉冲数（★ 3200/圈，不是编码器计数）
 * @param  move_mode 0 = 相对上一目标，1 = 绝对（相对零点），2 = 相对当前位置
 * @param  sync      0 = 立即执行，1 = 先缓存等同步命令
 * @return 写入的字节数（13）
 */
uint8_t Yaw_BuildPos(uint8_t *out, uint8_t addr, bool cw, uint16_t rpm,
                     uint8_t acc, int32_t pulses, uint8_t move_mode, bool sync);

/** @brief 构造读位置帧（3 字节）。回复是 8 字节：地址|36|符号|脉冲(4)|6B。 */
uint8_t Yaw_BuildReadPos(uint8_t *out, uint8_t addr);

/**
 * @brief 构造"读状态标志"帧（3 字节）：地址|3B|6B。
 *
 * 回复（4 字节）的 bit 定义见手册 5.4.4：
 *   bit0 Enc_Rdy  编码器就绪
 *   bit1 Cal_Rdy  编码器校准完成
 *   bit2 Org_SF   回零标志（与 bit3 组合表示回零状态）
 *   bit3 Org_CF
 *   bit4 Otp_TF   过温
 *   bit5 Ocp_TF   过流
 * ★ 回零被拒（EE）时，先看这两个就绪位：编码器没校准的话回零是没意义的。
 */
uint8_t Yaw_BuildReadFlags(uint8_t *out, uint8_t addr);

/** @brief 构造回零帧（5 字节）。home_mode 0 = 单圈就近（本项目用这个）。 */
uint8_t Yaw_BuildHome(uint8_t *out, uint8_t addr, uint8_t home_mode, bool sync);

/** @brief 构造立即停止帧（5 字节）。 */
uint8_t Yaw_BuildStop(uint8_t *out, uint8_t addr, bool sync);

/** @brief 构造使能帧（6 字节）。enable=false 会松开轴（可以手拧动）。 */
uint8_t Yaw_BuildEnable(uint8_t *out, uint8_t addr, bool enable, bool sync);

/**
 * @brief 构造“设置单圈回零零点”帧（5 字节）：地址|0x93|0x88|存储|0x6B。
 *
 * ★ 这条命令会把**当前位置**设成零点。只能在机械中位手动摆正后、
 *   一次性标定时发送；正常上电流程绝不能自动调用。
 */
uint8_t Yaw_BuildSetZero(uint8_t *out, uint8_t addr, bool store);

/* ---- 角度 ↔ 脉冲（★ 3200/圈那套单位） ---------------------------------- */
/** @brief 轴角度（度）→ 脉冲数。例：90° → 800 脉冲。 */
int32_t Yaw_DegToPulses(float axis_deg);

/** @brief 脉冲数 → 轴角度（度）。 */
float Yaw_PulsesToDeg(int32_t pulses);

/* ---- 回包解析（纯函数，不碰硬件，可在主机上测） ------------------------ */
/**
 * @brief  把回读的编码器原始值换算成角度（★ 65536/圈那套单位）。
 *
 * @param  negative 符号位：1 表示负
 * @param  raw      编码器计数
 * @return 轴角度，已折叠到 (-180, +180]，避免单圈零点处跳变
 *
 * ★ 这里取的是 raw 的低 16 位。轴是单圈的，所以高位不用管。
 */
float Yaw_RawReplyDeg(uint8_t negative, uint32_t raw);

/** @brief 解析 "地址 36 符号 脉冲(4) 6B" 的读位置回复。 */
bool Yaw_ParsePos(const uint8_t *buf, uint16_t len, float *axis_deg);

/**
 * @brief  取短回复里的状态字节。
 * @return 状态字节；如果这帧不是"短回复"（比如它是读位置回复），返回 0
 *
 * ★ 读位置回复的 byte[2] 是**符号位**不是状态码，所以必须先排除掉，
 *   否则会把"负方向"误判成"状态 0x01"。
 */
uint8_t Yaw_ParseCode(const uint8_t *buf, uint16_t len);

/* ---- 运行时 ------------------------------------------------------------ */
/**
 * 发送函数指针。把"怎么发"注入进来，是为了让本模块在主机上可以脱离
 * 硬件做单元测试（测试里塞一个假函数就能回放协议）。
 */
typedef void (*YawSendFn)(const uint8_t *data, uint16_t len);

/** @brief 初始化。send 是实际发送函数，now_ms 是初始时刻。 */
void Yaw_Init(YawSendFn send, uint32_t now_ms);

/**
 * @brief  每 10 ms 调用：发轮询、判到位、跑看门狗。
 *
 * 三件事：
 *   1. 按 ROBOT_YAW_READ_PERIOD_MS 周期发读位置命令
 *   2. 超过 ROBOT_YAW_SETTLE_MS 稳定在窗口内 → 判定到位
 *   3. 超过 REPLY_TIMEOUT 没收到任何回包 → 判离线、作废回零标记
 */
void Yaw_Task(uint32_t now_ms);

/**
 * @brief  喂一个收到的字节，内部负责拼帧。
 *
 * 驱动器回包**没有长度字段**，所以帧长靠功能码判断：
 *   功能码 0x36（读位置） → 8 字节
 *   其它                  → 4 字节
 *
 * 首字节不等于本机地址的字节直接丢弃——这正是"总线上有别的设备"时
 * 不会把状态机搞乱的原因。
 */
void Yaw_FeedByte(uint8_t byte, uint32_t now_ms);

/** @brief 喂一个已经拼好的完整帧（测试用）。 */
void Yaw_OnFrame(const uint8_t *buf, uint16_t len, uint32_t now_ms);

/**
 * @brief  命令偏航转到指定角度。
 * @return false = 超出软限位（ROBOT_YAW_MIN_DEG / MAX_DEG），请求被拒绝
 *
 * @note   与舵机的 Servo_SetAngle 不同：这里超限是**直接拒绝**，不钳位。
 *         因为偏航是瞄准轴，"差不多"没有意义，宁可让上层收到失败。
 */
bool Yaw_SetAngleDeg(float deg);

/**
 * @brief  按 K230 横向 7 区索引设置偏航目标（0 = 画面最左，6 = 最右）。
 *
 * 内部直接使用 F103 实测脉宽表，不再经过线性角度换算。区索引已包含
 * ROBOT_SERVO_GIMBAL_YAW_INVERT 的机械方向修正。
 */
bool Yaw_SetZone(uint8_t zone);

/**
 * @brief  连续方位 → 偏航目标，替代 7 档台阶。
 *
 * 在 7 个区中心之间线性插值，端点与 Yaw_SetZone 完全一致，中间不再
 * 卡 100 µs（≈15°）。带 ~10 µs 死区，稳态抖动不会反复打断到位判定。
 *
 * @param  bearing_deg 感知层输出的方位角（正 = 画面右侧）
 * @return 恒为 true；超出行程由脉宽钳位处理
 */
bool Yaw_SetBearingDeg(float bearing_deg);

/** @brief 急停：立即停止并丢弃目标。到位标记随之失效。 */
void Yaw_Stop(void);

/**
 * @brief  发起回零。
 * @return false = 发送失败
 * @note   回零完成之前 Yaw_IsHomed() 一直是 false，FIRE 会被拒绝。
 */
bool Yaw_RequestHome(uint32_t now_ms);

/**
 * @brief 一次性标定：把当前位置设为单圈回零零点并存储。
 *
 * ★ 调用前必须手动把偏航轴摆到机械中位。成功返回只代表帧已发出并被接收，
 *   不代表机械位置正确；随后应重新回零并核对 Y≈0。
 */
bool Yaw_SetHomeZero(uint32_t now_ms);

/** @brief 读目标角度（度）。 */
float Yaw_GetTargetDeg(void);

/** @brief 读实测角度（度）——这是驱动器回读的真实值，不是推算的。 */
float Yaw_GetMeasuredDeg(void);

/** @brief 是否"已经到位并稳定保持"（误差在窗口内持续 SETTLE_MS）。 */
bool Yaw_IsAtTarget(void);

/** @brief 是否已回零。**没回零就不允许发射**。 */
bool Yaw_IsHomed(void);

/** @brief 驱动器最近是否在线（REPLY_TIMEOUT 内收到过回包）。 */
bool Yaw_IsOnline(uint32_t now_ms);

/** @brief 驱动器是否报过故障（参数错误、堵转、过流等）。 */
bool Yaw_HasFault(void);

/** @brief 清除故障标志（驱动器侧的问题解决后由上层调用）。 */
void Yaw_ClearFault(void);

/**
 * @brief  最近一次状态回包的字节，0 表示还没收到过。
 * @note   0x02 = 命令被接受、0x9F = 动作完成、0xE2 = 条件不满足、
 *         0xEE = 帧格式错。调试行里的 `s%02X` 就是它。
 */
uint8_t Yaw_GetLastStatus(void);

/**
 * @brief  最近一次状态回包对应的功能码。
 * @note   0xF3 使能 / 0x9A 回零 / 0xFD 位置 / 0x36 读位置（位置回复不记录）。
 *         和 Yaw_GetLastStatus() 一起看，才知道是**哪条命令**被拒。
 */
uint8_t Yaw_GetLastFunc(void);

/** @brief 最近一次 0x3B 状态标志（bit0 Enc_Rdy / bit1 Cal_Rdy / bit2-3 回零）。 */
uint8_t Yaw_GetFlags(void);

/** @brief 已发起的回零次数（上限 ROBOT_YAW_HOME_MAX_TRIES）。调试行 `n%d`。 */
uint8_t Yaw_GetHomeTries(void);

/**
 * @brief  原始字节捕获：**最近** YAW_CAP_LEN 个收到的字节。
 *
 * ★ 只用于诊断。驱动器回包没有长度字段，帧长全靠功能码推断，一旦猜错，
 *   我们看到的"帧"可能是拼错的。这个捕获绕开拼帧逻辑，把线上真实字节
 *   原样存下来，用来判定 `s00EE` 这类怪回复到底是驱动器发的还是我们拼的。
 *   用环形缓冲只留最近一段，是因为驱动器上电比 F407 晚：开机头一段
 *   全是悬空噪声，只有最近一段才包含真正的收发往返。
 *
 * @param  buf 输出缓冲首地址（内部静态数组，不要释放、不要写）
 * @return 已捕获的字节数（0 表示一个字节都没收到）
 */
uint8_t Yaw_GetCapture(const uint8_t **buf);

/** @brief 累计收到的字节数，用来判断串口上到底有没有流量。 */
uint32_t Yaw_GetRxTotal(void);

/**
 * @brief  最近一段**发送**的字节，用于和 Yaw_GetCapture 对比。
 *
 * ★ 如果收和发的内容按同样节奏重复出现，那说明 RX 上看到的是我们自己的
 *   回显（TX/RX 串扰或驱动器回显），而不是驱动器应答，位置解析结果也就
 *   不可信。
 */
uint8_t Yaw_GetTxCapture(const uint8_t **buf);

#ifdef __cplusplus
}
#endif

#endif /* YAW_STEPPER_H */
