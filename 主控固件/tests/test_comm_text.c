/**
 * Host test for the App text-joystick path in comm_app.c.
 * Build:
 *   gcc -std=c99 -Wall -Wextra -O2 test_comm_text.c stub_bsp.c \
 *       ../App/comm_app.c ../App/comm_protocol.c -I../App -I../BSP \
 *       -o test_comm_text
 */

#include "comm_app.h"
#include "comm_protocol.h"
#include "robot_config.h"
#include "stub_bsp.h"

#include <stdio.h>
#include <string.h>

static int g_fail;

#define CHECK(c) do { \
    if (!(c)) { \
        printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
        g_fail++; \
    } \
} while (0)

static int16_t payload_i16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void feed_str(const char *s)
{
    stub_uart_rx_push((const uint8_t *)s, (uint16_t)strlen(s));
}

static void feed_bytes(const uint8_t *p, uint16_t n)
{
    stub_uart_rx_push(p, n);
}

static bool poll_line(CommFrame_t *f, uint32_t now_ms)
{
    bool dup = true;

    if (!Comm_Poll(f, now_ms, &dup)) {
        return false;
    }
    CHECK(!dup);
    return true;
}

/* [joystick,LX,LY,RX,RY] → 左右 mm/s。LY 前进/后退，RX 右转/左转。 */
static void test_direction_and_clamp(void)
{
    CommFrame_t f;

    stub_bsp_reset();
    Comm_Init();

    feed_str("[joystick,0,100,0,0]\r\n");
    CHECK(poll_line(&f, 1000U));
    CHECK(f.src == COMM_SRC_APP);
    CHECK(f.seq == 0U);
    CHECK(f.cmd == COMM_CMD_CHASSIS_VEL);
    CHECK(f.len == 4U);
    CHECK(f.arg == f.payload[0]);
    CHECK(payload_i16(&f.payload[0]) == ROBOT_CHASSIS_APP_FWD_FULL_MMPS);
    CHECK(payload_i16(&f.payload[2]) == ROBOT_CHASSIS_APP_FWD_FULL_MMPS);

    feed_str("[joystick,0,-100,0,0]\n");
    CHECK(poll_line(&f, 1010U));
    CHECK(payload_i16(&f.payload[0]) == -ROBOT_CHASSIS_APP_FWD_FULL_MMPS);
    CHECK(payload_i16(&f.payload[2]) == -ROBOT_CHASSIS_APP_FWD_FULL_MMPS);

    /* RX>0 = 右转：左轮向前、右轮向后。 */
    feed_str("[joystick,0,0,100,0]\n");
    CHECK(poll_line(&f, 1020U));
    CHECK(payload_i16(&f.payload[0]) ==
          (ROBOT_CHASSIS_APP_TURN_FULL_MMPS * ROBOT_CHASSIS_APP_TURN_SIGN));
    CHECK(payload_i16(&f.payload[2]) ==
          -(ROBOT_CHASSIS_APP_TURN_FULL_MMPS * ROBOT_CHASSIS_APP_TURN_SIGN));

    feed_str("[joystick,0,0,-100,0]\n");
    CHECK(poll_line(&f, 1030U));
    CHECK(payload_i16(&f.payload[0]) ==
          -(ROBOT_CHASSIS_APP_TURN_FULL_MMPS * ROBOT_CHASSIS_APP_TURN_SIGN));
    CHECK(payload_i16(&f.payload[2]) ==
          (ROBOT_CHASSIS_APP_TURN_FULL_MMPS * ROBOT_CHASSIS_APP_TURN_SIGN));

    /* 满杆 + 满转：合成后钳到 VEL_MAX（左 400+300→400，右 400−300=100）。 */
    feed_str("[joystick,0,100,100,0]\n");
    CHECK(poll_line(&f, 1040U));
    CHECK(payload_i16(&f.payload[0]) == ROBOT_CHASSIS_VEL_MAX_MMPS);
    CHECK(payload_i16(&f.payload[2]) ==
          (ROBOT_CHASSIS_APP_FWD_FULL_MMPS -
           ROBOT_CHASSIS_APP_TURN_FULL_MMPS * ROBOT_CHASSIS_APP_TURN_SIGN));

    feed_str("[joystick,0,-100,-100,0]\n");
    CHECK(poll_line(&f, 1050U));
    CHECK(payload_i16(&f.payload[0]) == -ROBOT_CHASSIS_VEL_MAX_MMPS);
    CHECK(payload_i16(&f.payload[2]) ==
          -((ROBOT_CHASSIS_APP_FWD_FULL_MMPS -
             ROBOT_CHASSIS_APP_TURN_FULL_MMPS * ROBOT_CHASSIS_APP_TURN_SIGN)));

    /* 空格容错（左 400−300=100，右 400+300→400）。 */
    feed_str("[joystick, 0, 100, -100, 0]\r\n");
    CHECK(poll_line(&f, 1060U));
    CHECK(payload_i16(&f.payload[0]) ==
          (ROBOT_CHASSIS_APP_FWD_FULL_MMPS -
           ROBOT_CHASSIS_APP_TURN_FULL_MMPS * ROBOT_CHASSIS_APP_TURN_SIGN));
    CHECK(payload_i16(&f.payload[2]) == ROBOT_CHASSIS_VEL_MAX_MMPS);

    /* 处理完就空了。 */
    CHECK(!Comm_Poll(&f, 1070U, NULL));
}

/* 一帧文本跨两次 Comm_Poll 到达。 */
static void test_split_line(void)
{
    CommFrame_t f;

    stub_bsp_reset();
    Comm_Init();

    feed_str("[joystick,0,10");
    CHECK(!Comm_Poll(&f, 1000U, NULL));
    feed_str("0,0,0]\r\n");
    CHECK(poll_line(&f, 1010U));
    CHECK(payload_i16(&f.payload[0]) == ROBOT_CHASSIS_APP_FWD_FULL_MMPS);
}

/* 文本行中间夹一帧二进制：半行作废，二进制照常解析。 */
static void test_binary_interleaved(void)
{
    CommFrame_t f;
    uint8_t frame[COMM_FRAME_SIZE];

    stub_bsp_reset();
    Comm_Init();

    Comm_BuildFrame(COMM_SRC_APP, 7U, COMM_CMD_STOP, 0U, frame);
    feed_str("[joystick,0,10");
    feed_bytes(frame, COMM_FRAME_SIZE);

    CHECK(Comm_Poll(&f, 1000U, NULL));
    CHECK(f.cmd == COMM_CMD_STOP);
    CHECK(f.seq == 7U);

    /* 后半截没有 '[' 开头，丢弃；下一行完整摇杆照常工作。 */
    feed_str(",0,0]\r\n");
    CHECK(!Comm_Poll(&f, 1010U, NULL));

    feed_str("[joystick,0,-100,0,0]\r\n");
    CHECK(poll_line(&f, 1020U));
    CHECK(payload_i16(&f.payload[0]) == -ROBOT_CHASSIS_APP_FWD_FULL_MMPS);
}

/* 二进制帧体里出现 '[' / 'X'(0x58) / 0xAA 也不能被当文本。 */
static void test_binary_body_not_text(void)
{
    CommFrame_t f;
    uint8_t frame[COMM_FRAME_V2_MAX];
    const uint8_t payload[3] = {'[', COMM_STOP_TOKEN, COMM_HEADER_0};
    uint8_t n;

    stub_bsp_reset();
    Comm_Init();

    n = Comm_BuildFrameV2(COMM_SRC_APP, 3U, COMM_CMD_HEARTBEAT, payload, 3U,
                          frame);
    feed_bytes(frame, n);
    CHECK(Comm_Poll(&f, 1000U, NULL));
    CHECK(f.cmd == COMM_CMD_HEARTBEAT);
    CHECK(f.seq == 3U);
    CHECK(f.len == 3U);
    CHECK(f.payload[0] == '[');
    CHECK(f.payload[1] == COMM_STOP_TOKEN);
    CHECK(f.payload[2] == COMM_HEADER_0);
}

/* 帧外 0x58 优先级最高：先成帧的完整摇杆行照发，紧接着的 'X' 变成 STOP。 */
static void test_stop_token_priority(void)
{
    CommFrame_t f;

    stub_bsp_reset();
    Comm_Init();

    feed_str("[joystick,0,100,0,0]X");
    CHECK(poll_line(&f, 1000U));
    CHECK(f.cmd == COMM_CMD_CHASSIS_VEL);
    CHECK(payload_i16(&f.payload[0]) == ROBOT_CHASSIS_APP_FWD_FULL_MMPS);

    CHECK(Comm_Poll(&f, 1010U, NULL));
    CHECK(f.cmd == COMM_CMD_STOP);
    CHECK(f.src == COMM_SRC_GATEWAY);

    /* 剩下的换行不应再产生任何帧。 */
    feed_str("\r\n");
    CHECK(!Comm_Poll(&f, 1020U, NULL));
}

/* 不认识的、非法数值的、超长的行都丢弃，不产生帧也不卡死。 */
static void test_dropped_lines(void)
{
    CommFrame_t f;

    stub_bsp_reset();
    Comm_Init();

    feed_str("[hello,1,2]\r\n");
    CHECK(!Comm_Poll(&f, 1000U, NULL));

    feed_str("[joystick,0,101,0,0]\r\n");   /* LY 越界 */
    CHECK(!Comm_Poll(&f, 1010U, NULL));

    feed_str("[joystick,0,0,-101,0]\r\n");  /* RX 越界 */
    CHECK(!Comm_Poll(&f, 1020U, NULL));

    feed_str("[joystick,0,100,0]\r\n");     /* 字段不足 */
    CHECK(!Comm_Poll(&f, 1030U, NULL));

    feed_str("[joystick,0,100,0,0junk]\r\n"); /* 数字后夹字母 */
    CHECK(!Comm_Poll(&f, 1040U, NULL));

    feed_str("[joystick,0,xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx,0,0]\r\n");
    CHECK(!Comm_Poll(&f, 1050U, NULL));

    /* 丢弃之后解析器仍然可用。 */
    feed_str("[joystick,0,0,0,0]\r\n");
    CHECK(poll_line(&f, 1060U));
    CHECK(payload_i16(&f.payload[0]) == 0);
    CHECK(payload_i16(&f.payload[2]) == 0);
}

/* App 不发换行时，完整行在 ']' 处成帧；连发两行也不会粘在一起。 */
static void test_no_newline_restart(void)
{
    CommFrame_t f;

    stub_bsp_reset();
    Comm_Init();

    feed_str("[joystick,0,100,0,0][joystick,0,-100,0,0]\r\n");
    CHECK(poll_line(&f, 1000U));
    CHECK(payload_i16(&f.payload[0]) == ROBOT_CHASSIS_APP_FWD_FULL_MMPS);

    CHECK(poll_line(&f, 1010U));
    CHECK(payload_i16(&f.payload[0]) == -ROBOT_CHASSIS_APP_FWD_FULL_MMPS);

    CHECK(!Comm_Poll(&f, 1020U, NULL));
}

/* 单行、无换行、短格式：'j' 缩写和 ']' 成帧都不依赖换行。 */
static void test_no_newline_short(void)
{
    CommFrame_t f;

    stub_bsp_reset();
    Comm_Init();

    feed_str("[j,0,0,100,0]");
    CHECK(poll_line(&f, 1000U));
    CHECK(payload_i16(&f.payload[0]) ==
          (ROBOT_CHASSIS_APP_TURN_FULL_MMPS * ROBOT_CHASSIS_APP_TURN_SIGN));
    CHECK(payload_i16(&f.payload[2]) ==
          -(ROBOT_CHASSIS_APP_TURN_FULL_MMPS * ROBOT_CHASSIS_APP_TURN_SIGN));
}

/* 文本行后紧跟二进制帧：两次 Poll 各取一帧，顺序不乱。 */
static void test_text_then_binary(void)
{
    CommFrame_t f;
    uint8_t frame[COMM_FRAME_SIZE];

    stub_bsp_reset();
    Comm_Init();

    Comm_BuildFrame(COMM_SRC_APP, 9U, COMM_CMD_HEARTBEAT, 0U, frame);
    feed_str("[joystick,0,100,0,0]\r\n");
    feed_bytes(frame, COMM_FRAME_SIZE);

    CHECK(poll_line(&f, 1000U));
    CHECK(f.cmd == COMM_CMD_CHASSIS_VEL);
    CHECK(Comm_Poll(&f, 1010U, NULL));
    CHECK(f.cmd == COMM_CMD_HEARTBEAT);
    CHECK(f.seq == 9U);
    CHECK(!Comm_Poll(&f, 1020U, NULL));
}

/* 短格式（App 勾选"数据包使用短格式"）：[j,LX,LY,RX,RY]。 */
static void test_short_prefix(void)
{
    CommFrame_t f;

    stub_bsp_reset();
    Comm_Init();

    feed_str("[j,0,100,0,0]\r\n");
    CHECK(poll_line(&f, 1000U));
    CHECK(f.cmd == COMM_CMD_CHASSIS_VEL);
    CHECK(f.len == 4U);
    CHECK(payload_i16(&f.payload[0]) == ROBOT_CHASSIS_APP_FWD_FULL_MMPS);
    CHECK(payload_i16(&f.payload[2]) == ROBOT_CHASSIS_APP_FWD_FULL_MMPS);

    feed_str("[j,0,0,100,0]\r\n");
    CHECK(poll_line(&f, 1010U));
    CHECK(payload_i16(&f.payload[0]) ==
          (ROBOT_CHASSIS_APP_TURN_FULL_MMPS * ROBOT_CHASSIS_APP_TURN_SIGN));
    CHECK(payload_i16(&f.payload[2]) ==
          -(ROBOT_CHASSIS_APP_TURN_FULL_MMPS * ROBOT_CHASSIS_APP_TURN_SIGN));

    /* 空格容错：左 −400+300=−100，右 −400−300 → 钳到 −400。 */
    feed_str("[j, 0, -100, 100, 0]\r\n");
    CHECK(poll_line(&f, 1020U));
    CHECK(payload_i16(&f.payload[0]) ==
          -(ROBOT_CHASSIS_APP_FWD_FULL_MMPS -
            ROBOT_CHASSIS_APP_TURN_FULL_MMPS * ROBOT_CHASSIS_APP_TURN_SIGN));
    CHECK(payload_i16(&f.payload[2]) == -ROBOT_CHASSIS_VEL_MAX_MMPS);

    feed_str("[j,0,101,0,0]\r\n");       /* LY 越界 */
    CHECK(!Comm_Poll(&f, 1030U, NULL));

    feed_str("[j,0,100,0]\r\n");         /* 字段不足 */
    CHECK(!Comm_Poll(&f, 1040U, NULL));

    feed_str("[j,0,100,0,0junk]\r\n");  /* 数字后夹字母 */
    CHECK(!Comm_Poll(&f, 1050U, NULL));

    /* 短格式被丢弃后，长格式仍然可用。 */
    feed_str("[joystick,0,-100,0,0]\r\n");
    CHECK(poll_line(&f, 1060U));
    CHECK(payload_i16(&f.payload[0]) == -ROBOT_CHASSIS_APP_FWD_FULL_MMPS);
}

/* 文本按钮 [V,TOKEN]：每个 token 合成既有的 v1/v2 命令帧。 */
static void test_vcmd_tokens(void)
{
    CommFrame_t f;

    stub_bsp_reset();
    Comm_Init();

    /* 旋球：SET_SPIN 0x10，arg 1..4，v1。 */
    feed_str("[V,TOP]\r\n");
    CHECK(poll_line(&f, 1000U));
    CHECK(f.src == COMM_SRC_APP);
    CHECK(f.seq == 0U);
    CHECK(f.cmd == COMM_CMD_SET_SPIN);
    CHECK(f.arg == 1U);
    CHECK(f.len == 0U);

    feed_str("[V,BACK]\r\n");
    CHECK(poll_line(&f, 1010U));
    CHECK(f.cmd == COMM_CMD_SET_SPIN && f.arg == 2U);

    feed_str("[V,LEFT]\r\n");
    CHECK(poll_line(&f, 1020U));
    CHECK(f.cmd == COMM_CMD_SET_SPIN && f.arg == 3U);

    feed_str("[V,RIGHT]\r\n");
    CHECK(poll_line(&f, 1030U));
    CHECK(f.cmd == COMM_CMD_SET_SPIN && f.arg == 4U);

    /* 默认模式 / 停止：v1 且 arg=0。 */
    feed_str("[V,DEF]\r\n");
    CHECK(poll_line(&f, 1040U));
    CHECK(f.cmd == COMM_CMD_RESET_DEFAULTS && f.arg == 0U && f.len == 0U);

    feed_str("[V,STOP]\r\n");
    CHECK(poll_line(&f, 1050U));
    CHECK(f.cmd == COMM_CMD_STOP && f.arg == 0U && f.len == 0U);

    /* 发射：v1，无 0.3 s 确认（SRC=APP 直接执行）。 */
    feed_str("[V,FIRE]\r\n");
    CHECK(poll_line(&f, 1060U));
    CHECK(f.cmd == COMM_CMD_FIRE && f.arg == 0U && f.len == 0U);

    /* 送球档位 / 占空比偏移：v2 int16 小端。 */
    feed_str("[V,FAST]\r\n");
    CHECK(poll_line(&f, 1070U));
    CHECK(f.cmd == COMM_CMD_FEED_LEVEL_NUDGE && f.len == 2U);
    CHECK(payload_i16(&f.payload[0]) == ROBOT_FEED_RATE_LEVEL_STEP_PCT);

    feed_str("[V,SLOW]\r\n");
    CHECK(poll_line(&f, 1080U));
    CHECK(f.cmd == COMM_CMD_FEED_LEVEL_NUDGE && f.len == 2U);
    CHECK(payload_i16(&f.payload[0]) == -ROBOT_FEED_RATE_LEVEL_STEP_PCT);

    feed_str("[V,PRESSUP]\r\n");
    CHECK(poll_line(&f, 1090U));
    CHECK(f.cmd == COMM_CMD_LAUNCH_DUTY_NUDGE && f.len == 2U);
    CHECK(payload_i16(&f.payload[0]) ==
          ROBOT_LAUNCH_DUTY_OFFSET_STEP_PERMILLE);

    feed_str("[V,PRESDN]\r\n");
    CHECK(poll_line(&f, 1100U));
    CHECK(f.cmd == COMM_CMD_LAUNCH_DUTY_NUDGE && f.len == 2U);
    CHECK(payload_i16(&f.payload[0]) ==
          -ROBOT_LAUNCH_DUTY_OFFSET_STEP_PERMILLE);

    /* 底盘点动：CHASSIS_JOG v2 L,R,int16 + 时长 u8。 */
    feed_str("[V,FWD]\r\n");
    CHECK(poll_line(&f, 1110U));
    CHECK(f.cmd == COMM_CMD_CHASSIS_JOG && f.len == 5U);
    CHECK(payload_i16(&f.payload[0]) == ROBOT_APP_CMD_JOG_FWD_MMPS);
    CHECK(payload_i16(&f.payload[2]) == ROBOT_APP_CMD_JOG_FWD_MMPS);
    CHECK(f.payload[4] == ROBOT_APP_CMD_LONG_100MS);

    feed_str("[V,BCK]\r\n");
    CHECK(poll_line(&f, 1120U));
    CHECK(payload_i16(&f.payload[0]) == -ROBOT_APP_CMD_JOG_FWD_MMPS);
    CHECK(payload_i16(&f.payload[2]) == -ROBOT_APP_CMD_JOG_FWD_MMPS);
    CHECK(f.payload[4] == ROBOT_APP_CMD_LONG_100MS);

    feed_str("[V,TL]\r\n");
    CHECK(poll_line(&f, 1130U));
    CHECK(payload_i16(&f.payload[0]) == -ROBOT_APP_CMD_JOG_TURN_MMPS);
    CHECK(payload_i16(&f.payload[2]) == ROBOT_APP_CMD_JOG_TURN_MMPS);
    CHECK(f.payload[4] == ROBOT_APP_CMD_TURN_100MS);

    feed_str("[V,TR]\r\n");
    CHECK(poll_line(&f, 1140U));
    CHECK(payload_i16(&f.payload[0]) == ROBOT_APP_CMD_JOG_TURN_MMPS);
    CHECK(payload_i16(&f.payload[2]) == -ROBOT_APP_CMD_JOG_TURN_MMPS);
    CHECK(f.payload[4] == ROBOT_APP_CMD_TURN_100MS);

    feed_str("[V,NL]\r\n");
    CHECK(poll_line(&f, 1150U));
    CHECK(payload_i16(&f.payload[0]) == -ROBOT_APP_CMD_JOG_TURN_MMPS);
    CHECK(payload_i16(&f.payload[2]) == ROBOT_APP_CMD_JOG_TURN_MMPS);
    CHECK(f.payload[4] == ROBOT_APP_CMD_SHORT_100MS);

    feed_str("[V,NR]\r\n");
    CHECK(poll_line(&f, 1160U));
    CHECK(payload_i16(&f.payload[0]) == ROBOT_APP_CMD_JOG_TURN_MMPS);
    CHECK(payload_i16(&f.payload[2]) == -ROBOT_APP_CMD_JOG_TURN_MMPS);
    CHECK(f.payload[4] == ROBOT_APP_CMD_SHORT_100MS);

    /* 云台俯仰：GIMBAL_JOG v2 yaw=0,pitch=±cdeg。 */
    feed_str("[V,PU]\r\n");
    CHECK(poll_line(&f, 1170U));
    CHECK(f.cmd == COMM_CMD_GIMBAL_JOG && f.len == 4U);
    CHECK(payload_i16(&f.payload[0]) == 0);
    CHECK(payload_i16(&f.payload[2]) == ROBOT_AIM_MANUAL_PITCH_MAX_CDEG);

    feed_str("[V,PD]\r\n");
    CHECK(poll_line(&f, 1180U));
    CHECK(payload_i16(&f.payload[0]) == 0);
    CHECK(payload_i16(&f.payload[2]) == -ROBOT_AIM_MANUAL_PITCH_MAX_CDEG);

    /* 模式切换。 */
    feed_str("[V,DUAL]\r\n");
    CHECK(poll_line(&f, 1190U));
    CHECK(f.cmd == COMM_CMD_DUAL_MODE && f.arg == 1U && f.len == 0U);

    feed_str("[V,SINGLE]\r\n");
    CHECK(poll_line(&f, 1200U));
    CHECK(f.cmd == COMM_CMD_DUAL_MODE && f.arg == 0U && f.len == 0U);

    feed_str("[V,SWITCH]\r\n");
    CHECK(poll_line(&f, 1210U));
    CHECK(f.cmd == COMM_CMD_SWITCH_TARGET && f.arg == 0U && f.len == 0U);

#if ROBOT_APP_FEED_TEST_TOKEN
    /* 台架送球：FEED_RUN 0x17 arg=1，v1，无瞄准联锁。 */
    feed_str("[V,FEED]\r\n");
    CHECK(poll_line(&f, 1220U));
    CHECK(f.src == COMM_SRC_APP);
    CHECK(f.cmd == COMM_CMD_FEED_RUN && f.arg == 1U && f.len == 0U);

    CHECK(!Comm_Poll(&f, 1500U, NULL));
#else
    /* 比赛构建没有该 token：应被丢弃。 */
    feed_str("[V,FEED]\r\n");
    CHECK(!Comm_Poll(&f, 1220U, NULL));
#endif
}

/* 无换行在 ']' 成帧；没有 ']' 时靠换行成帧；未知 token 丢弃。 */
static void test_vcmd_line_endings(void)
{
    CommFrame_t f;

    stub_bsp_reset();
    Comm_Init();

    feed_str("[V,TOP]");
    CHECK(poll_line(&f, 1000U));
    CHECK(f.cmd == COMM_CMD_SET_SPIN && f.arg == 1U);

    feed_str("[V,LEFT\r\n");
    CHECK(poll_line(&f, 1010U));
    CHECK(f.cmd == COMM_CMD_SET_SPIN && f.arg == 3U);

    /* 连发两行不粘连（第二行靠更晚的 now_ms 越过 TOP 的冷却）。 */
    feed_str("[V,RIGHT][V,TOP]");
    CHECK(poll_line(&f, 3000U));
    CHECK(f.arg == 4U);
    CHECK(poll_line(&f, 3300U));
    CHECK(f.arg == 1U);

    /* 未知 token / 小写 / 尾随垃圾都丢弃，之后仍可用。
     * 注意别用含 'X' 的 token 做用例：文本行里的 0x58 优先当 STOP。 */
    feed_str("[V,FOO]\r\n");
    CHECK(!Comm_Poll(&f, 4000U, NULL));
    feed_str("[V,top]\r\n");
    CHECK(!Comm_Poll(&f, 4100U, NULL));
    feed_str("[V,TOP junk]\r\n");
    CHECK(!Comm_Poll(&f, 4200U, NULL));

    feed_str("[V,STOP]\r\n");
    CHECK(poll_line(&f, 5000U));
    CHECK(f.cmd == COMM_CMD_STOP);
}

/* 冷却：FIRE 1 s，其他 250 ms；冷却命中不产生帧（也不影响后续命令）。 */
static void test_vcmd_cooldown(void)
{
    CommFrame_t f;

    stub_bsp_reset();
    Comm_Init();

    feed_str("[V,FIRE]\r\n");
    CHECK(poll_line(&f, 10000U));
    CHECK(f.cmd == COMM_CMD_FIRE);

    /* 1 s 内连点只算一次。 */
    feed_str("[V,FIRE]\r\n");
    CHECK(!Comm_Poll(&f, 10999U, NULL));
    feed_str("[V,FIRE]\r\n");
    CHECK(poll_line(&f, 11000U));
    CHECK(f.cmd == COMM_CMD_FIRE);

    /* 一般按钮 250 ms。 */
    feed_str("[V,STOP]\r\n");
    CHECK(poll_line(&f, 12000U));
    feed_str("[V,STOP]\r\n");
    CHECK(!Comm_Poll(&f, 12249U, NULL));

    /* 冷却中的 [V,..] 不污染行状态：同一批里的摇杆行照常成帧。 */
    feed_str("[V,STOP]\r\n[joystick,0,100,0,0]\r\n");
    CHECK(poll_line(&f, 12249U));
    CHECK(f.cmd == COMM_CMD_CHASSIS_VEL);
    CHECK(payload_i16(&f.payload[0]) == ROBOT_CHASSIS_APP_FWD_FULL_MMPS);

    /* 满 250 ms 后 STOP 恢复。 */
    feed_str("[V,STOP]\r\n");
    CHECK(poll_line(&f, 12250U));
    CHECK(f.cmd == COMM_CMD_STOP);
}

/* 文本按钮与二进制帧互不干扰。 */
static void test_vcmd_with_binary(void)
{
    CommFrame_t f;
    uint8_t frame[COMM_FRAME_SIZE];

    stub_bsp_reset();
    Comm_Init();

    Comm_BuildFrame(COMM_SRC_APP, 5U, COMM_CMD_HEARTBEAT, 0U, frame);
    feed_str("[V,TOP]\r\n");
    feed_bytes(frame, COMM_FRAME_SIZE);

    CHECK(poll_line(&f, 1000U));
    CHECK(f.cmd == COMM_CMD_SET_SPIN && f.arg == 1U);

    CHECK(Comm_Poll(&f, 1010U, NULL));
    CHECK(f.cmd == COMM_CMD_HEARTBEAT && f.seq == 5U);

    CHECK(!Comm_Poll(&f, 1020U, NULL));
}

int main(void)
{
    test_direction_and_clamp();
    test_short_prefix();
    test_split_line();
    test_binary_interleaved();
    test_binary_body_not_text();
    test_stop_token_priority();
    test_dropped_lines();
    test_no_newline_restart();
    test_no_newline_short();
    test_text_then_binary();
    test_vcmd_tokens();
    test_vcmd_line_endings();
    test_vcmd_cooldown();
    test_vcmd_with_binary();

    if (g_fail == 0) {
        printf("COMM TEXT TESTS PASSED\n");
        return 0;
    }
    printf("%d COMM TEXT TEST(S) FAILED\n", g_fail);
    return 1;
}