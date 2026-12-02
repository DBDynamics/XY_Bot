/*
 * main.c — STM32F103VET6：72MHz + 流水灯 + BeeS 电机状态机
 *
 * 上电先扫描 485 总线上的电机（ID 0..63）：
 *   - 找到：进入 READY，运行灯闪，错误灯灭；
 *   - 没找到：错误灯常亮，每 2 秒重扫一次；
 *   - READY 后每 2 秒探活一次，掉线自动回到扫描。
 *
 * 硬件
 *   X0..X3 = PB5 / PB4 / PC9 / PB3      输入
 *   Y0..Y3 = PC6 / PE9 / PE13 / PE14    输出（流水灯）
 *   PD3    停止开关，高 = 停止
 *   PD0 运行灯、PD1 错误灯（低电平亮）
 *   USART3 PD8/PD9 + PA8(DE)：BeeS 电机总线，默认 500kbps
 *   USART1 PA9/PA10：USB 控制台 115200（可选，不接也能跑）
 */
#include "board.h"
#include "serial.h"
#include "timebase.h"
#include "motor.h"
#include "traj.h"

#define XY_FW_VERSION "1.0.1"
#define CONSOLE_BAUD     115200u
#define SCAN_TIMEOUT_MS  3u
#define RESCAN_MS        2000u
#define HEALTH_MS        2000u

static uint32_t g_hclk  = 8000000u;
static uint32_t g_pclk1 = 8000000u;
static uint32_t g_pclk2 = 8000000u;

/* ============================ 时钟 ============================ */

static void clock_init(void)
{
    RCC_CR |= BIT(16);
    int hse_ok = 0;
    for (volatile uint32_t i = 0; i < 0x40000u; i++) {
        if (RCC_CR & BIT(17)) { hse_ok = 1; break; }
    }
    if (!hse_ok) {
        return;
    }

    FLASH_ACR = BIT(4) | 2u;
    RCC_CFGR = (RCC_CFGR & ~((0xFu << 4) | (0x7u << 8) | (0x7u << 11)))
             | (0x4u << 8);
    g_pclk1 = 4000000u;

    RCC_CFGR = (RCC_CFGR & ~(BIT(16) | (0xFu << 18))) | BIT(16) | (7u << 18);
    RCC_CR |= BIT(24);

    int pll_ok = 0;
    for (volatile uint32_t i = 0; i < 0x40000u; i++) {
        if (RCC_CR & BIT(25)) { pll_ok = 1; break; }
    }
    if (!pll_ok) {
        return;
    }

    RCC_CFGR = (RCC_CFGR & ~0x3u) | 0x2u;
    for (volatile uint32_t i = 0; i < 0x4000u; i++) {
        if (((RCC_CFGR >> 2) & 0x3u) == 0x2u) {
            g_hclk  = 72000000u;
            g_pclk1 = 36000000u;
            g_pclk2 = 72000000u;
            return;
        }
    }
    RCC_CFGR &= ~0x3u;
}

/* ============================ 应用状态 ============================ */

typedef enum {
    ST_SCAN = 0,
    ST_NO_MOTOR,
    ST_READY,
} app_state_t;

#define MODE_AUTO    0
#define MODE_MANUAL  1
#define MODE_FLOW    2
#define FLOW_STEP_MS 300u

typedef struct {
    uint8_t stable;
    uint8_t cnt;
} din_t;

static din_t      g_x[4];
static uint8_t    g_y[4];
static uint8_t    g_cmd_y[4];
static int        g_run;
static int        g_homed;
static int        g_mode = MODE_MANUAL;   /* 上电不进流水灯，Y 保持全灭 */
static int        g_report;

static unsigned   g_flow_idx;
static unsigned   g_flow_tick;

static app_state_t g_state = ST_SCAN;
static uint32_t    g_state_t;
static uint8_t     g_ids[BEE_ID_MAX];
static int         g_found;
static uint8_t     g_motor_id = 7;

#define LINE_MAX 40
static char    g_line[LINE_MAX];
static uint8_t g_len;

/* ============================ 控制台输出 ============================ */

static void reply(const char *s)
{
    uart_puts(USART1, s);
}

static void reply_i32(int32_t v)
{
    char b[12];
    unsigned n = 0;
    uint32_t m;

    if (v < 0) {
        uart_putc(USART1, '-');
        m = (uint32_t)(-(int64_t)v);
    } else {
        m = (uint32_t)v;
    }
    do {
        b[n++] = (char)('0' + (m % 10u));
        m /= 10u;
    } while (m != 0u && n < sizeof(b));
    while (n != 0u) {
        uart_putc(USART1, b[--n]);
    }
}

static void build_status(char *b)
{
    unsigned n = 0;

    b[n++] = 'X'; b[n++] = '=';
    for (unsigned i = 0; i < 4u; i++) { b[n++] = (char)('0' + g_x[i].stable); }
    b[n++] = ' ';
    b[n++] = 'Y'; b[n++] = '=';
    for (unsigned i = 0; i < 4u; i++) { b[n++] = (char)('0' + g_y[i]); }
    b[n++] = ' ';
    if (g_run) { b[n++] = 'R'; b[n++] = 'U'; b[n++] = 'N'; }
    else       { b[n++] = 'S'; b[n++] = 'T'; b[n++] = 'O'; b[n++] = 'P'; }
    b[n++] = ' ';
    if (g_mode == MODE_AUTO)      { b[n++] = 'A'; b[n++] = 'U'; b[n++] = 'T'; b[n++] = 'O'; }
    else if (g_mode == MODE_FLOW) { b[n++] = 'F'; b[n++] = 'L'; b[n++] = 'O'; b[n++] = 'W'; }
    else                          { b[n++] = 'M'; b[n++] = 'A'; b[n++] = 'N'; }

    b[n++] = ' ';
    if (g_state == ST_READY) {
        b[n++] = 'M';
        b[n++] = (char)('0' + (g_motor_id / 10u));
        b[n++] = (char)('0' + (g_motor_id % 10u));
    } else if (g_state == ST_SCAN) {
        b[n++] = 'S'; b[n++] = 'C'; b[n++] = 'A';
    } else {
        b[n++] = 'N'; b[n++] = 'O'; b[n++] = 'M';
    }

    b[n++] = '\r'; b[n++] = '\n';
    b[n] = '\0';
}

static void reply_status(void)
{
    char b[48];
    build_status(b);
    reply(b);
}

static void reply_help(void)
{
    reply("XY_Bot v" XY_FW_VERSION "\r\n");
    reply("cmds: ? h scan on off vel pos acc stop read id baud raw\r\n");
    reply("      flow auto manual y0=1 y=1010\r\n");
    reply("      traj <delta> [ms]  sip <pos>\r\n");
    reply("      demo [sync|wave|fan|sin|chase|seq|show] [n] [move_ms] [amp]\r\n");
    reply("      home [x|y|all]  pos  zero  move <mm_x> <mm_y>  jog <x|y> <mm>\r\n");
    reply("      xy square <mm>   xy circle <dia_mm> [points]   rand [points] [arcs]   back <x> <y> [mm/s] [n]   rndpt [mm/s]   rndpts [n] [mm/s]  rndcir [n] [mm/s]  rndsq [n] [mm/s]   ellipse <长轴mm> [mm/s]  bezier <x1 y1 x2 y2 x3 y3> [mm/s]  rndbez [n] [mm/s]\r\n");
    reply("      diag [r_mm] [mm/s]   中心圆 + 外切正方形对比\r\n");
    reply("      stress [minutes]     长时间随机压力测试\r\n");
}

/* ============================ 命令解析 ============================ */

static char lower_ch(char c)
{
    return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c;
}

static int str_eq(const char *a, const char *b)
{
    while (*a != '\0' && *b != '\0') {
        if (lower_ch(*a) != lower_ch(*b)) { return 0; }
        a++;
        b++;
    }
    return (*a == '\0' && *b == '\0');
}

static int parse_i32(const char **p, int32_t *out)
{
    while (**p == ' ') { (*p)++; }
    int neg = 0;
    if (**p == '-') { neg = 1; (*p)++; }
    if (**p < '0' || **p > '9') { return 0; }

    int32_t v = 0;
    while (**p >= '0' && **p <= '9') {
        v = v * 10 + (**p - '0');
        (*p)++;
    }
    *out = neg ? -v : v;
    return 1;
}

static void enter_manual(void)
{
    if (g_mode != MODE_MANUAL) {
        for (unsigned i = 0; i < 4u; i++) { g_cmd_y[i] = g_y[i]; }
        g_mode = MODE_MANUAL;
    }
}

#define TRAJ_PERIOD_MS 10u

/* 同步插补轨迹：把 smoothstep 轨迹每 5ms 一帧推给电机 */
static void run_trajectory(int32_t delta, uint32_t dur_ms)
{
    if (g_state != ST_READY) { reply("ERR NOMOTOR\r\n"); return; }
    if (!g_run) { reply("ERR STOP\r\n"); return; }

    int32_t pos0 = 0;
    if (!bee_getActualPosition(g_motor_id, &pos0)) { reply("TIMEOUT\r\n"); return; }
    if (!bee_setPowerOn(g_motor_id)) { reply("TIMEOUT\r\n"); return; }
    delay_ms(50);

    if (!bee_setInterpolationPositionMode(g_motor_id)) { reply("TIMEOUT\r\n"); return; }
    if (!bee_writeIndex(BEE_IDX_INTERP_TARGET, g_motor_id, pos0)) { reply("TIMEOUT\r\n"); return; }

    /* 同步帧是 32 轴广播：在线电机先填它自己的当前位置，避免被拉回 0 */
    static int32_t slots[32];
    for (unsigned i = 0; i < 32u; i++) { slots[i] = 0; }
    for (int k = 0; k < g_found; k++) {
        uint8_t id = g_ids[k];
        if (id < 32u) {
            int32_t p = 0;
            if (bee_getActualPosition(id, &p)) { slots[id] = p; }
        }
    }
    slots[g_motor_id] = pos0;

    traj_t tr;
    traj_init(&tr, pos0, delta, dur_ms);

    uint32_t t0 = millis();
    uint32_t next = 0;
    uint32_t sent = 0;

    for (;;) {
        uint32_t el = millis() - t0;

        if (!g_run) {
            (void)bee_setPowerOff(g_motor_id);
            reply("ABORT\r\n");
            return;
        }
        if (el >= dur_ms) {
            break;
        }
        if (el >= next) {
            slots[g_motor_id] = traj_pos(&tr, el);
            bee_sendSipFrame(slots);
            sent++;
            next = el + TRAJ_PERIOD_MS;
        }
    }

    slots[g_motor_id] = pos0 + delta;        /* 终点帧 */
    bee_sendSipFrame(slots);
    reply("DONE ");
    reply_i32((int32_t)sent);
    reply("\r\n");
}

/* 8 轴演示：所有在线轴同一帧广播，10ms 一帧
 *   mode 0 sync  同步往返（一起走一圈再回来）
 *   mode 1 wave  波浪（每台错开 100ms）
 *   mode 2 fan   扇形（每台行程递增，0 号不动）
 *   mode 3 sin   正弦行波（绕起点来回摆，相位依次错开）
 *   mode 4 chase 接力（依次走一圈，再一起回来）
 */
/* 256 点整周期正弦表（步进 1.40625°），配合线性插值，误差 < 0.1/1000 */
/* 256 点整周期正弦表，刻度 16384（1/16384 的量化 ≈ 0.007mm @ r=70mm） */
static const int16_t kSin[256] = {
    0, 402, 804, 1205, 1606, 2006, 2404, 2801, 3196, 3590, 3981, 4370, 4756, 5139, 5520, 5897, 6270, 6639, 7005, 7366, 7723, 8076, 8423, 8765, 9102, 9434, 9760, 10080, 10394, 10702, 11003, 11297, 11585, 11866, 12140, 12406, 12665, 12916, 13160, 13395, 13623, 13842, 14053, 14256, 14449, 14635, 14811, 14978, 15137, 15286, 15426, 15557, 15679, 15791, 15893, 15986, 16069, 16143, 16207, 16261, 16305, 16340, 16364, 16379, 16384, 16379, 16364, 16340, 16305, 16261, 16207, 16143, 16069, 15986, 15893, 15791, 15679, 15557, 15426, 15286, 15137, 14978, 14811, 14635, 14449, 14256, 14053, 13842, 13623, 13395, 13160, 12916, 12665, 12406, 12140, 11866, 11585, 11297, 11003, 10702, 10394, 10080, 9760, 9434, 9102, 8765, 8423, 8076, 7723, 7366, 7005, 6639, 6270, 5897, 5520, 5139, 4756, 4370, 3981, 3590, 3196, 2801, 2404, 2006, 1606, 1205, 804, 402, 0, -402, -804, -1205, -1606, -2006, -2404, -2801, -3196, -3590, -3981, -4370, -4756, -5139, -5520, -5897, -6270, -6639, -7005, -7366, -7723, -8076, -8423, -8765, -9102, -9434, -9760, -10080, -10394, -10702, -11003, -11297, -11585, -11866, -12140, -12406, -12665, -12916, -13160, -13395, -13623, -13842, -14053, -14256, -14449, -14635, -14811, -14978, -15137, -15286, -15426, -15557, -15679, -15791, -15893, -15986, -16069, -16143, -16207, -16261, -16305, -16340, -16364, -16379, -16384, -16379, -16364, -16340, -16305, -16261, -16207, -16143, -16069, -15986, -15893, -15791, -15679, -15557, -15426, -15286, -15137, -14978, -14811, -14635, -14449, -14256, -14053, -13842, -13623, -13395, -13160, -12916, -12665, -12406, -12140, -11866, -11585, -11297, -11003, -10702, -10394, -10080, -9760, -9434, -9102, -8765, -8423, -8076, -7723, -7366, -7005, -6639, -6270, -5897, -5520, -5139, -4756, -4370, -3981, -3590, -3196, -2801, -2404, -2006, -1606, -1205, -804, -402
};

/* 16 位相位 → -16384..16384 */
static int32_t isin(uint16_t ph)
{
    unsigned i = ph >> 8;
    unsigned f = ph & 0xFFu;

    int32_t v1 = kSin[i];
    int32_t v2 = kSin[(i + 1u) & 0xFFu];

    return v1 + (int32_t)(((int64_t)(v2 - v1) * (int32_t)f) / 256);
}

/* 0 → 1000 → 0 的平滑来回，周期 2*move_ms */
static uint32_t prof01(uint32_t el, uint32_t cycles, uint32_t move_ms)
{
    uint32_t cyc = move_ms * 2u;
    if (el >= cycles * cyc) {
        return 0u;
    }
    uint32_t tc = el % cyc;
    if (tc < move_ms) {
        return (uint32_t)traj_smooth(1000, tc, move_ms);
    }
    return 1000u - (uint32_t)traj_smooth(1000, tc - move_ms, move_ms);
}

static void run_demo(int mode, uint32_t cycles, uint32_t move_ms, int32_t delta)
{
    if (g_state != ST_READY) { reply("ERR NOMOTOR\r\n"); return; }
    if (!g_run) { reply("ERR STOP\r\n"); return; }

    /* 速度上限 800 pulse/ms（= 8000 pulse / 10ms）。
     * smoothstep 峰值速度 = 1.5·|delta| / T，超了就自动把时长拉长。 */
    {
        uint64_t ad = (delta < 0) ? (uint64_t)(-(int64_t)delta) : (uint64_t)delta;
        uint32_t min_move = (uint32_t)((ad * 3u) / (2u * 800u));
        if (min_move > move_ms) {
            move_ms = min_move;
        }
        if (mode != 3 && mode != 6) {          /* 正弦/呼吸波不是梯形规划，不打这行 */
            uint32_t peak = (uint32_t)((ad * 3u) / (2u * (uint64_t)move_ms));
            reply("SPEED ");
            reply_i32((int32_t)move_ms);
            reply("ms/leg, peak ");
            reply_i32((int32_t)peak);
            reply(" p/ms\r\n");
        }
    }

    const uint32_t phase_ms   = 100u;
    const uint32_t period_ms  = move_ms;          /* 正弦周期跟单程时长走 */
    const uint32_t chase_step = move_ms / 10u;
    const int32_t  sin_amp    = delta / 4;        /* 正弦幅度 = 1/4 行程 */

    static int32_t slots[32];
    static int32_t startp[32];
    uint8_t ids[32];
    int n = 0;

    for (unsigned i = 0; i < 32u; i++) { slots[i] = 0; }

    for (int k = 0; k < g_found && n < 32; k++) {
        uint8_t id = g_ids[k];
        if (id >= 32u) { continue; }
        if (!g_run) { reply("ABORT\r\n"); return; }
        if (!bee_getActualPosition(id, &startp[id])) { continue; }
        if (!bee_setPowerOn(id)) { continue; }
        if (!bee_setInterpolationPositionMode(id)) { continue; }
        (void)bee_writeIndex(BEE_IDX_INTERP_TARGET, id, startp[id]);
        slots[id] = startp[id];
        ids[n++] = id;
    }
    if (n == 0) {
        reply("ERR NOMOTOR\r\n");
        return;
    }
    delay_ms(50);

    uint32_t total;
    switch (mode) {
    case 3:  total = cycles * period_ms; break;
    case 4:  total = (n > 1 ? (uint32_t)(n - 1) * chase_step : 0u) + 2u * move_ms; break;
    case 5:  total = 2u * ((n > 1 ? (uint32_t)(n - 1) : 0u) * (move_ms / 2u) + move_ms); break;
    case 6:  total = 16000u; break;                     /* 呼吸波固定 16s */
    case 1:  total = cycles * 2u * move_ms + (n > 1 ? (uint32_t)(n - 1) * phase_ms : 0u); break;
    default: total = cycles * 2u * move_ms; break;
    }

    uint32_t t0 = millis();
    uint32_t next = 0;
    uint32_t sent = 0;

    for (;;) {
        uint32_t el = millis() - t0;

        if (!g_run) {
            for (int k = 0; k < n; k++) { (void)bee_setPowerOff(ids[k]); }
            reply("ABORT\r\n");
            return;
        }
        if (el >= total) { break; }

        if (el >= next) {
            for (int k = 0; k < n; k++) {
                int32_t s = 0;

                switch (mode) {
                case 1: {   /* 波浪 */
                    uint32_t d = (uint32_t)k * phase_ms;
                    uint32_t tau = (el > d) ? (el - d) : 0u;
                    s = (int32_t)((int64_t)delta * (int32_t)prof01(tau, cycles, move_ms) / 1000);
                    break;
                }
                case 2: {   /* 扇形：0 号不动，最后一路走满一圈 */
                    int32_t amp = (int32_t)((int64_t)delta * (int64_t)(k + 1) / (int64_t)n);
                    s = (int32_t)((int64_t)amp * (int32_t)prof01(el, cycles, move_ms) / 1000);
                    break;
                }
                case 3: {   /* 正弦行波 */
                    uint16_t ph = (uint16_t)(((uint64_t)el * 65536u / period_ms) +
                                             ((uint32_t)k * 8192u));
                    s = (int32_t)((int64_t)sin_amp * isin(ph) / 16384);
                    break;
                }
                case 4: {   /* 接力 */
                    uint32_t start = (uint32_t)k * chase_step;
                    uint32_t done = start + move_ms;
                    uint32_t tf = (n > 1 ? (uint32_t)(n - 1) * chase_step : 0u) + move_ms;

                    if (el < start) {
                        s = 0;
                    } else if (el < done) {
                        s = traj_smooth(delta, el - start, move_ms);
                    } else if (el < tf) {
                        s = delta;
                    } else {
                        s = delta - traj_smooth(delta, el - tf, move_ms);
                    }
                    break;
                }
                case 5: {   /* 流动：前一台走到一半，下一台就起步；再倒序回来 */
                    uint32_t step = move_ms / 2u;
                    uint32_t half = (n > 1 ? (uint32_t)(n - 1) * step : 0u) + move_ms;
                    uint32_t st;

                    if (el < half) {
                        st = (uint32_t)k * step;
                        if (el < st) {
                            s = 0;
                        } else if (el < st + move_ms) {
                            s = traj_smooth(delta, el - st, move_ms);
                        } else {
                            s = delta;
                        }
                    } else {
                        uint32_t el2 = el - half;
                        st = (uint32_t)(n - 1 - k) * step;
                        if (el2 < st) {
                            s = delta;
                        } else if (el2 < st + move_ms) {
                            s = delta - traj_smooth(delta, el2 - st, move_ms);
                        } else {
                            s = 0;
                        }
                    }
                    break;
                }
                case 6: {   /* 呼吸波：幅度逐轴递增，整体包络先涨后落，行波相位错开 45° */
                    uint32_t env;
                    if (el < 3000u) {
                        env = (uint32_t)traj_smooth(1000, el, 3000u);
                    } else if (el < 12000u) {
                        env = 1000u;
                    } else if (el < 16000u) {
                        env = 1000u - (uint32_t)traj_smooth(1000, el - 12000u, 4000u);
                    } else {
                        env = 0u;
                    }

                    int32_t amp = (int32_t)((int64_t)delta * (int64_t)(k + 1) / (int64_t)n);
                    uint16_t ph = (uint16_t)(((uint64_t)el * 65536u / 2000u) +
                                             ((uint32_t)k * 8192u));
                    int32_t v = (int32_t)((int64_t)amp * isin(ph) / 16384);
                    s = (int32_t)((int64_t)v * (int64_t)env / 1000);
                    break;
                }
                default: {  /* 同步 */
                    s = (int32_t)((int64_t)delta * (int32_t)prof01(el, cycles, move_ms) / 1000);
                    break;
                }
                }

                slots[ids[k]] = startp[ids[k]] + s;
            }
            bee_sendSipFrame(slots);
            sent++;
            next = el + 10u;
        }
    }

    for (int k = 0; k < n; k++) { slots[ids[k]] = startp[ids[k]]; }
    bee_sendSipFrame(slots);

    reply("DONE ");
    reply_i32((int32_t)n);
    reply(" axes, ");
    reply_i32((int32_t)sent);
    reply(" frames\r\n");
}

/* ============================ XY 双轴 ============================ */

#define AXIS_X        1u          /* ID 1 */
#define AXIS_Y        0u          /* ID 0 */
#define VMAX_PULSE_MS 800u        /* 800 pulse/ms */
#define PULSE_PER_MM  1280        /* 51200 pulse/圈 ÷ 40mm/圈 */

/* DWT 周期计数器：给 10ms 节拍提供微秒级时基 */
#define DWT_CTRL_REG    REG(0xE0001000u)
#define DWT_CYCCNT_REG  REG(0xE0001004u)
#define DEMCR_REG       REG(0xE000EDFCu)

static uint32_t g_cyc_per_ms = 72000u;

static void dwt_init(void)
{
    DEMCR_REG |= BIT(24);          /* TRCENA */
    DWT_CYCCNT_REG = 0;
    DWT_CTRL_REG |= BIT(0);        /* CYCCNTENA */
    if (g_hclk > 0u) {
        g_cyc_per_ms = g_hclk / 1000u;
    }
}

#define X_MAX_MM      240         /* X 行程 0..240mm（250 会撞结构） */
#define Y_MAX_MM      180         /* Y 行程 0..180mm */
#define X_MAX_PULSE   ((int32_t)(X_MAX_MM * PULSE_PER_MM))
#define Y_MAX_PULSE   ((int32_t)(Y_MAX_MM * PULSE_PER_MM))

/* "12.5" → 12500（毫单位） */
static int parse_milli(const char **p, int32_t *out)
{
    while (**p == ' ') { (*p)++; }
    int neg = 0;
    if (**p == '-') { neg = 1; (*p)++; }
    if (**p < '0' || **p > '9') { return 0; }

    int32_t v = 0;
    while (**p >= '0' && **p <= '9') {
        v = v * 10 + (**p - '0');
        (*p)++;
    }
    int32_t frac = 0, mul = 100;
    if (**p == '.') {
        (*p)++;
        while (**p >= '0' && **p <= '9' && mul > 0) {
            frac += (**p - '0') * mul;
            mul /= 10;
            (*p)++;
        }
    }
    v = v * 1000 + frac;
    *out = neg ? -v : v;
    return 1;
}

static int32_t mm_to_pulse(int32_t milli)
{
    return (int32_t)(((int64_t)milli * PULSE_PER_MM) / 1000);
}

static int32_t pulse_to_milli(int32_t pulses)
{
    return (int32_t)(((int64_t)pulses * 1000) / PULSE_PER_MM);
}

static void reply_mm(int32_t pulses)
{
    int32_t m = pulse_to_milli(pulses);
    if (m < 0) { reply("-"); m = -m; }
    reply_i32(m / 1000);
    reply(".");
    int32_t f = m % 1000;
    uart_putc(USART1, (char)('0' + f / 100));
    uart_putc(USART1, (char)('0' + (f / 10) % 10));
    uart_putc(USART1, (char)('0' + f % 10));
}

/* 单轴回零：电平0 -> 无感300 -> 偏移3000 -> 速度100 -> 使能(limit off) -> 模式40 -> 等完成(40s) */
static int home_axis(uint8_t id)
{
    if (g_state != ST_READY) { return 0; }

    if (!bee_writeIndex(15, id, 0)) { return 0; }
    /* 无感回零触发阈值：X 轴 500，Y 轴 300 */
    if (!bee_writeIndex(13, id, (id == AXIS_X) ? 500 : 300)) { return 0; }
    if (!bee_writeIndex(16, id, 3000)) { return 0; }
    if (!bee_writeIndex(7, id, 100)) { return 0; }    /* 回零速度 100 pulse/ms（纯数值） */
    if (!bee_writeIndex(11, id, 300)) { return 0; }   /* 加速时间 300ms，起步更柔和 */
    {
        int32_t v7 = 0;
        if (bee_readIndex(7, id, &v7) && v7 != 100) {
            (void)bee_writeIndex(7, id, 100);
        }
    }
    if (!bee_writeIndex(2, id, 0x41)) { return 0; }   /* power on + limit off */
    delay_ms(10);
    if (!bee_writeIndex(3, id, 40)) { return 0; }

    /* 等驱动器清掉上一次的"回零完成"位，否则会误判为立即完成 */
    uint32_t t_clear = millis();
    while ((uint32_t)(millis() - t_clear) < 500u) {
        int32_t stc = 0;
        if (!bee_getStatus(id, &stc)) { break; }
        if ((stc & BEE_STATUS_HOMING) == 0) { break; }
        delay_ms(5);
    }

    uint32_t t0 = millis();
    while ((uint32_t)(millis() - t0) < 40000u) {
        int32_t st = 0;
        if (bee_getStatus(id, &st) && (st & BEE_STATUS_HOMING)) {
            /* 还要确认真的归零了，避免状态位误报 */
            int32_t p = 0;
            if (bee_getActualPosition(id, &p) && p > -640 && p < 640) {
                return 1;
            }
            return 0;
        }
        delay_ms(2);
    }
    return 0;
}

/* 单轴清零：把编码器偏移改成 offset - position，位置即变 0 */
static int zero_axis(uint8_t id)
{
    int32_t pos = 0, off = 0;
    if (!bee_getActualPosition(id, &pos)) { return 0; }
    if (!bee_readIndex(16, id, &off)) { return 0; }
    return bee_writeIndex(16, id, off - pos);
}

/* 双轴直线插补：同一帧广播，smoothstep，取两轴较长的时间，保证同时到位 */
/* 单轴使能（limit off），失败重试并回读确认 */
static int enable_one(uint8_t id)
{
    for (int i = 0; i < 4; i++) {
        int32_t cw = 0;
        if (bee_writeIndex(2, id, 0x41) &&
            bee_readIndex(2, id, &cw) && (cw & 1) != 0) {
            return 1;
        }
        delay_ms(30);
    }
    return 0;
}

/* 两轴使能（limit off） */
static int axes_enable(void)
{
    int okx = enable_one(AXIS_X);
    int oky = enable_one(AXIS_Y);
    return okx && oky;
}

/* 等 STOP 松开回到 RUN（运动过程中主循环被占用，只能直接读 PD3） */
static void wait_for_run(void)
{
    while (pin_read(&PIN_SWITCH)) {
        delay_ms(20);
    }
    g_run = 1;
}

static int has_word(const char *hay, const char *needle)
{
    for (const char *p = hay; *p != '\0'; p++) {
        const char *a = p, *b = needle;
        while (*a != '\0' && *b != '\0' && *a == *b) { a++; b++; }
        if (*b == '\0') { return 1; }
    }
    return 0;
}

/* 运动过程中轮询控制台：收到 stop / abort / ESC 就结束演示 */
static volatile int g_abort;

static int poll_console_abort(void)
{
    static char buf[9];
    static int len;

    while (USART_SR(USART1) & BIT(5)) {          /* RXNE */
        char c = (char)(USART_DR(USART1) & 0xFFu);

        if (c == 0x1B) { return 1; }
        if (c == '\r' || c == '\n') {
            buf[len] = 0;
            if (len >= 3 && (has_word(buf, "stop") || has_word(buf, "abort"))) {
                len = 0;
                return 1;
            }
            len = 0;
        } else if (len < 8) {
            buf[len++] = c;
        } else {
            len = 0;
        }
    }
    return 0;
}

/* 运动过程中也要能响应 STOP：直接读 PD3，不依赖主循环的 1ms 任务 */
static int motion_abort(void)
{
    if (poll_console_abort()) {
        g_abort = 1;
    }
    if (pin_read(&PIN_SWITCH)) {
        g_run = 0;
    }
    return !g_run || g_abort;
}

static int xy_move_v(int32_t tx, int32_t ty, uint32_t vmax)
{
    if (g_state != ST_READY || !g_run) { return 0; }

    /* 0 = 负限位；上电行程 X 0..250mm、Y 0..200mm */
    if (tx < 0 || ty < 0) { return -1; }
    if (tx > X_MAX_PULSE || ty > Y_MAX_PULSE) { return -2; }

    int32_t px = 0, py = 0;
    if (!bee_getActualPosition(AXIS_X, &px)) { return 0; }
    if (!bee_getActualPosition(AXIS_Y, &py)) { return 0; }

    int32_t dx = tx - px;
    int32_t dy = ty - py;
    uint32_t ax = (uint32_t)(dx < 0 ? -dx : dx);
    uint32_t ay = (uint32_t)(dy < 0 ? -dy : dy);
    uint32_t amax = (ax > ay) ? ax : ay;

    uint32_t dur = (uint32_t)((3u * (uint64_t)amax) / (2u * (uint64_t)vmax));
    if (dur < 200u) { dur = 200u; }

    if (!bee_setInterpolationPositionMode(AXIS_X)) { return 0; }
    if (!bee_setInterpolationPositionMode(AXIS_Y)) { return 0; }
    if (!bee_writeIndex(BEE_IDX_INTERP_TARGET, AXIS_X, px)) { return 0; }
    if (!bee_writeIndex(BEE_IDX_INTERP_TARGET, AXIS_Y, py)) { return 0; }

    static int32_t slots[32];
    for (unsigned i = 0; i < 32u; i++) { slots[i] = 0; }

    /* 严格 10ms 一帧：用 DWT 周期计数做绝对节拍，位置按"名义时间"算，
     * 这样即使某一帧发得晚，下发的目标序列仍均匀，不会被抖动放大 */
    uint32_t frames = (dur + 9u) / 10u;
    uint32_t cyc10 = g_cyc_per_ms * 10u;
    uint32_t deadline = DWT_CYCCNT_REG;

    for (uint32_t f = 1; f <= frames; f++) {
        deadline += cyc10;
        while ((int32_t)(DWT_CYCCNT_REG - deadline) < 0) {
            if (motion_abort()) {
                (void)bee_setPowerOff(AXIS_X);
                (void)bee_setPowerOff(AXIS_Y);
                return 0;
            }
        }

        uint32_t tn = f * 10u;
        if (tn > dur) { tn = dur; }
        slots[AXIS_X] = px + traj_smooth(dx, tn, dur);
        slots[AXIS_Y] = py + traj_smooth(dy, tn, dur);
        bee_sendSipFrame(slots);
    }

    slots[AXIS_X] = tx;
    slots[AXIS_Y] = ty;
    bee_sendSipFrame(slots);
    return 1;
}

static int xy_move(int32_t tx, int32_t ty)
{
    return xy_move_v(tx, ty, VMAX_PULSE_MS);
}

/* 圆弧插补：圆心 cx/cy、半径 r、起始相位 a0、扫过相位 da（16 位 = 360°） */
static int xy_arc(int32_t cx, int32_t cy, int32_t r,
                  uint16_t a0, uint32_t da, uint32_t vmax)
{
    if (g_state != ST_READY || !g_run) { return 0; }

    int32_t sx = cx + (int32_t)((int64_t)r * isin((uint16_t)(a0 + 16384u)) / 16384);
    int32_t sy = cy + (int32_t)((int64_t)r * isin(a0) / 16384);
    if (sx < 0 || sy < 0 || sx > X_MAX_PULSE || sy > Y_MAX_PULSE) { return -2; }

    int32_t px = 0, py = 0;
    if (!bee_getActualPosition(AXIS_X, &px)) { return 0; }
    if (!bee_getActualPosition(AXIS_Y, &py)) { return 0; }

    if (px != sx || py != sy) {                       /* 先到圆弧起点 */
        int r0 = xy_move_v(sx, sy, vmax);
        if (r0 != 1) { return r0; }
    }

    /* 弧长 = r·θ，θ = 2π·da/65536。这里之前漏了 2π，导致圆的实际速度是设定值的 6.28 倍 */
    uint32_t len = (uint32_t)(((int64_t)r * (int64_t)da * 6283) / 65536000);
    uint32_t dur = (uint32_t)((3u * (uint64_t)len) / (2u * (uint64_t)vmax));
    if (dur < 200u) { dur = 200u; }

    if (!bee_setInterpolationPositionMode(AXIS_X)) { return 0; }
    if (!bee_setInterpolationPositionMode(AXIS_Y)) { return 0; }
    if (!bee_writeIndex(BEE_IDX_INTERP_TARGET, AXIS_X, sx)) { return 0; }
    if (!bee_writeIndex(BEE_IDX_INTERP_TARGET, AXIS_Y, sy)) { return 0; }

    static int32_t slots[32];
    for (unsigned i = 0; i < 32u; i++) { slots[i] = 0; }

    uint32_t frames = (dur + 9u) / 10u;
    uint32_t cyc10 = g_cyc_per_ms * 10u;
    uint32_t deadline = DWT_CYCCNT_REG;

    for (uint32_t f = 1; f <= frames; f++) {
        deadline += cyc10;
        while ((int32_t)(DWT_CYCCNT_REG - deadline) < 0) {
            if (motion_abort()) {
                (void)bee_setPowerOff(AXIS_X);
                (void)bee_setPowerOff(AXIS_Y);
                return 0;
            }
        }

        uint32_t tn = f * 10u;
        if (tn > dur) { tn = dur; }
        /* 相位分辨率必须用 1/65536 圈：之前用 0..1000 的百分比做角度，
         * 每个台阶约 0.36°，半径 70mm 时就是 0.44mm 的跳变，低速下非常明显 */
        int32_t sph = traj_smooth(65536, tn, dur);             /* 0..65536 */
        uint16_t ph = (uint16_t)(a0 + (uint32_t)(((int64_t)da * sph) >> 16));
        int32_t x = cx + (int32_t)((int64_t)r * isin((uint16_t)(ph + 16384u)) / 16384);
        int32_t y = cy + (int32_t)((int64_t)r * isin(ph) / 16384);
        if (x < 0) { x = 0; }
        if (y < 0) { y = 0; }
        if (x > X_MAX_PULSE) { x = X_MAX_PULSE; }
        if (y > Y_MAX_PULSE) { y = Y_MAX_PULSE; }
        slots[AXIS_X] = x;
        slots[AXIS_Y] = y;
        bee_sendSipFrame(slots);
    }

    uint16_t ph_end = (uint16_t)(a0 + da);
    slots[AXIS_X] = cx + (int32_t)((int64_t)r * isin((uint16_t)(ph_end + 16384u)) / 16384);
    slots[AXIS_Y] = cy + (int32_t)((int64_t)r * isin(ph_end) / 16384);
    bee_sendSipFrame(slots);
    return 1;
}

static uint32_t rnd16(void);

/* 以当前位置为起点画整圆：自动挑一个能容纳整圆的圆心方向 */
static int xy_circle_from_here(int32_t r, uint32_t vmax)
{
    int32_t px = 0, py = 0;
    if (!bee_getActualPosition(AXIS_X, &px)) { return 0; }
    if (!bee_getActualPosition(AXIS_Y, &py)) { return 0; }

    uint32_t start = rnd16() & 3u;

    for (unsigned k = 0; k < 4u; k++) {
        unsigned d = (start + k) & 3u;
        int32_t cx = px, cy = py;
        uint16_t a0 = 0;

        switch (d) {
        case 0:  cx = px + r; a0 = 32768u; break;   /* 圆心在右，起点 180° */
        case 1:  cx = px - r; a0 = 0u;     break;   /* 圆心在左，起点 0° */
        case 2:  cy = py + r; a0 = 49152u; break;   /* 圆心在上，起点 270° */
        default: cy = py - r; a0 = 16384u; break;   /* 圆心在下，起点 90° */
        }

        if (cx - r < 0 || cx + r > X_MAX_PULSE) { continue; }
        if (cy - r < 0 || cy + r > Y_MAX_PULSE) { continue; }

        return xy_arc(cx, cy, r, a0, 65536u, vmax);   /* 整圆 360° */
    }
    return -2;
}

/* 椭圆插补：半长轴 a、半短轴 b，起相位 a0，扫一整圈 */
static int xy_ellipse_arc(int32_t cx, int32_t cy, int32_t a, int32_t b,
                          uint16_t a0, uint32_t vmax)
{
    if (g_state != ST_READY || !g_run) { return 0; }

    int32_t sx = cx + (int32_t)((int64_t)a * isin((uint16_t)(a0 + 16384u)) / 16384);
    int32_t sy = cy + (int32_t)((int64_t)b * isin(a0) / 16384);
    if (sx < 0 || sy < 0 || sx > X_MAX_PULSE || sy > Y_MAX_PULSE) { return -2; }

    int32_t px = 0, py = 0;
    if (!bee_getActualPosition(AXIS_X, &px)) { return 0; }
    if (!bee_getActualPosition(AXIS_Y, &py)) { return 0; }
    if (px != sx || py != sy) {
        int r0 = xy_move_v(sx, sy, vmax);
        if (r0 != 1) { return r0; }
    }

    /* 周长近似 π(a+b)，够用来规划速度 */
    int64_t L = (int64_t)31416 * ((int64_t)a + b) / 10000;
    uint32_t dur = (uint32_t)((3u * (uint64_t)L) / (2u * (uint64_t)vmax));
    if (dur < 300u) { dur = 300u; }

    if (!bee_setInterpolationPositionMode(AXIS_X)) { return 0; }
    if (!bee_setInterpolationPositionMode(AXIS_Y)) { return 0; }
    if (!bee_writeIndex(BEE_IDX_INTERP_TARGET, AXIS_X, sx)) { return 0; }
    if (!bee_writeIndex(BEE_IDX_INTERP_TARGET, AXIS_Y, sy)) { return 0; }

    static int32_t slots[32];
    for (unsigned i = 0; i < 32u; i++) { slots[i] = 0; }

    uint32_t frames = (dur + 9u) / 10u;
    uint32_t cyc10 = g_cyc_per_ms * 10u;
    uint32_t deadline = DWT_CYCCNT_REG;

    for (uint32_t f = 1; f <= frames; f++) {
        deadline += cyc10;
        while ((int32_t)(DWT_CYCCNT_REG - deadline) < 0) {
            if (motion_abort()) {
                (void)bee_setPowerOff(AXIS_X);
                (void)bee_setPowerOff(AXIS_Y);
                return 0;
            }
        }

        uint32_t tn = f * 10u;
        if (tn > dur) { tn = dur; }

        int32_t sph = traj_smooth(65536, tn, dur);
        uint16_t ph = (uint16_t)(a0 + (uint32_t)sph);

        int32_t x = cx + (int32_t)((int64_t)a * isin((uint16_t)(ph + 16384u)) / 16384);
        int32_t y = cy + (int32_t)((int64_t)b * isin(ph) / 16384);
        if (x < 0) { x = 0; }
        if (y < 0) { y = 0; }
        if (x > X_MAX_PULSE) { x = X_MAX_PULSE; }
        if (y > Y_MAX_PULSE) { y = Y_MAX_PULSE; }
        slots[AXIS_X] = x;
        slots[AXIS_Y] = y;
        bee_sendSipFrame(slots);
    }

    slots[AXIS_X] = sx;
    slots[AXIS_Y] = sy;
    bee_sendSipFrame(slots);
    return 1;
}

/* 从当前位置起画椭圆，长短轴比 2:1；major_mm 是长轴全长 */
static int xy_ellipse(int32_t major_mm, uint32_t vmax)
{
    int32_t a = mm_to_pulse(major_mm) / 2;
    int32_t b = a / 2;
    if (a < 2 * PULSE_PER_MM || b < PULSE_PER_MM) { return 0; }

    int32_t px = 0, py = 0;
    if (!bee_getActualPosition(AXIS_X, &px)) { return 0; }
    if (!bee_getActualPosition(AXIS_Y, &py)) { return 0; }

    for (unsigned d = 0; d < 4u; d++) {
        int32_t cx = px, cy = py;
        uint16_t a0 = 0;

        switch (d) {
        case 0:  cx = px + a; a0 = 32768u; break;   /* 起点在左端 */
        case 1:  cx = px - a; a0 = 0u;     break;   /* 起点在右端 */
        case 2:  cy = py + b; a0 = 49152u; break;   /* 起点在下端 */
        default: cy = py - b; a0 = 16384u; break;   /* 起点在上端 */
        }

        if (cx - a < 0 || cx + a > X_MAX_PULSE) { continue; }
        if (cy - b < 0 || cy + b > Y_MAX_PULSE) { continue; }

        return xy_ellipse_arc(cx, cy, a, b, a0, vmax);
    }
    return -2;
}

/* 三次贝塞尔：P0=当前位置，P1/P2 控制点，P3 终点 */
static int32_t bez1(int32_t p0, int32_t p1, int32_t p2, int32_t p3, int32_t t)
{
    int64_t u = 1000 - t;
    int64_t u2 = u * u, t2 = (int64_t)t * t;
    int64_t v = u2 * u * p0 + 3 * u2 * t * p1 + 3 * u * t2 * p2 + t2 * t * p3;
    return (int32_t)(v / 1000000000LL);
}

static int bez_dist(int32_t x0, int32_t y0, int32_t x1, int32_t y1,
                    int32_t x2, int32_t y2, int32_t x3, int32_t y3)
{
    int64_t len = 0;
    int32_t lx = x0, ly = y0;
    for (int i = 1; i <= 24; i++) {
        int32_t t = i * 1000 / 24;
        int32_t x = bez1(x0, x1, x2, x3, t);
        int32_t y = bez1(y0, y1, y2, y3, t);
        int64_t dx = (int64_t)x - lx, dy = (int64_t)y - ly;
        int64_t d2 = dx * dx + dy * dy;
        /* 整数开方（牛顿迭代） */
        int64_t r = d2, q;
        if (r <= 0) { continue; }
        q = r;
        for (int k = 0; k < 24 && q > 0; k++) { q = (q + r / q) / 2; }
        len += q;
        lx = x; ly = y;
    }
    return (int32_t)len;
}

static int xy_bezier(int32_t x1, int32_t y1, int32_t x2, int32_t y2,
                     int32_t x3, int32_t y3, uint32_t vmax)
{
    if (g_state != ST_READY || !g_run) { return 0; }

    if (x3 < 0 || y3 < 0 || x3 > X_MAX_PULSE || y3 > Y_MAX_PULSE) { return -2; }

    int32_t px = 0, py = 0;
    if (!bee_getActualPosition(AXIS_X, &px)) { return 0; }
    if (!bee_getActualPosition(AXIS_Y, &py)) { return 0; }

    int32_t L = bez_dist(px, py, x1, y1, x2, y2, x3, y3);
    if (L <= 0) { return 0; }

    uint32_t dur = (uint32_t)((3u * (uint64_t)L) / (2u * (uint64_t)vmax));
    if (dur < 300u) { dur = 300u; }

    if (!bee_setInterpolationPositionMode(AXIS_X)) { return 0; }
    if (!bee_setInterpolationPositionMode(AXIS_Y)) { return 0; }
    if (!bee_writeIndex(BEE_IDX_INTERP_TARGET, AXIS_X, px)) { return 0; }
    if (!bee_writeIndex(BEE_IDX_INTERP_TARGET, AXIS_Y, py)) { return 0; }

    static int32_t slots[32];
    for (unsigned i = 0; i < 32u; i++) { slots[i] = 0; }

    uint32_t frames = (dur + 9u) / 10u;
    uint32_t cyc10 = g_cyc_per_ms * 10u;
    uint32_t deadline = DWT_CYCCNT_REG;

    for (uint32_t f = 1; f <= frames; f++) {
        deadline += cyc10;
        while ((int32_t)(DWT_CYCCNT_REG - deadline) < 0) {
            if (motion_abort()) {
                (void)bee_setPowerOff(AXIS_X);
                (void)bee_setPowerOff(AXIS_Y);
                return 0;
            }
        }

        uint32_t tn = f * 10u;
        if (tn > dur) { tn = dur; }

        int32_t sw = traj_smooth(1000, tn, dur);      /* 0..1000 */
        int32_t x = bez1(px, x1, x2, x3, sw);
        int32_t y = bez1(py, y1, y2, y3, sw);
        if (x < 0) { x = 0; }
        if (y < 0) { y = 0; }
        if (x > X_MAX_PULSE) { x = X_MAX_PULSE; }
        if (y > Y_MAX_PULSE) { y = Y_MAX_PULSE; }
        slots[AXIS_X] = x;
        slots[AXIS_Y] = y;
        bee_sendSipFrame(slots);
    }

    slots[AXIS_X] = x3;
    slots[AXIS_Y] = y3;
    bee_sendSipFrame(slots);
    return 1;
}

/* 伪随机 */
static uint32_t g_rnd = 0x12345678u;
static int g_fail = 0;
static uint32_t rnd16(void)
{
    g_rnd = g_rnd * 1103515245u + 12345u;
    return (g_rnd >> 8) & 0xFFFFu;
}
static int32_t rnd_range(int32_t lo, int32_t hi)
{
    return lo + (int32_t)(rnd16() % (uint32_t)(hi - lo + 1));
}

/* 随机画一个正方形：随机位置、随机边长 40~120mm */
static int rnd_square_once(uint32_t vmax)
{
    int32_t side = rnd_range(40, 120) * PULSE_PER_MM;
    if (side > X_MAX_PULSE || side > Y_MAX_PULSE) { return -2; }

    int32_t x0 = rnd_range(0, (X_MAX_PULSE - side) / PULSE_PER_MM) * PULSE_PER_MM;
    int32_t y0 = rnd_range(0, (Y_MAX_PULSE - side) / PULSE_PER_MM) * PULSE_PER_MM;

    if (xy_move_v(x0, y0, vmax) != 1) { return 0; }
    if (xy_move_v(x0 + side, y0, vmax) != 1) { return 0; }
    if (xy_move_v(x0 + side, y0 + side, vmax) != 1) { return 0; }
    if (xy_move_v(x0, y0 + side, vmax) != 1) { return 0; }
    if (xy_move_v(x0, y0, vmax) != 1) { return 0; }
    return 1;
}

/* 随机速度：60..200 mm/s */
static uint32_t rnd_speed(void)
{
    int32_t mms = rnd_range(60, 200);
    uint32_t v = (uint32_t)(((int64_t)mms * PULSE_PER_MM) / 1000);
    if (v < 1u) { v = 1u; }
    if (v > VMAX_PULSE_MS) { v = VMAX_PULSE_MS; }
    return v;
}

/* 找一个离当前位置至少 100mm 的随机目标点 */
static void rnd_far_point(int32_t *out_x, int32_t *out_y)
{
    int32_t px = 0, py = 0;
    (void)bee_getActualPosition(AXIS_X, &px);
    (void)bee_getActualPosition(AXIS_Y, &py);

    const int32_t min_mm = 100;
    int64_t need = (int64_t)min_mm * PULSE_PER_MM * min_mm * PULSE_PER_MM;

    int32_t bx = 10 * PULSE_PER_MM, by = 10 * PULSE_PER_MM;
    int64_t best = -1;

    for (int k = 0; k < 80; k++) {
        int32_t x = rnd_range(10, 230) * PULSE_PER_MM;
        int32_t y = rnd_range(10, 170) * PULSE_PER_MM;
        int64_t dx = (int64_t)x - px;
        int64_t dy = (int64_t)y - py;
        int64_t d2 = dx * dx + dy * dy;

        if (d2 > best) { best = d2; bx = x; by = y; }
        if (d2 >= need) { break; }
    }

    *out_x = bx;
    *out_y = by;
}

/* 随机演示：先走 points 个随机点（直线插补），再画 arcs 个随机圆弧 */
static int xy_random(int points, int arcs, uint32_t vmax)
{
    for (int i = 0; i < points; i++) {
        if (!g_run || g_state != ST_READY) { return 0; }

        int32_t x = 0, y = 0;
        rnd_far_point(&x, &y);
        int r0 = xy_move_v(x, y, rnd_speed());
        if (r0 == -2) {
            /* 目标越界就换一个 */
            x = rnd_range(10, 60) * PULSE_PER_MM;
            y = rnd_range(10, 60) * PULSE_PER_MM;
            r0 = xy_move_v(x, y, vmax);
        }
        if (r0 != 1) { return r0; }
    }

    for (int i = 0; i < arcs; i++) {
        if (!g_run || g_state != ST_READY) { return 0; }

        /* 半径 55~85mm，靠近角落时逐步缩小直到能放下整圆 */
        int32_t rmm = rnd_range(55, 85);
        int r0 = -2;
        while (rmm >= 20) {
            r0 = xy_circle_from_here(rmm * PULSE_PER_MM, vmax);
            if (r0 != -2) { break; }
            rmm -= 8;
        }
        if (r0 != 1) { return r0; }
    }
    return 1;
}

/* 方框：以当前点为起点，边长 size_mm */
static int xy_square(int32_t size_mm, uint32_t vmax)
{
    int32_t px = 0, py = 0;
    if (!bee_getActualPosition(AXIS_X, &px)) { return 0; }
    if (!bee_getActualPosition(AXIS_Y, &py)) { return 0; }

    int32_t s = mm_to_pulse(size_mm);
    if (s <= 0) { return 0; }
    if (px + s > X_MAX_PULSE || py + s > Y_MAX_PULSE) { return -2; }

    if (xy_move_v(px + s, py, vmax) != 1) { return 0; }
    if (xy_move_v(px + s, py + s, vmax) != 1) { return 0; }
    if (xy_move_v(px, py + s, vmax) != 1) { return 0; }
    if (xy_move_v(px, py, vmax) != 1) { return 0; }
    return 1;
}

/* 圆：直径 dia_mm，points 段 */
/* D<dia> 整圆：以当前位置为起点，连续圆弧插补（不再逐点走） */
/* D<dia> 整圆：以当前位置为起点，连续圆弧插补（不再逐点走） */
static int xy_circle(int32_t dia_mm, int points, uint32_t vmax)
{
    (void)points;

    int32_t px = 0, py = 0;
    if (!bee_getActualPosition(AXIS_X, &px)) { return 0; }
    if (!bee_getActualPosition(AXIS_Y, &py)) { return 0; }

    int32_t r = mm_to_pulse(dia_mm) / 2;
    if (r <= 0) { return 0; }

    for (unsigned d = 0; d < 4u; d++) {
        int32_t cx = px, cy = py;
        uint16_t a0 = 0;

        switch (d) {
        case 0:  cy = py + r; a0 = 49152u; break;
        case 1:  cy = py - r; a0 = 16384u; break;
        case 2:  cx = px + r; a0 = 32768u; break;
        default: cx = px - r; a0 = 0u;     break;
        }

        if (cx - r < 0 || cx + r > X_MAX_PULSE) { continue; }
        if (cy - r < 0 || cy + r > Y_MAX_PULSE) { continue; }

        return xy_arc(cx, cy, r, a0, 65536u, vmax);
    }
    return -2;
}

static int handle_motor_cmd(char *cmd, const char *arg)
{
    int32_t v;
    const char *p = arg;

    if (str_eq(cmd, "demo")) {
        char mode[8];
        unsigned mn = 0;
        while (*p != '\0' && *p != ' ' && mn < 7u) { mode[mn++] = *p++; }
        mode[mn] = '\0';
        while (*p == ' ') { p++; }

        int m = 1;                                  /* 默认 wave */
        if (str_eq(mode, "sync"))  { m = 0; }
        if (str_eq(mode, "wave"))  { m = 1; }
        if (str_eq(mode, "fan"))   { m = 2; }
        if (str_eq(mode, "sin"))   { m = 3; }
        if (str_eq(mode, "chase")) { m = 4; }
        if (str_eq(mode, "seq"))   { m = 5; }
        if (str_eq(mode, "flow"))  { m = 5; }
        if (str_eq(mode, "show") || str_eq(mode, "breathe")) { m = 6; }

        int32_t cyc = 3;
        if (!parse_i32(&p, &cyc)) { cyc = 3; }
        if (cyc < 1) { cyc = 1; }
        if (cyc > 10) { cyc = 10; }

        int32_t mv = 0;
        if (!parse_i32(&p, &mv)) { mv = (m == 5) ? 1000 : 600; }
        if (mv < 100) { mv = 100; }
        if (mv > 10000) { mv = 10000; }

        int32_t amp = 0;
        if (!parse_i32(&p, &amp)) { amp = (m == 5) ? 512000 : (m == 6 ? 25600 : 51200); }
        if (amp == 0) { amp = 51200; }

        run_demo(m, (uint32_t)cyc, (uint32_t)mv, amp);
        return 1;
    }

    if (str_eq(cmd, "traj")) {
        int32_t delta, dur;
        if (!parse_i32(&p, &delta)) { reply("ERR ARG\r\n"); return 1; }
        if (!parse_i32(&p, &dur)) {
            dur = (int32_t)traj_duration_for(delta, 2000u, 300u);
        }
        if (dur < 20) { dur = 20; }
        run_trajectory(delta, (uint32_t)dur);
        return 1;
    }

    if (str_eq(cmd, "sip")) {
        if (!parse_i32(&p, &v)) { reply("ERR ARG\r\n"); return 1; }
        if (g_state != ST_READY) { reply("ERR NOMOTOR\r\n"); return 1; }
        int32_t slots[32];
        for (unsigned i = 0; i < 32u; i++) { slots[i] = 0; }
        slots[g_motor_id] = v;
        reply(bee_sendSipFrame(slots) ? "OK\r\n" : "ERR\r\n");
        return 1;
    }

    if (str_eq(cmd, "scan")) {
        g_found = bee_scanDevices(g_ids, BEE_ID_MAX, SCAN_TIMEOUT_MS);
        if (g_found > 0) {
            g_motor_id = g_ids[0];
            g_state = ST_READY;
        } else {
            g_state = ST_NO_MOTOR;
        }
        g_state_t = millis();
        reply("FOUND ");
        reply_i32(g_found);
        for (int i = 0; i < g_found && i < 8; i++) {
            reply(" ");
            reply_i32(g_ids[i]);
        }
        reply("\r\n");
        return 1;
    }

    if (g_state != ST_READY) {
        if (str_eq(cmd, "on") || str_eq(cmd, "off") || str_eq(cmd, "vel") ||
            str_eq(cmd, "pos") || str_eq(cmd, "acc") || str_eq(cmd, "stop") ||
            str_eq(cmd, "read") || str_eq(cmd, "raw")) {
            reply("ERR NOMOTOR\r\n");
            return 1;
        }
    }

    if (str_eq(cmd, "on") || str_eq(cmd, "off")) {
        if (parse_i32(&p, &v)) { g_motor_id = (uint8_t)v; }
        int ok = str_eq(cmd, "on") ? bee_setPowerOn(g_motor_id)
                                   : bee_setPowerOff(g_motor_id);
        reply(ok ? "OK\r\n" : "TIMEOUT\r\n");
        return 1;
    }

    if (str_eq(cmd, "vel")) {
        if (!parse_i32(&p, &v)) { reply("ERR ARG\r\n"); return 1; }
        if (!g_run) { reply("ERR STOP\r\n"); return 1; }
        if ((bee_setVelocityMode(g_motor_id) && bee_setTargetVelocity(g_motor_id, v))) {
            reply("OK VEL "); reply_i32(v); reply("\r\n");
        } else {
            reply("TIMEOUT\r\n");
        }
        return 1;
    }

    if (str_eq(cmd, "pos")) {
        if (!parse_i32(&p, &v)) { reply("ERR ARG\r\n"); return 1; }
        if (!g_run) { reply("ERR STOP\r\n"); return 1; }
        if ((bee_setPositionMode(g_motor_id) && bee_setTargetPosition(g_motor_id, v))) {
            reply("OK POS "); reply_i32(v); reply("\r\n");
        } else {
            reply("TIMEOUT\r\n");
        }
        return 1;
    }

    if (str_eq(cmd, "acc")) {
        if (!parse_i32(&p, &v)) { reply("ERR ARG\r\n"); return 1; }
        reply(bee_setAccTime(g_motor_id, v) ? "OK\r\n" : "TIMEOUT\r\n");
        return 1;
    }

    if (str_eq(cmd, "stop")) {
        if (!g_run) { reply("ERR STOP\r\n"); return 1; }
        reply(bee_setEStopMode(g_motor_id) ? "OK\r\n" : "TIMEOUT\r\n");
        return 1;
    }

    if (str_eq(cmd, "read")) {
        int32_t pos, vel, st;
        if (!(bee_getActualPosition(g_motor_id, &pos) && bee_getActualVelocity(g_motor_id, &vel) && bee_getStatus(g_motor_id, &st))) {
            reply("TIMEOUT\r\n");
            return 1;
        }
        reply("POS "); reply_i32(pos);
        reply(" VEL "); reply_i32(vel);
        reply(" ST 0x");
        for (int sh = 28; sh >= 0; sh -= 4) {
            unsigned d = ((uint32_t)st >> (unsigned)sh) & 0xFu;
            uart_putc(USART1, (char)(d < 10u ? '0' + d : 'A' + d - 10u));
        }
        reply("\r\n");
        return 1;
    }

    if (str_eq(cmd, "id")) {
        if (!parse_i32(&p, &v) || v < 0 || v >= BEE_ID_MAX) {
            reply("ERR ARG\r\n");
            return 1;
        }
        g_motor_id = (uint8_t)v;
        reply("OK ID "); reply_i32(g_motor_id); reply("\r\n");
        return 1;
    }

    if (str_eq(cmd, "baud")) {
        if (!parse_i32(&p, &v) || v < 1200 || v > 3000000) {
            reply("ERR ARG\r\n");
            return 1;
        }
        bee_setBaud((uint32_t)v);
        reply("OK BAUD "); reply_i32(v); reply("\r\n");
        return 1;
    }

    if (str_eq(cmd, "raw")) {
        int32_t func, index, id, data, out;
        if (!parse_i32(&p, &func) || !parse_i32(&p, &index) ||
            !parse_i32(&p, &id) || !parse_i32(&p, &data)) {
            reply("ERR ARG\r\n");
            return 1;
        }
        if (bee_xfer((uint8_t)func, (uint8_t)index, (uint8_t)id, data,
                       &out, 30u)) {
            reply("RX "); reply_i32(out); reply("\r\n");
        } else {
            reply("TIMEOUT\r\n");
        }
        return 1;
    }

    return 0;
}

static void handle_line(char *s)
{
    while (*s == ' ') { s++; }
    if (*s == '\0') { reply_status(); return; }

    if (str_eq(s, "?")) { reply_status(); return; }
    if (str_eq(s, "h") || str_eq(s, "help")) { reply_help(); return; }

    if (str_eq(s, "flow")) {
        g_mode = MODE_FLOW;
        g_flow_idx = 0;
        g_flow_tick = 0;
        g_report = 1;
        reply_status();
        return;
    }
    if (str_eq(s, "auto")) {
        g_mode = MODE_AUTO;
        g_report = 1;
        reply_status();
        return;
    }
    if (str_eq(s, "manual") || str_eq(s, "man")) {
        enter_manual();
        g_report = 1;
        reply_status();
        return;
    }

    if (lower_ch(s[0]) == 'y' && s[1] == '=') {
        uint8_t bits[4];
        int okb = 1;
        for (unsigned i = 0; i < 4u; i++) {
            if (s[2 + i] != '0' && s[2 + i] != '1') { okb = 0; break; }
            bits[i] = (uint8_t)(s[2 + i] - '0');
        }
        if (okb && s[6] == '\0') {
            enter_manual();
            for (unsigned i = 0; i < 4u; i++) { g_cmd_y[i] = bits[i]; }
            g_report = 1;
            reply_status();
        } else {
            reply("ERR\r\n");
        }
        return;
    }

    if (lower_ch(s[0]) == 'y' && s[1] >= '0' && s[1] <= '3' && s[2] == '=') {
        unsigned idx = (unsigned)(s[1] - '0');
        if ((s[3] == '0' || s[3] == '1') && s[4] == '\0') {
            enter_manual();
            g_cmd_y[idx] = (uint8_t)(s[3] - '0');
            g_report = 1;
            reply_status();
        } else {
            reply("ERR\r\n");
        }
        return;
    }

    char cmd[8];
    unsigned n = 0;
    while (*s != '\0' && *s != ' ' && n < (unsigned)(sizeof(cmd) - 1u)) {
        cmd[n++] = *s++;
    }
    cmd[n] = '\0';
    while (*s == ' ') { s++; }

    /* ---- XY 双轴命令 ---- */
    if (str_eq(cmd, "home")) {
        char a[6];
        unsigned an = 0;
        while (*s == ' ') { s++; }
        while (*s != '\0' && *s != ' ' && an < 5u) { a[an++] = *s++; }
        a[an] = '\0';

        int ok;
        if (a[0] == '\0' || str_eq(a, "all")) {
            ok = home_axis(AXIS_X) && home_axis(AXIS_Y);
        } else if (str_eq(a, "x")) {
            ok = home_axis(AXIS_X);
        } else if (str_eq(a, "y")) {
            ok = home_axis(AXIS_Y);
        } else {
            reply("ERR AXIS\r\n");
            return;
        }
        reply(ok ? "HOMED\r\n" : "FAIL\r\n");
        return;
    }

    if (str_eq(cmd, "pos")) {
        int32_t px = 0, py = 0;
        if (!bee_getActualPosition(AXIS_X, &px) ||
            !bee_getActualPosition(AXIS_Y, &py)) {
            reply("TIMEOUT\r\n");
            return;
        }
        reply("X "); reply_mm(px);
        reply(" mm  Y "); reply_mm(py);
        reply(" mm\r\n");
        return;
    }

    if (str_eq(cmd, "zero")) {
        char a[6];
        unsigned an = 0;
        while (*s == ' ') { s++; }
        while (*s != '\0' && *s != ' ' && an < 5u) { a[an++] = *s++; }
        a[an] = '\0';

        int ok;
        if (a[0] == '\0' || str_eq(a, "all")) {
            ok = zero_axis(AXIS_X) && zero_axis(AXIS_Y);
        } else if (str_eq(a, "x")) {
            ok = zero_axis(AXIS_X);
        } else if (str_eq(a, "y")) {
            ok = zero_axis(AXIS_Y);
        } else {
            reply("ERR AXIS\r\n");
            return;
        }
        reply(ok ? "OK\r\n" : "FAIL\r\n");
        return;
    }

    if (str_eq(cmd, "move")) {              /* 单位：mm，可选第三参数是速度 mm/s */
        int32_t mx, my, spd = 0;
        if (!parse_milli(&s, &mx) || !parse_milli(&s, &my)) {
            reply("ERR ARG\r\n");
            return;
        }
        (void)parse_i32(&s, &spd);         /* 未写则用默认速度 */

        uint32_t vmax = VMAX_PULSE_MS;
        if (spd > 0) {
            vmax = (uint32_t)(((int64_t)spd * PULSE_PER_MM) / 1000);
            if (vmax < 1u) { vmax = 1u; }
            if (vmax > VMAX_PULSE_MS) { vmax = VMAX_PULSE_MS; }
        }

        if (mx < 0 || my < 0) {
            reply("ERR LIMIT\r\n");
            return;
        }
        int ok = xy_move_v(mm_to_pulse(mx), mm_to_pulse(my), vmax);
        if (ok == -1) {
            reply("ERR LIMIT\r\n");
            return;
        }
        if (ok == -2) {
            reply("ERR RANGE\r\n");
            return;
        }
        if (ok == 1) {
            reply("DONE X "); reply_mm(mm_to_pulse(mx));
            reply(" mm  Y "); reply_mm(mm_to_pulse(my));
            reply(" mm\r\n");
        } else {
            reply("FAIL\r\n");
        }
        return;
    }

    if (str_eq(cmd, "movep")) {             /* 单位：pulse */
        int32_t tx, ty;
        if (!parse_i32(&s, &tx) || !parse_i32(&s, &ty)) {
            reply("ERR ARG\r\n");
            return;
        }
        int r = xy_move(tx, ty);
        if (r == -1) {
            reply("ERR LIMIT\r\n");
        } else if (r == -2) {
            reply("ERR RANGE\r\n");
        } else {
            reply(r == 1 ? "DONE\r\n" : "FAIL\r\n");
        }
        return;
    }

    if (str_eq(cmd, "jog")) {
        char a[6];
        unsigned an = 0;
        while (*s == ' ') { s++; }
        while (*s != '\0' && *s != ' ' && an < 5u) { a[an++] = *s++; }
        a[an] = '\0';

        int32_t d = 0;
        if (!parse_milli(&s, &d)) { reply("ERR ARG\r\n"); return; }

        int32_t px = 0, py = 0;
        if (!bee_getActualPosition(AXIS_X, &px) ||
            !bee_getActualPosition(AXIS_Y, &py)) {
            reply("TIMEOUT\r\n");
            return;
        }

        int32_t tx = px, ty = py;
        if (str_eq(a, "x")) {
            tx = px + mm_to_pulse(d);
        } else if (str_eq(a, "y")) {
            ty = py + mm_to_pulse(d);
        } else {
            reply("ERR AXIS\r\n");
            return;
        }

        int r = xy_move(tx, ty);
        if (r == -1) { reply("ERR LIMIT\r\n"); }
        else if (r == -2) { reply("ERR RANGE\r\n"); }
        else { reply(r == 1 ? "DONE\r\n" : "FAIL\r\n"); }
        return;
    }

    if (str_eq(cmd, "xy")) {
        char sub[8];
        unsigned sn = 0;
        while (*s == ' ') { s++; }
        while (*s != '\0' && *s != ' ' && sn < 7u) { sub[sn++] = *s++; }
        sub[sn] = '\0';

        if (str_eq(sub, "square") || str_eq(sub, "sq")) {
            int32_t size = 0;
            if (!parse_milli(&s, &size) || size <= 0) {
                reply("ERR ARG\r\n");
                return;
            }
            int32_t spd = 0;
            (void)parse_i32(&s, &spd);
            uint32_t vmax = 128u;                  /* 默认 100mm/s */
            if (spd > 0) { vmax = (uint32_t)(((int64_t)spd * PULSE_PER_MM) / 1000); }
            int r2 = xy_square(size, vmax);
            if (r2 == 1) { reply("DONE SQUARE\r\n"); }
            else if (r2 == -2) { reply("ERR RANGE\r\n"); }
            else { reply("FAIL\r\n"); }
            return;
        }

        if (str_eq(sub, "circle") || str_eq(sub, "cir")) {
            int32_t dia = 0, pts = 24;
            if (!parse_milli(&s, &dia) || dia <= 0) {
                reply("ERR ARG\r\n");
                return;
            }
            (void)parse_i32(&s, &pts);
            int32_t spd = 0;
            (void)parse_i32(&s, &spd);
            uint32_t vmax = 128u;                  /* 默认 100mm/s */
            if (spd > 0) { vmax = (uint32_t)(((int64_t)spd * PULSE_PER_MM) / 1000); }
            int r3 = xy_circle(dia, (int)pts, vmax);
            if (r3 == 1) { reply("DONE CIRCLE\r\n"); }
            else if (r3 == -2) { reply("ERR RANGE\r\n"); }
            else { reply("FAIL\r\n"); }
            return;
        }

        reply("ERR SUB\r\n");
        return;
    }

    if (str_eq(cmd, "back")) {              /* back <x> <y> [mm/s] [n]：来回跑 n 趟 */
        int32_t mx, my, spd = 0, n = 1;
        if (!parse_milli(&s, &mx) || !parse_milli(&s, &my)) {
            reply("ERR ARG\r\n");
            return;
        }
        (void)parse_i32(&s, &spd);
        (void)parse_i32(&s, &n);
        if (n < 1) { n = 1; }
        if (n > 20) { n = 20; }

        uint32_t vmax = VMAX_PULSE_MS;
        if (spd > 0) {
            vmax = (uint32_t)(((int64_t)spd * PULSE_PER_MM) / 1000);
            if (vmax < 1u) { vmax = 1u; }
            if (vmax > VMAX_PULSE_MS) { vmax = VMAX_PULSE_MS; }
        }

        int32_t px = 0, py = 0;
        if (!bee_getActualPosition(AXIS_X, &px) ||
            !bee_getActualPosition(AXIS_Y, &py)) {
            reply("TIMEOUT\r\n");
            return;
        }

        for (int32_t i = 0; i < n; i++) {
            if (!g_run) { break; }
            if (xy_move_v(mm_to_pulse(mx), mm_to_pulse(my), vmax) != 1) {
                reply("FAIL\r\n");
                return;
            }
            if (!g_run) { break; }
            if (xy_move_v(px, py, vmax) != 1) {
                reply("FAIL\r\n");
                return;
            }
        }
        reply("DONE BACK\r\n");
        return;
    }

    if (str_eq(cmd, "diag")) {              /* 中心圆 + 外切正方形，对比插补 */
        int32_t rmm = 70, spd = 10;
        (void)parse_i32(&s, &rmm);
        (void)parse_i32(&s, &spd);
        if (rmm < 20) { rmm = 20; }
        if (rmm > 85) { rmm = 85; }
        if (spd < 1) { spd = 10; }

        uint32_t vmax = (uint32_t)(((int64_t)spd * PULSE_PER_MM) / 1000);
        if (vmax < 1u) { vmax = 1u; }

        int32_t cx = (X_MAX_PULSE / 2);
        int32_t cy = (Y_MAX_PULSE / 2);
        int32_t r  = rmm * PULSE_PER_MM;

        if (g_state != ST_READY || !g_run) { reply("ERR STOP\r\n"); return; }

        if (!axes_enable()) { reply("ERR ENABLE\r\n"); return; }

        /* 1) 外切正方形：边长 2r，先跑到左下角再走四条边 */
        if (xy_move_v(cx - r, cy - r, vmax) != 1) { reply("FAIL\r\n"); return; }
        if (xy_move_v(cx + r, cy - r, vmax) != 1) { reply("FAIL\r\n"); return; }
        if (xy_move_v(cx + r, cy + r, vmax) != 1) { reply("FAIL\r\n"); return; }
        if (xy_move_v(cx - r, cy + r, vmax) != 1) { reply("FAIL\r\n"); return; }
        if (xy_move_v(cx - r, cy - r, vmax) != 1) { reply("FAIL\r\n"); return; }
        reply("SQUARE DONE\r\n");

        /* 2) 同一个中心、同一个半径的整圆 */
        int r2 = xy_arc(cx, cy, r, 32768u, 65536u, vmax);
        if (r2 != 1) { reply("FAIL\r\n"); return; }
        reply("CIRCLE DONE\r\n");
        return;
    }

    if (str_eq(cmd, "stress")) {            /* stress [分钟]：长时间随机压力测试 */
        int32_t mins = 20;
        (void)parse_i32(&s, &mins);
        if (mins < 0) { mins = 0; }
        if (mins > 1440) { mins = 1440; }
        int forever = (mins == 0);          /* stress 0 = 一直跑 */

        if (g_state != ST_READY || !g_run) { reply("ERR STOP\r\n"); return; }

        if (!axes_enable()) { reply("ERR ENABLE\r\n"); return; }

        g_rnd = millis() * 2654435761u + 0x9E3779B9u;

        uint32_t t_end = millis() + (uint32_t)mins * 60000u;
        uint32_t t_next_report = millis() + 60000u;
        int32_t prims = 0;

        while (forever || (int32_t)(millis() - t_end) < 0) {
            if (g_abort) {
                reply("STRESS ABORT\r\n");
                g_abort = 0;
                return;
            }
            if (!g_run) {
                /* STOP：释放电机，等松开后重新使能继续跑 */
                (void)bee_setPowerOff(AXIS_X);
                (void)bee_setPowerOff(AXIS_Y);
                reply("PAUSED\r\n");
                wait_for_run();
                axes_enable();
                delay_ms(50);
                reply("RESUME\r\n");
                continue;
            }
            if (g_state != ST_READY) { break; }

            int pts = 1 + (int)(rnd16() % 3u);
            int arcs = 1 + (int)(rnd16() % 2u);
            int r = xy_random(pts, arcs, rnd_speed());
            if (r == 1) {
                prims += pts + arcs;
                g_fail = 0;
            } else if (r == -2) {
                /* 放不下，跳过这一段 */
            } else if (!g_run || g_abort) {
                /* STOP 或 stop 命令打断，不计失败 */
            } else {
                /* 单段失败不立刻中止：连续 5 次失败才放弃，方便通宵跑 */
                g_fail++;
                reply("FAIL "); reply_i32(g_fail); reply("\r\n");
                delay_ms(200);
                if (g_fail >= 5) {
                    reply("STRESS ABORT\r\n");
                    return;
                }
            }

            if ((int32_t)(millis() - t_next_report) >= 0) {
                reply("T+"); reply_i32(prims); reply(" SEG\r\n");
                t_next_report += 60000u;
            }
        }

        reply("STRESS DONE\r\n");
        return;
    }

    if (str_eq(cmd, "bezier")) {            /* bezier x1 y1 x2 y2 x3 y3 [mm/s] */
        int32_t c[6];
        for (int i = 0; i < 6; i++) {
            if (!parse_milli(&s, &c[i])) { reply("ERR ARG\r\n"); return; }
        }
        int32_t spd = 100;
        (void)parse_i32(&s, &spd);
        if (spd <= 0) { spd = 100; }
        if (spd > 250) { spd = 250; }

        if (g_state != ST_READY || !g_run) { reply("ERR STOP\r\n"); return; }
        if (!axes_enable()) { reply("ERR ENABLE\r\n"); return; }

        uint32_t v = (uint32_t)(((int64_t)spd * PULSE_PER_MM) / 1000);
        int r = xy_bezier(mm_to_pulse(c[0]), mm_to_pulse(c[1]),
                          mm_to_pulse(c[2]), mm_to_pulse(c[3]),
                          mm_to_pulse(c[4]), mm_to_pulse(c[5]), v);
        if (r == 1) { reply("DONE BEZIER\r\n"); }
        else if (r == -2) { reply("ERR RANGE\r\n"); }
        else { reply("FAIL\r\n"); }
        return;
    }

    if (str_eq(cmd, "rndbez")) {            /* rndbez [n] [mm/s]：随机贝塞尔 */
        int32_t n = 1, spd = 100;
        (void)parse_i32(&s, &n);
        (void)parse_i32(&s, &spd);
        if (n < 1) { n = 1; }
        if (spd <= 0) { spd = 100; }
        if (spd > 250) { spd = 250; }

        if (g_state != ST_READY || !g_run) { reply("ERR STOP\r\n"); return; }
        if (!axes_enable()) { reply("ERR ENABLE\r\n"); return; }
        g_rnd = millis() * 2654435761u + 0x9E3779B9u;

        uint32_t v = (uint32_t)(((int64_t)spd * PULSE_PER_MM) / 1000);
        int32_t done = 0;

        for (int32_t i = 0; i < n; i++) {
            if (motion_abort() || g_state != ST_READY) { break; }
            int32_t x1 = rnd_range(10, 230) * PULSE_PER_MM;
            int32_t y1 = rnd_range(10, 170) * PULSE_PER_MM;
            int32_t x2 = rnd_range(10, 230) * PULSE_PER_MM;
            int32_t y2 = rnd_range(10, 170) * PULSE_PER_MM;
            int32_t x3 = rnd_range(10, 230) * PULSE_PER_MM;
            int32_t y3 = rnd_range(10, 170) * PULSE_PER_MM;
            int r = xy_bezier(x1, y1, x2, y2, x3, y3, v);
            if (r != 1) { break; }
            done++;
        }
        reply("DONE "); reply_i32(done); reply(" BEZ\r\n");
        return;
    }

    if (str_eq(cmd, "ellipse")) {           /* ellipse <长轴mm> [mm/s]  长短轴 2:1 */
        int32_t major = 160, spd = 100;
        (void)parse_i32(&s, &major);
        (void)parse_i32(&s, &spd);
        if (major < 20) { major = 20; }
        if (spd <= 0) { spd = 100; }
        if (spd > 250) { spd = 250; }

        if (g_state != ST_READY || !g_run) { reply("ERR STOP\r\n"); return; }
        if (!axes_enable()) { reply("ERR ENABLE\r\n"); return; }

        uint32_t v = (uint32_t)(((int64_t)spd * PULSE_PER_MM) / 1000);
        int r = xy_ellipse(major * 1000, v);   /* mm → 毫单位 */
        if (r == 1) { reply("DONE ELLIPSE\r\n"); }
        else if (r == -2) { reply("ERR RANGE\r\n"); }
        else { reply("FAIL\r\n"); }
        return;
    }

    if (str_eq(cmd, "rndcir")) {            /* rndcir [n] [mm/s]：随机圆，n=0 一直跑 */
        int32_t n = 3, spd = 100;
        (void)parse_i32(&s, &n);
        (void)parse_i32(&s, &spd);
        if (n < 0) { n = 0; }
        if (spd <= 0) { spd = 100; }
        if (spd > 250) { spd = 250; }

        if (g_state != ST_READY || !g_run) { reply("ERR STOP\r\n"); return; }
        if (!axes_enable()) { reply("ERR ENABLE\r\n"); return; }
        g_rnd = millis() * 2654435761u + 0x9E3779B9u;

        uint32_t v = (uint32_t)(((int64_t)spd * PULSE_PER_MM) / 1000);
        int32_t done = 0;

        for (int32_t i = 0; n == 0 || i < n; i++) {
            if (motion_abort() || g_state != ST_READY) { break; }
            /* 半径 55~85mm，放不下就逐步缩小（最小 20mm） */
            int32_t rmm = rnd_range(55, 85);
            int r = -2;
            while (rmm >= 20) {
                r = xy_circle_from_here(rmm * PULSE_PER_MM, v);
                if (r != -2) { break; }
                rmm -= 8;
            }
            if (r == -2) { continue; }
            if (r != 1) { break; }
            done++;
        }
        reply("DONE "); reply_i32(done); reply(" CIR\r\n");
        return;
    }

    if (str_eq(cmd, "rndsq")) {             /* rndsq [n] [mm/s]：随机正方形，n=0 一直跑 */
        int32_t n = 3, spd = 100;
        (void)parse_i32(&s, &n);
        (void)parse_i32(&s, &spd);
        if (n < 0) { n = 0; }
        if (spd <= 0) { spd = 100; }
        if (spd > 250) { spd = 250; }

        if (g_state != ST_READY || !g_run) { reply("ERR STOP\r\n"); return; }
        if (!axes_enable()) { reply("ERR ENABLE\r\n"); return; }
        g_rnd = millis() * 2654435761u + 0x9E3779B9u;

        uint32_t v = (uint32_t)(((int64_t)spd * PULSE_PER_MM) / 1000);
        int32_t done = 0;

        for (int32_t i = 0; n == 0 || i < n; i++) {
            if (motion_abort() || g_state != ST_READY) { break; }
            int r = rnd_square_once(v);
            if (r == -2) { continue; }
            if (r != 1) { break; }
            done++;
        }
        reply("DONE "); reply_i32(done); reply(" SQ\r\n");
        return;
    }

    if (str_eq(cmd, "rndpts")) {            /* rndpts [n] [mm/s]：连续随机点，n=0 一直跑 */
        int32_t n = 10, spd = 100;
        (void)parse_i32(&s, &n);
        (void)parse_i32(&s, &spd);
        if (n < 0) { n = 0; }
        if (spd <= 0) { spd = 100; }
        if (spd > 250) { spd = 250; }

        if (g_state != ST_READY || !g_run) { reply("ERR STOP\r\n"); return; }

        if (!axes_enable()) { reply("ERR ENABLE\r\n"); return; }

        g_rnd = millis() * 2654435761u + 0x9E3779B9u;

        uint32_t v = (uint32_t)(((int64_t)spd * PULSE_PER_MM) / 1000);
        int32_t done = 0;

        for (int32_t i = 0; n == 0 || i < n; i++) {
            if (motion_abort() || g_state != ST_READY) { break; }

            int32_t x = 0, y = 0;
            rnd_far_point(&x, &y);

            if (xy_move_v(x, y, v) != 1) { break; }
            done++;
        }

        reply("DONE "); reply_i32(done); reply(" PTS\r\n");
        return;
    }

    if (str_eq(cmd, "rndpt")) {             /* 随机点，从当前位置直线插补过去 */
        int32_t spd = 100;
        (void)parse_i32(&s, &spd);
        if (spd <= 0) { spd = 100; }
        if (spd > 250) { spd = 250; }

        g_rnd = millis() * 2654435761u + 0x9E3779B9u;

        int32_t x = 0, y = 0;
        rnd_far_point(&x, &y);

        uint32_t v = (uint32_t)(((int64_t)spd * PULSE_PER_MM) / 1000);
        int r = xy_move_v(x, y, v);
        if (r == 1) {
            reply("DONE X "); reply_mm(x);
            reply(" mm  Y "); reply_mm(y);
            reply(" mm\r\n");
        } else if (r == -2) {
            reply("ERR RANGE\r\n");
        } else {
            reply("FAIL\r\n");
        }
        return;
    }

    if (str_eq(cmd, "rand")) {
        int32_t pts = 5, arcs = 3;
        (void)parse_i32(&s, &pts);
        (void)parse_i32(&s, &arcs);
        if (pts < 0) { pts = 0; }
        if (arcs < 0) { arcs = 0; }
        if (pts > 50) { pts = 50; }
        if (arcs > 30) { arcs = 30; }

        if (g_state != ST_READY || !g_run) { reply("ERR STOP\r\n"); return; }

        /* 两轴先使能（limit off），再开始 */
        if (!axes_enable()) { reply("ERR ENABLE\r\n"); return; }

        g_rnd = millis() * 2654435761u + 0x9E3779B9u;

        /* 200 mm/s = 256 pulse/ms */
        int r = xy_random((int)pts, (int)arcs, rnd_speed());
        if (r == 1) { reply("DONE RAND\r\n"); }
        else if (r == -2) { reply("ERR RANGE\r\n"); }
        else { reply("FAIL\r\n"); }
        return;
    }

    if (handle_motor_cmd(cmd, s)) {
        g_report = 1;
        return;
    }

    reply("ERR\r\n");
}

static void feed(char c)
{
    if (c == '\r' || c == '\n') {
        if (g_len > 0u) {
            g_line[g_len] = '\0';
            handle_line(g_line);
            g_len = 0;
        }
        return;
    }
    if (c == '\b' || c == 0x7F) {
        if (g_len > 0u) { g_len--; }
        return;
    }
    if ((unsigned char)c < 0x20u || (unsigned char)c > 0x7Eu) {
        g_len = 0;
        return;
    }
    if (g_len < (uint8_t)(LINE_MAX - 1)) {
        g_line[g_len++] = c;
    }
}

/* ============================ 1ms 任务 ============================ */

static void scan_bus(void)
{
    g_found = bee_scanDevices(g_ids, BEE_ID_MAX, SCAN_TIMEOUT_MS);
    g_state_t = millis();
    if (g_found > 0) {
        g_motor_id = g_ids[0];
        g_state = ST_READY;
        if (g_run) {
            (void)bee_setPowerOn(g_motor_id);
        }
    } else {
        g_state = ST_NO_MOTOR;
    }
    g_report = 1;
}

static void app_tick_1ms(void)
{
    int changed = 0;

    for (unsigned i = 0; i < 4u; i++) {
        uint8_t raw = (uint8_t)pin_read(&X_PINS[i]);
        if (raw != g_x[i].stable) {
            if (++g_x[i].cnt >= 5u) {
                g_x[i].stable = raw;
                g_x[i].cnt = 0;
                changed = 1;
            }
        } else {
            g_x[i].cnt = 0;
        }
    }

    int run = !pin_read(&PIN_SWITCH);
    if (run != g_run) {
        g_run = run;
        changed = 1;
        if (g_state == ST_READY) {
            if (!g_run) {
                (void)bee_setPowerOff(g_motor_id);   /* STOP：断使能，电机可自由转动 */
            } else {
                (void)bee_setPowerOn(g_motor_id);    /* RUN：只使能，不自动动作 */
            }
        }
    }

    if (g_mode == MODE_FLOW) {
        if (g_run && g_state == ST_READY) {
            if (++g_flow_tick >= FLOW_STEP_MS) {
                g_flow_tick = 0;
                g_flow_idx = (g_flow_idx + 1u) & 3u;
            }
        } else {
            g_flow_tick = 0;
            g_flow_idx = 0;
        }
    }

    for (unsigned i = 0; i < 4u; i++) {
        uint8_t want;
        if (g_state != ST_READY) {
            want = 0u;
        } else if (g_mode == MODE_FLOW) {
            want = (g_run && i == g_flow_idx) ? 1u : 0u;
        } else if (!g_run) {
            want = 0u;
        } else if (g_mode == MODE_AUTO) {
            want = g_x[i].stable;
        } else {
            want = g_cmd_y[i];
        }
        if (want != g_y[i]) {
            g_y[i] = want;
            pin_write(&Y_PINS[i], want);
        }
    }

    if (changed) {
        g_report = 1;
    }
}


/* ============================ main ============================ */

int main(void)
{
    clock_init();
    timebase_init(g_hclk);
    dwt_init();
    board_init();

    uart_init(USART1, g_pclk2, CONSOLE_BAUD);
    bee_init(g_pclk1, BEE_BAUD_DEFAULT);

    for (unsigned i = 0; i < 4u; i++) {
        g_x[i].stable = (uint8_t)pin_read(&X_PINS[i]);
        g_x[i].cnt = 0;
        g_y[i] = 0;
        g_cmd_y[i] = 0;
    }
    g_run = !pin_read(&PIN_SWITCH);

    uart_puts(USART1, "\r\nXY_Bot v" XY_FW_VERSION " (X=1, Y=0)\r\n");
    uart_puts(USART1, (g_hclk == 72000000u) ? "clock 72MHz\r\n" : "clock 8MHz fallback\r\n");

    scan_bus();                         /* 上电先扫一遍总线 */

    uart_puts(USART1, (g_found > 0) ? "motor found\r\n" : "no motor\r\n");

    /* 不在上电时自动回零：只有用户明确发 home 命令才回零 */
    (void)g_homed;

    uint32_t last_tick = 0;
    uint32_t last_beat = 0;

    for (;;) {
        uint32_t now = millis();

        if (now != last_tick) {
            last_tick = now;
            app_tick_1ms();
        }

        /* ---- 状态机 ---- */
        switch (g_state) {
        case ST_SCAN:
            scan_bus();
            break;
        case ST_NO_MOTOR:
            if ((uint32_t)(now - g_state_t) >= RESCAN_MS) {
                g_state = ST_SCAN;
            }
            break;
        case ST_READY:
            if ((uint32_t)(now - g_state_t) >= HEALTH_MS) {
                g_state_t = now;
                if (!bee_isOnline(g_motor_id, SCAN_TIMEOUT_MS)) {
                    g_state = ST_SCAN;
                    g_report = 1;
                }
            }
            break;
        }

        /* STOP -> RUN：重新使能两轴，否则驱动器还在断使能状态 */
        {
            static int last_run = 1;
            if (g_run && !last_run && g_state == ST_READY) {
                axes_enable();
            }
            last_run = g_run;
        }

        /* ---- 指示灯 ---- */
        if (g_state == ST_READY) {
            pin_write(&PIN_RUN_LED, ((now / 500u) & 1u) ? 1 : 0);
            pin_write(&PIN_ERR_LED, 1);
        } else {
            /* 没电机（含每次重扫期间）：运行灯灭、错误灯常亮，不再忽明忽暗 */
            pin_write(&PIN_RUN_LED, 1);
            pin_write(&PIN_ERR_LED, 0);
        }

        if (g_report || (uint32_t)(now - last_beat) >= 2000u) {
            g_report = 0;
            last_beat = now;
            reply_status();
        }

        char c;
        if (uart_getc(USART1, &c)) {
            feed(c);
        }
    }
}
