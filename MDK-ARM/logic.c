#include "main.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

#include "motor.h"
#include "timer.h"
#include "encoder.h"
#include "imu_bsp.h"
#include "IMU.h"
#include "common.h"
#include "vofa.h"
#include "logic.h"

extern float start;

static uint8_t test1_stopped;
static uint8_t test3_arc_seen;
static uint32_t test3_last_line_ms;

static int part = 0;
static int part3 = 0;
static uint8_t test4_laps;  /* 第四题已完成的圈数，按键重新选题时清零。 */

#define DIAGONAL_ENTRY_STOP_MS 80U      /* 丢线后等待车身停稳。 */
#define DIAGONAL_ENTRY_TURN_PWM 2000    /* 原地转向时两轮等速反转，可实车微调。 */
#define DIAGONAL_ENTRY_TURN_MS 1000U    /* 原地找线的最长时间。 */

enum {
    DIAGONAL_ENTRY_WAIT_LINE,
    DIAGONAL_ENTRY_CROSS_LINE,
    DIAGONAL_ENTRY_STOP,
    DIAGONAL_ENTRY_TURN,
    DIAGONAL_ENTRY_FAILED
};
static uint8_t diagonal_entry_phase;
static uint32_t diagonal_entry_started;

#define POINT_SIGNAL_MS 500U          /* 每次提示持续时间，单位：毫秒 */
#define POINT_SIGNAL_PORT GPIOD      /* 提示模块接在 PD12 */
#define POINT_SIGNAL_PIN GPIO_PIN_12

static uint8_t point_signal_active;   /* 1 表示正在提示，0 表示已经关闭 */
static uint32_t point_signal_started; /* 最近一次开始提示的时间 */

/* 确认到点后调用：记录当前时间，拉低 PD12 开始提示，然后立即返回。 */
static void PointSignal_Start(void)
{
    point_signal_started = HAL_GetTick();
    point_signal_active = 1U;
    HAL_GPIO_WritePin(POINT_SIGNAL_PORT, POINT_SIGNAL_PIN, GPIO_PIN_RESET);
}

/* 每次运行题目时先检查一次，停车后也要检查，才能按时关掉提示。 */
static void PointSignal_Update(void)
{
    static uint8_t initialized;

    if (!initialized) {
        /* 第一次运行时拉高 PD12，让提示保持关闭。 */
        initialized = 1U;
        HAL_GPIO_WritePin(POINT_SIGNAL_PORT, POINT_SIGNAL_PIN, GPIO_PIN_SET);
    }

    /* 亮满设定时间才拉高关掉；未到时间直接返回，不耽误循迹。 */
    if (point_signal_active &&
        (uint32_t)(HAL_GetTick() - point_signal_started) >= POINT_SIGNAL_MS) {
        HAL_GPIO_WritePin(POINT_SIGNAL_PORT, POINT_SIGNAL_PIN, GPIO_PIN_SET);
        point_signal_active = 0U;
    }
}

// HAL_GPIO_WritePin(GPIOD,GPIO_PIN_12,GPIO_PIN_RESET); 灯亮
// HAL_GPIO_WritePin(GPIOD,GPIO_PIN_12,GPIO_PIN_SET);   灯灭

#define FIND_LINE_SAMPLE_MS 5U       /* 灰度采样间隔 */
#define FIND_LINE_CONFIRM 3U        /* 连续看到黑线的确认次数 */
#define FIND_LINE_SWING_MS 300U     /* 单侧摆头的时间，实车可调 */
#define FIND_LINE_FAST_PWM 4000     /* 转弯时外侧轮的 PWM */
#define FIND_LINE_SLOW_PWM -1500      /* 转弯时内侧轮的 PWM，保持前进 */

enum { FIND_LINE_IDLE, FIND_LINE_WAIT, FIND_LINE_SCAN };
static uint8_t find_line_state;

/* 在同一个路段反复调用：0 正在等待或找线，1 找到，-1 超时未找到。
 * 第一次调用记录当前编码器位置，参数是之后要走的计数，不是累计总数。
 * 等待时不接管电机；找到或超时均先停车，由调用者决定下一步。 */
int FindBlackLineAfterCounts(uint32_t target_counts)
{
    static int32_t right_start, left_start;
    static uint32_t scan_started, last_sample;
    static uint8_t line_samples;
    uint32_t now = HAL_GetTick();
    uint32_t elapsed;

    if (find_line_state == FIND_LINE_IDLE) {
        right_start = Encoder_GetCount();
        left_start = Encoder2_GetCount();
        find_line_state = FIND_LINE_WAIT;
    }

    if (find_line_state == FIND_LINE_WAIT) {
        int64_t right = (int64_t)Encoder_GetCount() - right_start;
        int64_t left = (int64_t)Encoder2_GetCount() - left_start;
        /* 两轮正转计数方向可能相反，先各自取绝对值再求平均。 */
        if (right < 0) right = -right;
        if (left < 0) left = -left;
        if ((right + left) / 2 < (int64_t)target_counts) return 0;

        /* 模式 5 由主循环写 PWM，避免 TIM6 的直行控制覆盖摆头。 */
        aaa = 9;
        SET_Motor_PWM(0, 0);
        scan_started = now;
        last_sample = now - FIND_LINE_SAMPLE_MS;
        line_samples = 0U;
        find_line_state = FIND_LINE_SCAN;
    }

    if ((uint32_t)(now - last_sample) >= FIND_LINE_SAMPLE_MS) {
        last_sample = now;
        if (Gray_Read_Filter(4U)) {
            if (++line_samples >= FIND_LINE_CONFIRM) {
                aaa = 0;
                SET_Motor_PWM(0, 0);
                find_line_state = FIND_LINE_IDLE;
                return 1;
            }
        } else {
            line_samples = 0U;
        }
    }

    /* 先留出几次采样，已在线上就不摆头。随后左摆、右摆、再左摆。 */
    elapsed = (uint32_t)(now - scan_started);
    if (elapsed < FIND_LINE_CONFIRM * FIND_LINE_SAMPLE_MS) return 0;
    elapsed -= FIND_LINE_CONFIRM * FIND_LINE_SAMPLE_MS;
    if (elapsed >= 4U * FIND_LINE_SWING_MS) {
        aaa = 0;
        SET_Motor_PWM(0, 0);
        find_line_state = FIND_LINE_IDLE;
        return -1;
    }
    if (elapsed < FIND_LINE_SWING_MS || elapsed >= 3U * FIND_LINE_SWING_MS) {
        SET_Motor_PWM(FIND_LINE_SLOW_PWM, FIND_LINE_FAST_PWM);
    } else {
        SET_Motor_PWM(FIND_LINE_FAST_PWM, FIND_LINE_SLOW_PWM);
    }
    return 0;
}

void all_init(void)
{
    /* 按键确认发车时，用车头当前方向作为本次赛道零度。 */
    start = angle[0];
    Encoder_Reset();
    Encoder2_Reset();
    Motor_ResetRunState();
    test1_stopped = 0U;
    test3_arc_seen = 0U;
    test3_last_line_ms = 0U;
    point_signal_active = 0U;
    HAL_GPIO_WritePin(POINT_SIGNAL_PORT, POINT_SIGNAL_PIN, GPIO_PIN_SET);
	part = 0;
    part3 = 0;
    test4_laps = 0U;
    diagonal_entry_phase = DIAGONAL_ENTRY_WAIT_LINE;
    find_line_state = FIND_LINE_IDLE;  /* 按键重新选题时取消上一次找线。 */
}



/**********题1******/
void Test1(void)
	{


    PointSignal_Update();
    if (test1_stopped) return;             /* 停住后彻底不管 aaa */

    if (Gray_Read_Filter(4U))
    {
        test1_stopped = 1;
        aaa = 0; /* 1 → 0，只变这一次 */
											/* 立刻刹，不等中断 */
        PointSignal_Start();  /* 第一题：到 B 点停车时提示。 */
			
    }
    else
    {
        aaa = 1;                     /* 一直是 1，值不变，中断什么时刻读都一样 */
    }
	}	
		///// aaa = 0 -> 停车   1 -> 直线    2 -> 180   3 ->  45  4 -> 135
void Test2(void)
{
    enum { TEST2_FIND_FAILED = 5, TEST2_FIND_B, TEST2_FIND_D };
    /* 填入 AB、CD 各自的实测计数；为 0 时先看到黑线再确认。 */
    const uint32_t ab_find_counts = 0U;
    const uint32_t cd_find_counts = 0U;
	static uint8_t arc_seen = 0;
	static uint32_t last_line_ms = 0;
	


    PointSignal_Update();
	
	switch(part)
	{
    case 0:
    case 2:
    case TEST2_FIND_B:
    case TEST2_FIND_D: {
        const uint8_t toward_b = (part == 0 || part == TEST2_FIND_B);
        const uint32_t counts = toward_b ? ab_find_counts : cd_find_counts;
        int result;

        if (part == 0 || part == 2) {
            /* 计数未到时保持原直行模式，摆头时由找线函数接管电机。 */
            if (find_line_state != FIND_LINE_SCAN) aaa = toward_b ? 1 : 2;
            if (counts == 0U) {
                if (!Gray_Read_Filter(4U)) break;
                part = toward_b ? TEST2_FIND_B : TEST2_FIND_D;
            }
        }
        result = FindBlackLineAfterCounts(counts);
        if (result == 0) break;
        if (result < 0) {
            part = TEST2_FIND_FAILED;  /* 找线超时已停车，不进入圆弧。 */
            break;
        }
        /* 确认黑线后再提示并开始循迹。 */
        arc_seen = 1U;
        last_line_ms = HAL_GetTick();
        aaa = 9;
        part = toward_b ? 1 : 3;
        PointSignal_Start();
        xunji_1(2000, 2000);
        break;
    }
		
	case 1: {  // B->C 循迹
		
    uint32_t now = HAL_GetTick();
    uint8_t on_line = Gray_Read_Filter(4U);

    if (on_line) {
        arc_seen = 1;
        last_line_ms = now;
    } else if (arc_seen && (uint32_t)(now - last_line_ms) >= 30U) {
        aaa = 2;
        part = 2;
        PointSignal_Start();  /* 第二题：确认出弧到 C 点后提示。 */
        break;
    }

    xunji_1(2000, 2000);
    break;
}
 
		
		
		case 3: {  // B->C 循迹
    uint32_t now = HAL_GetTick();
    uint8_t on_line = Gray_Read_Filter(4U);

    if (on_line) 
			{
        arc_seen = 1;
        last_line_ms = now;
			} 
		else if (arc_seen && (uint32_t)(now - last_line_ms) >= 30U) 
			{
        aaa = 0;
        part = 4;
        PointSignal_Start();  /* 第二题：回到 A 点停车时提示。 */
        break;
			}

    xunji_1(2000, 2000);
    break;
}
//		case 3:   //D->A  环

//			aaa = 0;
//		xunji_1(2000,2000);
//		if (Out_1 == 1 && Out_2 == 1 && Out_3 == 1 && Out_4 == 1 &&
//       Out_5 == 1 && Out_6 == 1 && Out_7 == 1 && Out_8 == 1){ aaa = 0;}
//			 
//		break;
		
	}
	
}	

/* 第三、第四题共用的单圈路线。参数仅影响 B 到 D 的直行模式。 */
static int RunDiagonalLap(int bd_mode)
{
    uint32_t now = HAL_GetTick();
    uint8_t on_line;
    uint8_t toward_c;

    PointSignal_Update();
    switch (part3) {
    case 0:  /* A 到 C */
    case 2:  /* B 到 D */
        toward_c = (part3 == 0);
        on_line = Gray_Read_Filter(4U);
        switch (diagonal_entry_phase) {
        case DIAGONAL_ENTRY_WAIT_LINE:
        case DIAGONAL_ENTRY_CROSS_LINE:
            /* 首次见线不转弯，保持原速直行到离开黑线。 */
            aaa = toward_c ? 3 : bd_mode;
            if (on_line) {
                diagonal_entry_phase = DIAGONAL_ENTRY_CROSS_LINE;
            } else if (diagonal_entry_phase == DIAGONAL_ENTRY_CROSS_LINE) {
                aaa = 0;
                SET_Motor_PWM(0, 0);
                diagonal_entry_started = now;
                diagonal_entry_phase = DIAGONAL_ENTRY_STOP;
            }
            break;

        case DIAGONAL_ENTRY_STOP:
            if ((uint32_t)(now - diagonal_entry_started) < DIAGONAL_ENTRY_STOP_MS) break;
            /* 按实车验证的电机方向，C 左转，D 右转。 */
            aaa = 9;
            SET_Motor_PWM(toward_c ? DIAGONAL_ENTRY_TURN_PWM : -DIAGONAL_ENTRY_TURN_PWM,
                          toward_c ? -DIAGONAL_ENTRY_TURN_PWM : DIAGONAL_ENTRY_TURN_PWM);
            diagonal_entry_started = now;
            diagonal_entry_phase = DIAGONAL_ENTRY_TURN;
            break;

        case DIAGONAL_ENTRY_TURN:
            if (on_line) {
                /* 重新扫到线后接管电机，也以本次见线作为出弧计时起点。 */
                part3 = toward_c ? 1 : 3;
                diagonal_entry_phase = DIAGONAL_ENTRY_WAIT_LINE;
                test3_arc_seen = 1U;
                test3_last_line_ms = now;
                PointSignal_Start();
                xunji_1(2500, 2500);
            } else if ((uint32_t)(now - diagonal_entry_started) >= DIAGONAL_ENTRY_TURN_MS) {
                aaa = 0;
                SET_Motor_PWM(0, 0);
                diagonal_entry_phase = DIAGONAL_ENTRY_FAILED;
            }
            break;

        default: break;  /* 找线失败时保持停车，按键重新发车后清除。 */
        }
        break;

    case 1:  /* C 到 B */
    case 3:  /* D 到 A */
        on_line = Gray_Read_Filter(4U);
        if (on_line) {
            test3_arc_seen = 1U;
            test3_last_line_ms = now;
        } else if (test3_arc_seen && (uint32_t)(now - test3_last_line_ms) >= 30U) {
            /* 到 B 时直接使用本圈的 B 到 D 航向。 */
            aaa = (part3 == 1) ? bd_mode : 0;
            part3 = (part3 == 1) ? 2 : 4;
            test3_arc_seen = 0U;
            PointSignal_Start();
            break;
        }
        xunji_1(2500, 2500);
        break;

    default: break;
    }
    return part3;
}

int Test3(void)
{
    return RunDiagonalLap(4);
}

int i = 0;

void Test4(void)
{
    if (test4_laps >= 4U) {
        PointSignal_Update();
        aaa = 0;
        return;
    }

    /* 四圈沿用对应的 B 到 D 航向模式 4、5、6、7。 */
    if (RunDiagonalLap(4 + test4_laps) != 4) return;

    if (++test4_laps < 4U) {
        part3 = 0;
        aaa = 3;
    }

//    enum { AC = 10, CB, BD, DA, DONE, FAULT };
//    /* Set both to the measured absolute counts for a forward 1 m roll. */
//     float error;
//		static uint8_t laps;
//		float right_counts_per_m = 0.0f;
//    float left_counts_per_m = 0.0f;
//    const uint8_t distance_enabled = right_counts_per_m > 0.0f &&
//                                     left_counts_per_m > 0.0f;
//    static uint8_t  armed, last_black;
//    static uint32_t segment_since, sample_at, color_since;
//    static int32_t right_origin, left_origin;
//    extern float start;
//    uint32_t now = HAL_GetTick();
//    uint8_t black, on_arc, near_exit;
//    float cm = 0.0f;
//    
//    int pwm;

//    /* Key_Poll calls all_init(), which puts part back at zero. */
//    if (part == 0) {
//        laps = 0;
//        part = AC;
//        armed = 0;
//        segment_since = color_since = now;
//        sample_at = now - 10U;
//        last_black = Gray_Read_Filter(4U);
//        right_origin = Encoder_GetCount();
//        left_origin = Encoder2_GetCount();
//    }
//    if (part == DONE || part == FAULT) return;
//    if ((uint32_t)(now - sample_at) < 10U) return;
//    sample_at = now;

//    black = Gray_Read_Filter(4U);
//    if (black != last_black) {
//        last_black = black;
//        color_since = now;
//    }
//    on_arc = (part == CB || part == DA);
//    if (distance_enabled) {
//        float right = (float)((int64_t)Encoder_GetCount() - right_origin);
//        float left = (float)((int64_t)Encoder2_GetCount() - left_origin);
//        if (right < 0.0f) right = -right;
//        if (left < 0.0f) left = -left;
//        cm = 50.0f * (right / right_counts_per_m + left / left_counts_per_m);
//    }
//    if ((uint32_t)(now - segment_since) >= 15000U ||
//        (distance_enabled && cm > (on_arc ? 150.0f : 155.0f))) {
//        goto fault;
//    }

//    if (!on_arc) {
//        /* Ignore the departure endpoint until the sensors see clear floor. */
//        if (!black && (uint32_t)(now - color_since) >= 30U) armed = 1;
//        if (armed && black && (uint32_t)(now - color_since) >= 20U &&
//            (!distance_enabled || cm >= 100.0f)) {
//            part = (part == AC) ? CB : DA;
//            aaa = 9;
//            xunji_1(2000, 2000);
//            goto next_segment;
//        }
//        aaa = (part == AC) ? 3 : 4;
//        return;
//    }

//    /* The tangent toward the infield is west at B and east at A. */
//    error = angle[0] - start - ((part == CB) ? 180.0f : 0.0f);
//    while (error > 180.0f) error -= 360.0f;
//    while (error < -180.0f) error += 360.0f;
//    near_exit = (error >= -30.0f && error <= 30.0f) &&
//                (!distance_enabled || cm >= 100.0f);
//    if (!black) {
//        if (near_exit && (uint32_t)(now - color_since) >= 30U) {
//            if (part == DA) {
//                if (++laps == 4U) {
//                    part = DONE;
//                    aaa = 0;
//                    return;
//                }
//                part = AC;
//                aaa = 3;
//            } else {
//                part = BD;
//                aaa = 4;
//            }
//            goto next_segment;
//        }
//        if ((uint32_t)(now - color_since) >= 150U) goto fault;
//    }
//    pwm = (part == DA && laps == 3U && near_exit) ? 1250 : 1500;
//    xunji_1(pwm, pwm);
//    return;

//next_segment:
//    segment_since = color_since = now;
//    right_origin = Encoder_GetCount();
//    left_origin = Encoder2_GetCount();
//    armed = 0;
//    return;

//fault:
//    part = FAULT;
//    aaa = 0;












}





