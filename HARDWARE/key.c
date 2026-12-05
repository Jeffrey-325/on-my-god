#include "key.h"
#include "logic.h"
#include "motor.h"
#include "ALLNeed.h"

#define KEY_DEBOUNCE_MS 20U
#define KEY_DOUBLE_CLICK_MS 300U
#define KEY_START_SETTLE_MS 150U  /* 确认选题后，留出停车和稳定航向的时间。 */

/* 切换题目前重置路线状态。 */
extern void all_init(void);

typedef struct {
    uint8_t sampled;
    uint8_t stable;
    uint32_t changed_at;
} KeyState;

static KeyState keys[3];
static uint8_t active_task;
static uint8_t pending_task;
static uint32_t task_selected_at;

static uint8_t Key_Pressed(KeyState *state, uint8_t pressed, uint32_t now)
{
    if (pressed != state->sampled) {
        state->sampled = pressed;
        state->changed_at = now;
    } else if (pressed != state->stable &&
               (uint32_t)(now - state->changed_at) >= KEY_DEBOUNCE_MS) {
        state->stable = pressed;
        return pressed;
    }

    return 0U;
}

void Key_Poll(void)
{
    static uint8_t pd10_pending;
    static uint32_t pd10_first_press;
    uint32_t now = HAL_GetTick();
    const uint8_t pressed[] = {key1, key2, key3};
    uint8_t selected = 0U;
    uint8_t i;

    for (i = 0U; i < sizeof(keys) / sizeof(keys[0]); ++i) {
        if (Key_Pressed(&keys[i], pressed[i], now) && selected == 0U) {
            selected = i + 1U;
        }
    }

    /* PD10 等双击窗口结束再执行单击，等待期间不阻塞主循环。 */
    if (selected == 2U) {
        if (pd10_pending && (uint32_t)(now - pd10_first_press) < KEY_DOUBLE_CLICK_MS) {
            pd10_pending = 0U;
            selected = 4U;
        } else {
            pd10_pending = 1U;
            pd10_first_press = now;
            selected = 0U;
        }
    } else if (selected != 0U) {
        /* 另一按键已选题，取消尚未确认的单击。 */
        pd10_pending = 0U;
    } else if (pd10_pending && (uint32_t)(now - pd10_first_press) >= KEY_DOUBLE_CLICK_MS) {
        pd10_pending = 0U;
        selected = 2U;
    }

    if (selected != 0U) {
        aaa = 0;
        SET_Motor_PWM(0, 0);
        active_task = 0U;
        pending_task = selected;
        task_selected_at = now;
    }

    /* 旧题立即退出，停稳后再清状态并启动新一趟。 */
    if (pending_task != 0U && !pd10_pending &&
        (uint32_t)(now - task_selected_at) >= KEY_START_SETTLE_MS) {
        all_init();
        active_task = pending_task;
        pending_task = 0U;
    }

    switch (active_task) {
    case 1U: Test2(); break;  /* PD9 单击 */
    case 2U: Test1(); break;  /* PD10 单击 */
    case 3U: Test3(); break;  /* PD11 单击 */
    case 4U: Test4(); break;  /* PD10 双击 */
    default: break;
    }
}
