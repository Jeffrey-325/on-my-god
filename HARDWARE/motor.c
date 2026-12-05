#include "main.h"
#include "delay.h"
#include "tim.h"
#include "gpio.h"
#include "pid.h"
#include "motor.h"
#include "ALLNeed.h"

extern float start;
float speed_now_zuo = 0, speed_now_you = 0;   /* 实际速度，TIM6 中断每 10ms 更新 */
float speed_set_zuo = 0, speed_set_you = 0;   /* 目标速度，主循环随时改 */

float encoder_now_zuo = 0, encoder_now_you = 0;   



void SET_Motor_PWM(int zuo,int you)
{
	
//    HAL_TIM_Encoder_Start(&Encoder_zuo, TIM_CHANNEL_ALL); // ???????????????
//    HAL_TIM_Encoder_Start(&Encoder_you, TIM_CHANNEL_ALL); // ???????????????
//    __HAL_TIM_ENABLE_IT(&Encoder_zuo, TIM_IT_UPDATE);        // ????????????????????ж?,?????????
//    __HAL_TIM_ENABLE_IT(&Encoder_you, TIM_IT_UPDATE);        // ????????????????????ж?,?????????
//    
//    __HAL_TIM_SetCounter(&Encoder_zuo, 0);                // ???????????????
//    __HAL_TIM_SetCounter(&Encoder_you, 0);                // ???????????????    


	
		if (zuo >= 0)							
	{
    HAL_GPIO_WritePin(zuo_IN1_GPIO_Port, zuo_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(zuo_IN2_GPIO_Port, zuo_IN2_Pin, GPIO_PIN_RESET);
	}
	else								
	{
    HAL_GPIO_WritePin(zuo_IN1_GPIO_Port,zuo_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(zuo_IN2_GPIO_Port,zuo_IN2_Pin, GPIO_PIN_SET);
		zuo = -zuo;			
	}
	__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_1, zuo);
//	htim3.Instance ->CCR1 =zuo;
    
	
		if (you >= 0)							
	{
    HAL_GPIO_WritePin(you_IN1_GPIO_Port, you_IN1_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(you_IN2_GPIO_Port, you_IN2_Pin, GPIO_PIN_RESET);
	}
	else								
	{
    HAL_GPIO_WritePin(you_IN1_GPIO_Port,you_IN1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(you_IN2_GPIO_Port,you_IN2_Pin, GPIO_PIN_SET);
		you = -you;			
	}
//	htim3.Instance ->CCR2 =you;
		__HAL_TIM_SetCompare(&htim1, TIM_CHANNEL_2, you);
}


int zuo_bianma = 0,you_bianma = 0;

//int Read_Encoder_ZUO(void)
//{
//    int Encoder_TIM;
//    Encoder_TIM = TIM_Encoder_Zuo->CNT;     // 读取计数
//    if(Encoder_TIM > 0xefff)                // 转化计数值为有方向的值，大于0正转，小于0反转。
//      Encoder_TIM = Encoder_TIM - 0xffff;   // TIM4->CNT范围为0-0xffff，初值为0。
//    zuo_bianma+=Encoder_TIM;                   // 左轮总编码数
//    TIM_Encoder_Zuo->CNT = 0;               // 读取完后计数清零
//    return Encoder_TIM;                     // 返回值
//}

//int Read_Encoder_YOU(void)
//{
//    int Encoder_TIM;
//    Encoder_TIM = TIM_Encoder_You->CNT;     // 读取计数
//    if(Encoder_TIM > 0xefff)                // 转化计数值为有方向的值，大于0正转，小于0反转。
//      Encoder_TIM = Encoder_TIM - 0xffff;   // TIM4->CNT范围为0-0xffff，初值为0。
//    you_bianma+=Encoder_TIM;                   // 右轮总编码数
//    TIM_Encoder_You->CNT = 0;               // 读取完后计数清零
//    return Encoder_TIM;                     // 返回值
//}

/*位置环*/

static int8_t last_direction;
static uint32_t last_call_ms, last_line_ms;
static uint8_t gray_value, gray_pending_count;

/* 发车前清除上一趟的循迹、灰度滤波和 PID 历史，保留整定参数。 */
static void Motor_ClearPidHistory(PID_LocTypeDef *pid)
{
    pid->ek = 0.0f;
    pid->ek1 = 0.0f;
    pid->last_err_diff = 0.0f;
    pid->location_sum = 0.0f;
    pid->out = 0.0f;
}

void Motor_ResetRunState(void)
{
    last_direction = 0;
    last_call_ms = HAL_GetTick();
    last_line_ms = last_call_ms;
    gray_value = 0U;
    gray_pending_count = 0U;
    Motor_ClearPidHistory(&Gray_PID);
    Motor_ClearPidHistory(&BMI_PID);
}

void xunji_1(int zuo_basic,int you_basic)
{
    static const int8_t weights[] = {9, 8, 3, 1, -1, -3, -8, -9};
    const uint8_t sensors[] = {Out_1, Out_2, Out_3, Out_4,
                               Out_5, Out_6, Out_7, Out_8};
    const uint32_t now = HAL_GetTick();
    int white_sum = 0;
    unsigned int white_count = 0;
    unsigned int i;
    float out;

    /* 离开循迹一段时间后，不沿用上一段圆弧的找线方向。 */
    if ((uint32_t)(now - last_call_ms) >= 100U) last_direction = 0;
    last_call_ms = now;

    /* 保留原循迹权值；低电平是黑线，八路全为高电平才算丢线。 */
    for (i = 0; i < 8U; ++i) {
        if (sensors[i] == GPIO_PIN_SET) {
            white_sum += weights[i];
            ++white_count;
        }
    }

    if (white_count < 8U) {
        last_line_ms = now;
        /* 居中或两侧对称时没有新方向，保留最近一次明确的转向。 */
        if (white_sum > 0) last_direction = -1;
        if (white_sum < 0) last_direction = 1;
        out = white_count ? (float)white_sum / white_count : 0.0f;
        PID_location(0, out, &Gray_PID);
        SET_Motor_PWM(zuo_basic + Gray_PID.out, you_basic - Gray_PID.out);
        return;
    }

    /* 丢线后延续最后一次转向：两轮都前进，内轮比外轮慢。 */
    if (last_direction != 0 && (uint32_t)(now - last_line_ms) >= 150U) {
        SET_Motor_PWM(0, 0);
    } else if (last_direction > 0) {
        SET_Motor_PWM(zuo_basic / 2, you_basic / 4);
    } else if (last_direction < 0) {
        SET_Motor_PWM(zuo_basic / 4, you_basic / 2);
    } else {
        SET_Motor_PWM(zuo_basic, you_basic);
    }
}


/* 每次调用采样一次，新状态连续出现 sample_count 次才更新输出。 */
uint8_t Gray_Read_Filter(uint8_t sample_count)
{
    uint8_t now = (Out_1 == 0 || Out_2 == 0 || Out_3 == 0 || Out_4 == 0 ||
                   Out_5 == 0 || Out_6 == 0 || Out_7 == 0 || Out_8 == 0) ? 1 : 0;

    /* 传 0 按 1 次处理；读回旧状态就清零，避免把断续采样累加。 */
    if (sample_count == 0U) sample_count = 1U;
    if (now == gray_value) {
        gray_pending_count = 0U;
    } else if (++gray_pending_count >= sample_count) {
        gray_value = now;
        gray_pending_count = 0U;
    }

    return gray_value;
}

/*速度环*/

void Speed_Control(float target_zuo, float target_you)
{
    int pwm_zuo = (int)PID_increment(target_zuo, speed_now_zuo, &zuo_motor);
    int pwm_you = (int)PID_increment(target_you, speed_now_you, &you_motor);

    SET_Motor_PWM(pwm_zuo, pwm_you);
}
	

/*角度环*/
void Angle_Control(float set_angle,int zuo_basic,int you_basic)
{
//    PID_location(set_angle,angle[0]-start,&BMI_PID);
//    SET_Motor_PWM(zuo_basic - BMI_PID.out,you_basic + BMI_PID.out);     

///* Keep the heading error continuous across the yaw sensor's 0/360 cut. */
	float error = set_angle - (angle[0] - start);
	while (error > 180.0f) error -= 360.0f;
	while (error <= -180.0f) error += 360.0f;
	PID_location(error, 0.0f, &BMI_PID);	
	SET_Motor_PWM(zuo_basic - BMI_PID.out,you_basic + BMI_PID.out); 
	
}


//void xunji_3(float set_angle,int zuo_basic,int you_basic)
//{
//	PID_location(set_angle,angle[0]-start+180,&BMI_PID);
//	SET_Motor_PWM(zuo_basic + BMI_PID.out,you_basic - BMI_PID.out);	     
//}



//void bai(void)
//{
//	SET_Motor_PWM(2000,0);
//	delay_ms(50);
//	SET_Motor_PWM(0,2000);
//	delay_ms(50);
//}





