#include "main.h"

#include "tim.h"
#include "gpio.h"
#include "fun.h"
#include "lcd_spi_154.h"
#include "stdio.h"
#include "usart.h"
#include "rescue_protocol.h"
#define PID_SCALE  0.01f  //PID系数

uint8_t Stop_FLAG;
int16_t count[4];
//////PID参数
//int16_t ax_motor_kp=30;  
//int16_t ax_motor_ki=0;    
//int16_t ax_motor_kd=0;
////PID参数
int16_t set_speed=80;
//int16_t speed[4];

//char str[20];
//uint32_t encoder=0;

float RealSpeed[4];
float Err[4],LastErr[4],LastLastErr[4],err_difference[4];
float pwm_CCR[4],Add_CCR[4];                                //pwm下的PWM比较值，add下的PWM占空比增加值
//float P=0.7,I=0.05,D=0.05;                         //比例系数，积分系数，微分系数
uint16_t time_count=0;
//uint16_t count=0;
//int32_t Encoder_speed[4];
//int16_t encoder[4];



//外部函数 extern说明的函数在其他文件定义
//extern int   Encoder, CurrentPosition; //当前速度，当前位置
//extern int   TargetVelocity, TargetCircle, CurrentPosition, Encoder,PWM; //目标速度，目标圈，当前位置，编码器，PWM控制值
//extern float Velcity_Kp,  Velcity_Ki,  Velcity_Kd; //速度PID参数
//extern float Position_Kp, Position_Ki, Position_Kd; //位置PID参数
//extern int   MortorRun;  //电机运行标志位


void car_go()
{
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_1,76);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_2,76);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_3,76);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_4,76);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_8,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_10,GPIO_PIN_SET);

	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_2,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3,GPIO_PIN_RESET);

	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_5,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_6,GPIO_PIN_RESET);

	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_2,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_4,GPIO_PIN_SET);

	state=0;

	Stop_FLAG=1;
}


void car_go_slow()
{
	 __HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_1,20);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_2,20);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_3,20);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_4,20);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_8,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_10,GPIO_PIN_SET);

	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_2,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3,GPIO_PIN_RESET);

	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_5,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_6,GPIO_PIN_RESET);

	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_2,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_4,GPIO_PIN_SET);

	state=0;

	Stop_FLAG=1;
}

void car_go_slow_front_only()
{
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_1,12);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_2,12);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_3,12);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_4,12);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_8,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_10,GPIO_PIN_SET);

	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_2,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3,GPIO_PIN_RESET);

	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_5,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_6,GPIO_PIN_RESET);

	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_2,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_4,GPIO_PIN_SET);

	state=0;

	Stop_FLAG=1;
}

void back()
{
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_1,74);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_2,74);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_3,74);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_4,74);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_8,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_10,GPIO_PIN_RESET);

	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_2,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3,GPIO_PIN_SET);

	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_5,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_6,GPIO_PIN_SET);

	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_2,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_4,GPIO_PIN_RESET);

	state=0;
	Stop_FLAG=1;
}

void Turn_left()
{

	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_1,42);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_2,42);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_3,42);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_4,42);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_8,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_10,GPIO_PIN_RESET);

	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_2,GPIO_PIN_RESET);

	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_5,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_6,GPIO_PIN_RESET);

	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_2,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_4,GPIO_PIN_SET);

	state=0;
	Stop_FLAG=2;
}


void Turn_right()
{

	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_1,42);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_2,42);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_3,42);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_4,42);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_8,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_10,GPIO_PIN_SET);

	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_2,GPIO_PIN_SET);

	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_5,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_6,GPIO_PIN_SET);

	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_2,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_4,GPIO_PIN_RESET);

	state=0;
	Stop_FLAG=2;
}

void Turn_left_slow()
{

	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_1,12);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_2,12);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_3,12);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_4,12);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_8,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_10,GPIO_PIN_RESET);

	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_2,GPIO_PIN_RESET);

	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_5,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_6,GPIO_PIN_RESET);

	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_2,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_4,GPIO_PIN_SET);

	state=0;
	Stop_FLAG=2;
}

void Turn_right_slow()
{

	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_1,12);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_2,12);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_3,12);
	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_4,12);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_8,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_10,GPIO_PIN_SET);

	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_2,GPIO_PIN_SET);

	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_5,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_6,GPIO_PIN_SET);

	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_2,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_4,GPIO_PIN_RESET);

	state=0;
	Stop_FLAG=2;
}

void stop(void)
{
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_8,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_10,GPIO_PIN_RESET);
	
	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_3,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOC,GPIO_PIN_2,GPIO_PIN_RESET);
	
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_5,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_6,GPIO_PIN_RESET);
	
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_2,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOF,GPIO_PIN_4,GPIO_PIN_RESET);
	
	state=0;
	Stop_FLAG=0;

}

//int16_t PID_MotorVelocityPidCtl(int16_t spd_target, int16_t spd_current)
//{
//	static int16_t motor_pwm_out;
//	static int32_t bias,bias_last,bias_integral = 0;
//	
//	bias = spd_target - spd_current;
//	
//	bias_integral += bias;
//	
//	motor_pwm_out += ax_motor_kp*bias*PID_SCALE + ax_motor_kd*(bias-bias_last)*PID_SCALE + ax_motor_ki*bias_integral*PID_SCALE;
//	
//	bias_last = bias;	
//	
//	return motor_pwm_out;
//}	


//void PID_SpeedControl(void)
//{
//	count[0]=__HAL_TIM_GetCounter(&htim1);
//	__HAL_TIM_SetCounter(&htim1,0);
//	count[1]=__HAL_TIM_GetCounter(&htim3);
//	__HAL_TIM_SetCounter(&htim3,0);
//	count[2]=__HAL_TIM_GetCounter(&htim4);
//	__HAL_TIM_SetCounter(&htim4,0);
//	count[3]=__HAL_TIM_GetCounter(&htim8);
//	__HAL_TIM_SetCounter(&htim8,0);
//	for(int i=0;i<4;i++)
//	{
//	if(count[i]<0)
//		count[i]=-count[i];
//	}

//////	LCD_DisplayNumber(80,10,count[0]/3,5);
//////	LCD_DisplayNumber(80,30,count[1]/3,5);
//////	LCD_DisplayNumber(80,60,count[2]/3,5);
//////	LCD_DisplayNumber(80,90,count[3]/3,5);
//////	if(Stop_FLAG==1)
//////	{
//	for(int j=0;j<4;j++)
//	{
//	speed[j]=PID_MotorVelocityPidCtl(set_speed,count[j]*2);
//		
//		if(speed[j]>80)
//			speed[j]=80;
//			if(speed[j]<-80)
//			speed[j]=80;
//			printf("{B%d:%d}$",speed[0],count[0]*2);
//	}
//	sprintf(str,"spe:%d\r\nPWM:%d\r\n",count[0],speed[0]);
//	HAL_UART_Transmit_IT(&huart1,(uint8_t*)str,sizeof(str));
//	//sprintf(str,"speed:%d\r\nPWM:%d\r\n",count[1],speed[1]);
//	//HAL_UART_Transmit_IT(&huart1,(uint8_t*)str,sizeof(str));
//	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_1,speed[0]);
//	//__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_2,speed[1]);
//	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_3,speed[2]);
//	__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_4,speed[3]);
//	//}
//}


//void PID_SpeedControl(void)
//{
//	
//		count[0]=(short)__HAL_TIM_GetCounter(&htim1);
//		__HAL_TIM_SetCounter(&htim1,0);

//	if(count[0]<0)
//		count[0]=-count[0];

//	RealSpeed[0] = count[0]*0.7;

//	Err[0]=set_speed-RealSpeed[0];
//	
//	if(Err[0]>100){
//		Err[0]=100;
//	}
//	 Add_CCR[0] = P*(Err[0]-LastErr[0])+I*(Err[0])+D*(Err[0]+LastLastErr[0]-2*LastErr[0]);   //PWM占空比增加的差值=比例项+微分项+积分项
//	if(Add_CCR[0]<-1||Add_CCR[0]>1)                                                //无法对微小变化做出响应，降低速度
//	{
//	 pwm_CCR[0]+=Add_CCR[0];                                                      
//	}
//	 
//	  if(pwm_CCR[0]>999)
//        pwm_CCR[0]=999;
//    if(pwm_CCR[0]<0)
//        pwm_CCR[0]=0;
//    LastLastErr[0]=LastErr[0];                       										 //保存上一次的比较值，上一次
//    LastErr[0]=Err[0];
//	
//
//				printf("{B%f:%d:%d}$",pwm_CCR[0],count[0],set_speed);
//
//		__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_1,pwm_CCR[0]);
//	
//}
void PID_SpeedControl(void)
{
	
		count[0]=(short)__HAL_TIM_GetCounter(&htim1);
		__HAL_TIM_SetCounter(&htim1,0);
	count[1]=(short)__HAL_TIM_GetCounter(&htim3);
	__HAL_TIM_SetCounter(&htim3,0);
	count[2]=(short)__HAL_TIM_GetCounter(&htim4);
	__HAL_TIM_SetCounter(&htim4,0);
	count[3]=(short)__HAL_TIM_GetCounter(&htim8);
	__HAL_TIM_SetCounter(&htim8,0);
	for(int i=0;i<4;i++)
	{
	if(count[i]<0)
		count[i]=-count[i];

	RealSpeed[i] = count[i];

	Err[i]=90-RealSpeed[i];
	
	if(Err[i]>100){
		Err[i]=100;
	}

	 Add_CCR[i] = P*(Err[i]-LastErr[i])+I*(Err[i])+D*(Err[i]+LastLastErr[i]-2*LastErr[i]);   //PWM占空比增加的差值=比例项+微分项+积分项
	if(Add_CCR[i]<-1||Add_CCR[i]>1)                                                //无法对微小变化做出响应，降低速度
	{
	 pwm_CCR[i]+=Add_CCR[i];                                                      
	}
	 
	  if(pwm_CCR[i]>80)
        pwm_CCR[i]=80;
    if(pwm_CCR[i]<0)
        pwm_CCR[i]=0;
    LastLastErr[i]=LastErr[i];                       										 //保存上一次的比较值，上一次
    LastErr[i]=Err[i];
	
}
	//	printf("{B%f:%d:%d}$",pwm_CCR[0],count[0],set_speed);
__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_1,pwm_CCR[0]);
__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_2,pwm_CCR[1]);
__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_3,pwm_CCR[2]);
__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_4,pwm_CCR[3]);
	
}
void PID_SpeedContro2(void)
{
	
	
		count[0]=(short)__HAL_TIM_GetCounter(&htim1);
		__HAL_TIM_SetCounter(&htim1,0);
	count[1]=(short)__HAL_TIM_GetCounter(&htim3);
	__HAL_TIM_SetCounter(&htim3,0);
	count[2]=(short)__HAL_TIM_GetCounter(&htim4);
	__HAL_TIM_SetCounter(&htim4,0);
	count[3]=(short)__HAL_TIM_GetCounter(&htim8);
	__HAL_TIM_SetCounter(&htim8,0);
	for(int i=0;i<4;i++)
	{
	if(count[i]<0)
		count[i]=-count[i];

	RealSpeed[i] = count[i];

	Err[i]=40-RealSpeed[i];
	
	if(Err[i]>100){
		Err[i]=100;
	}

	 Add_CCR[i] = P*(Err[i]-LastErr[i])+I*(Err[i])+D*(Err[i]+LastLastErr[i]-2*LastErr[i]);   //PWM占空比增加的差值=比例项+微分项+积分项
	if(Add_CCR[i]<-1||Add_CCR[i]>1)                                                //无法对微小变化做出响应，降低速度
	{
	 pwm_CCR[i]+=Add_CCR[i];                                                      
	}
	 
	  if(pwm_CCR[i]>80)
        pwm_CCR[i]=80;
    if(pwm_CCR[i]<0)
        pwm_CCR[i]=0;
    LastLastErr[i]=LastErr[i];                       										 //保存上一次的比较值，上一次
    LastErr[i]=Err[i];
	
}
	//	printf("{B%f:%d:%d}$",pwm_CCR[0],count[0],set_speed);
__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_1,pwm_CCR[0]);
__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_2,pwm_CCR[1]);
__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_3,pwm_CCR[2]);
__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_4,pwm_CCR[3]);
	
}

void PID_SpeedContro3(void)
{
	
	
	count[2]=(short)__HAL_TIM_GetCounter(&htim4);
	__HAL_TIM_SetCounter(&htim4,0);
	
	
	if(count[2]<0)
		count[2]=-count[2];

	RealSpeed[2] = count[2]*0.7;

	Err[2]=set_speed-RealSpeed[2];
	if(Err[2]>122){
		Err[2]=100;
	}
	 Add_CCR[2] = P*(Err[2]-LastErr[2])+I*(Err[2])+D*(Err[2]+LastLastErr[2]-2*LastErr[2]);   //PWM占空比增加的差值=比例项+微分项+积分项
	if(Add_CCR[2]<-1||Add_CCR[2]>1)                                                //无法对微小变化做出响应，降低速度
	{
	 pwm_CCR[2]+=Add_CCR[2];                                                      
	}
	 
	  if(pwm_CCR[2]>999)
        pwm_CCR[2]=999;
    if(pwm_CCR[2]<2)
        pwm_CCR[2]=2;
    LastLastErr[2]=LastErr[2];                       										 //保存上一次的比较值，上一次
    LastErr[2]=Err[2];
		//printf("{B%f:%d:%d}$",pwm_CCR[2],count[2],set_speed);
		__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_3,pwm_CCR[2]);
	
}

void PID_SpeedContro4(void)
{
	
	
	count[3]=(short)__HAL_TIM_GetCounter(&htim8);
	__HAL_TIM_SetCounter(&htim8,0);
	
	if(count[3]<0)
		count[3]=-count[3];
	
	RealSpeed[3] = count[3]*0.7;

	Err[3]=set_speed-RealSpeed[3];
	if(Err[3]>100){
		Err[3]=100;
	}
	 Add_CCR[3] = P*(Err[3]-LastErr[3])+I*(Err[3])+D*(Err[3]+LastLastErr[3]-2*LastErr[3]);   //PWM占空比增加的差值=比例项+微分项+积分项
	if(Add_CCR[3]<-1||Add_CCR[3]>1)                                                //无法对微小变化做出响应，降低速度
	{
	 pwm_CCR[3]+=Add_CCR[3];                                                      
	}
	 
	  if(pwm_CCR[3]>999)
        pwm_CCR[3]=999;
    if(pwm_CCR[3]<3)
        pwm_CCR[3]=3;
    LastLastErr[3]=LastErr[3];                       										 //保存上一次的比较值，上一次
    LastErr[3]=Err[3];
		//printf("{B%f:%d:%d}$",pwm_CCR[3],count[3],set_speed);
		__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_4,pwm_CCR[3]);
	
}



/* V2 telemetry, 32 bytes: A5 5A version length seq16 flags ack tick32
   gz16 counters[4]16 integral32 motion claw camera errors CRC16. */
void Encoder_Report(void)
{
    static uint8_t buf[RESCUE_REPORT_SIZE];
    static uint16_t seq;
    uint16_t counters[4], crc;
    uint32_t now, integral, key;
    short gz;
    unsigned int i;
    if (huart1.gState != HAL_UART_STATE_READY) return;
    key = __get_PRIMASK(); __disable_irq();
    now = HAL_GetTick(); integral = gyro_integral; gz = gyroz;
    buf[6] = (gyro_cal_done ? 1 : 0) |
             ((imu_health && (uint32_t)(now-imu_good_tick) <= 100) ? 2 : 0) |
             (control_expired ? 4 : 0);
    buf[7] = control_ack;
    counters[0] = (uint16_t)__HAL_TIM_GetCounter(&htim1);
    counters[1] = (uint16_t)__HAL_TIM_GetCounter(&htim3);
    counters[2] = (uint16_t)__HAL_TIM_GetCounter(&htim4);
    counters[3] = (uint16_t)__HAL_TIM_GetCounter(&htim8);
    buf[26] = control_motion; buf[27] = control_claw; buf[28] = control_camera;
    buf[29] = uart_error_count;
    __set_PRIMASK(key);
    buf[0] = 0xA5; buf[1] = 0x5A; buf[2] = 2; buf[3] = RESCUE_REPORT_SIZE;
    buf[4] = (uint8_t)seq; buf[5] = (uint8_t)(seq >> 8);
    for (i = 0; i < 4; i++) {
        buf[8+i] = (uint8_t)(now >> (i*8));
        buf[22+i] = (uint8_t)(integral >> (i*8));
        buf[14+i*2] = (uint8_t)counters[i];
        buf[15+i*2] = (uint8_t)(counters[i] >> 8);
    }
    buf[12] = (uint8_t)gz; buf[13] = (uint8_t)((uint16_t)gz >> 8);
    crc = Rescue_CRC(buf, 30);
    buf[30] = (uint8_t)crc; buf[31] = (uint8_t)(crc >> 8);
    if (HAL_UART_Transmit_IT(&huart1, buf, sizeof(buf)) == HAL_OK) seq++;
}

void Servo_SetAngle2(float Angle)
{
//	switch(Angle)
//		case 0:__HAL_TIM_SetCompare(&htim9,TIM_CHANNEL_2,500);break;
//		case 90:__HAL_TIM_SetCompare(&htim9,TIM_CHANNEL_2,1000);break;
//	case 90:__HAL_TIM_SetCompare(&htim9,TIM_CHANNEL_2,1000);break;
	uint16_t angle=(Angle / 180 * 2000 + 500);	//将角度转换为对应的需要的占空比范围
	__HAL_TIM_SetCompare(&htim9,TIM_CHANNEL_2,angle);//设置占空比
												
}


//void PID_SpeedControl(void)
//{
//	
//  
//	  Encoder=__HAL_TIM_GetCounter(&htim1);  //获取当前的编码器的速度
//	if(Encoder<0)
//		Encoder=-Encoder;
//		
//		
//			
//				PWM=Velocity_FeedbackControl(TargetVelocity, Encoder); //速度闭环反馈
//				printf("{B%d:%d}$",PWM,Encoder);
//				SetPWM(PWM); //设置PWM
//
//		
//			
//	
//	
//}



///**************************************************************************
//函数功能：速度闭环PID控制(实际为PI控制)
//输入参数：目标速度 当前速度
//返回值：速度控制值
//公式：增量式PID公式 
//ControlVelocity+=Kp[e(k)-e(k-1)]+Ki*e(k)+Kd[e(k)-2e(k-1)+e(k-2)]
//e(k)当前的偏差 
//e(k-1)上一次的偏差  以此类推
//ControlVelocity当前控制
//考虑到这的速度闭环控制系统，只使用PI控制
//ControlVelocity+=Kp[e(k)-e(k-1)]+Ki*e(k)
//**************************************************************************/
//int Velocity_FeedbackControl(int TargetVelocity, int CurrentVelocity)
//{
//		int Bias;  //当前的偏差
//		static int ControlVelocity, Last_bias; //静态变量，控制值，上一次的偏差
//		
//		Bias=TargetVelocity-CurrentVelocity; //当前速度偏差
//		
//		ControlVelocity+=Velcity_Kp*(Bias-Last_bias)+Velcity_Ki*Bias;  //增量式PI控制
//                                                                   //Velcity_Kp*(Bias-Last_bias) 比例项为控制速度
//	                                                                 //Velcity_Ki*Bias             速度控制值，Bias的积分值得到 偏差越大速度越大
//		Last_bias=Bias;	
//		return ControlVelocity; //返回速度控制值
//}

///**************************************************************************
//函数功能：位置式PID控制
//输入参数：目标圈(位置) 当前位置
//返回值：速度控制值
//公式：位置式PID公式 
//pwm=Kp*e(k)+Ki*∑e(k)+Kd[e(k)-e(k-1)]
//e(k)当前的偏差 
//e(k-1)上一次的偏差  
//∑e(k)当前e(k)以及之前的偏差的和;其中k为1,2,,k;
//pwm输出
//**************************************************************************/
//int Position_FeedbackControl(float Circle, int CurrentPosition)
//{
//		float TargetPosition,Bias, ControlVelocity;     //当前的偏差
//		static float Last_bias, Integral_Bias;          //静态变量，控制值，上一次的偏差
//		
//	  TargetPosition=Circle*1040*1.04; //目标位置=目标圈*1040
//	                              //10ms取一次编码器(100HZ)，电机减速比为20，电机后接的编码器13线AB双相得到4倍频
//	                              //轮子转1圈，编码器的值为20*13*4=1040，轮子转速=Encoder*100/1040r/s 使用定时器2
//	                              //1.04补偿系数，考虑到打滑等因素，可以修改这个补偿系数使得控制更精准
//	
//		Bias=TargetPosition-CurrentPosition; //当前位置偏差
//	  Integral_Bias+=Bias;
//    if(Integral_Bias> 970) Integral_Bias= 970;	//积分限幅 防止到达目标位置后过冲
//	  if(Integral_Bias<-970) Integral_Bias=-970;	//积分限幅 防止到达目标位置后过冲
//	
//		ControlVelocity=Position_Kp*Bias+Position_Ki*Integral_Bias+Position_Kd*(Bias-Last_bias);  //增量式PI控制
//	                                                                                            //Position_Kp*Bias 偏差越大速度越大
//	                                                                                            //Position_Ki*Integral_Bias 小的静态误差
//	                                                                                            //Position_Kd*(Bias-Last_bias) 减小速度
//
//		Last_bias=Bias;	
//		return ControlVelocity;    //返回速度控制值 
//}

///**************************************************************************
//函数功能：速度(PWM)限幅
//输入参数：PWM_P:位置环得到的PWM值 TargetVelocity:目标速度(速度环值)
//返回值：无
//**************************************************************************/
//int PWM_Restrict(int PWM_P, int TargetVelocity)
//{
//    if     (PWM_P>+TargetVelocity*76) PWM_P=+TargetVelocity*76;
//	  else if(PWM_P<-TargetVelocity*76) PWM_P=-TargetVelocity*76;
//	  else PWM_P=PWM_P;
//	  return PWM_P;
//}


///**************************************************************************
//函数功能：设置TIM3通道4PWM值
//输入参数：PWM值
//返回值：无
//**************************************************************************/
//void SetPWM(int pwm)
//{
//  if(pwm>=0)//pwm>=0 (BIN1, BIN2)=(0, 1) 反转
//  {	
//		TIM2->CCR1=pwm;
//		__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_1,pwm);
//  }
//  else if(pwm<0)//pwm<0 (BIN1, BIN2)=(1, 0) 正转
//  {
//		TIM2->CCR1=-pwm;
//			__HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_1,pwm);
//  }
//}
