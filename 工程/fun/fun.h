#ifndef __FUN_H__
#define __FUN_H__

#include "main.h"	





void car_go(void);
void Turn_left(void);
void Turn_right(void);
void stop(void);
void back(void);
void Servo_SetAngle2(float Angle);
void car_go_slow(void);
void car_go_slow_front_only(void);
void Turn_left_slow(void);
void Turn_right_slow(void);
void Encoder_Report(void);
int16_t PID_MotorVelocityPidCtl(int16_t spd_target, int16_t spd_current);
void PID_SpeedControl(void);
void PID_SpeedContro2(void);
void PID_SpeedContro3(void);
void PID_SpeedContro4(void);
void M1_position(void);
int Velocity_FeedbackControl(int TargetVelocity, int CurrentVelocity);
int Position_FeedbackControl(float Circle, int CurrentPosition);
int PWM_Restrict(int PWM_P, int TargetVelocity);
void SetPWM(int pwm);
//typedef struct{
//	int16_t target_speed;
//	int16_t actual_speed;
//	int32_t bias;
//	int32_t bias_last;
//	int32_t bias_integral;
//	int16_t Kp,Ki,Kd;
//}pid;
//extern int16_t ax_motor_kp;  
//extern int16_t ax_motor_ki;    
//extern int16_t ax_motor_kd;
extern uint8_t Stop_FLAG;

extern double P;
extern double I;
extern double D; 
extern volatile uint8_t state;
extern volatile short gyroz;   // MPU6050 Z gyro, raw LSB (defined in freertos.c, filled by StartDefaultTask)
extern volatile uint8_t gyro_cal_done;   // 1 once the boot-time gyro zero-bias calibration has finished (defined in freertos.c)
void Control_Poll(void);
extern volatile uint8_t imu_health, mpu_config_ok;
extern volatile uint32_t imu_good_tick, gyro_integral;
extern volatile uint8_t control_ack, control_motion, control_claw, control_camera;
extern volatile uint8_t control_expired, uart_error_count;
#endif


