#include "sys.h"//引入sys.h

void Control(void);//全局变量，总控制函数
void Set_Pwm(int Left, int Right);//左右电机PWM
float PWM_Limit(float IN,float max,float min);//防止PWM超过允许范围
float PID_A(float Encoder,float Target);//A电机速度PID
float PID_B(float Encoder,float Target);//B电机速度PID
float Target_Control(float now,float target);//它可能计算：目标值 - 当前值
float GYRO_Control(float now,float target);//陀螺仪
