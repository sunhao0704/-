#ifndef __PID_H__
#define __PID_H__

#include "main.h"

typedef struct
{
    float kp;         // 比例系数
    float ki;         // 积分系数
    float kd;         // 微分系数
    
    float max_out;    // 朿大输出忿
    float max_iout;   // 朿大积分输出忿
    
    float ref;        // 目标值（Reference＿
    float fdb;        // 反馈值（Feedback＿
    
    float err[3];     // 误差数组，err[0]当前误差，err[1]上次误差，err[2]上上次误巿
    
    float pout;       // 比例项输凿
    float iout;       // 积分项输凿
    float dout;       // 微分项输凿
    float out;        // 总输凿
} PID;

void PID_Init_C(PID *pid, float kp, float ki, float kd, float max_out, float max_iout);

float PID_Calc(PID *pid, float ref, float fdb);



#endif
