#include "pid.h"

void PID_Init_C(PID *pid, float kp, float ki, float kd, float max_out, float max_iout)
{
    // 初始化PID结构体参敿
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->max_out = max_out;
    pid->max_iout = max_iout;
    
    // 初始化中间变釿
    pid->ref = 0;
    pid->fdb = 0;
    pid->err[0] = 0;
    pid->err[1] = 0;
    pid->err[2] = 0;
    pid->pout = 0;
    pid->iout = 0;
    pid->dout = 0;
    pid->out = 0;
}
float PID_Calc(PID *pid, float ref, float fdb)
{
    // 更新目标值和反馈倿
    pid->ref = ref;
    pid->fdb = fdb;
    
    // 计算误差
    pid->err[2] = pid->err[1];  // 上上次误巿
    pid->err[1] = pid->err[0];  // 上次误差
    pid->err[0] = ref - fdb;    // 当前误差
    
    // 比例项计箿
    pid->pout = pid->kp * pid->err[0];
    
    // 积分项计算并限幅
    pid->iout += pid->ki * pid->err[0];
    if (pid->iout > pid->max_iout) {
        pid->iout = pid->max_iout;
    } else if (pid->iout < -pid->max_iout) {
        pid->iout = -pid->max_iout;
    }
    
    // 微分项计算（微分先行，对反馈值进行微分）
    pid->dout = pid->kd * (pid->err[0] - pid->err[1]);
    
    // 计算总输出并限幅
    pid->out = pid->pout + pid->iout + pid->dout;
    if (pid->out > pid->max_out) {
        pid->out = pid->max_out;
    } else if (pid->out <-pid->max_out ) {
        pid->out = -pid->max_out;
    }
    
    return pid->out;
}
