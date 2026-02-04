#ifndef __CONTROL_H__
#define __CONTROL_H__

#define PID_P 20
#define PID_I 0
#define PID_D 0
#define MaxA_OUT 360
#define MaxB_OUT 9500
#define Max_IOUT 0

#define I_Max 820

#define YAW_motor 0x201
#define PIT_motor 0x202
#define Shoot_motor 0x203
#define Reshoot_motor 0x204

#define YAW_angle_Add (float)(remote.ch0-1024)/660*6.0
#define PIT_angle_Add (float)(remote.ch1-1024)/660*6.0

void control_Init();

#endif
