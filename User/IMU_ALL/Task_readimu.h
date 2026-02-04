#ifndef TASK_READIMU_H
#define TASK_READIMU_H

#include "ins_task.h"
#include "bsp_dwt.h"

extern float Pitch_Initail;
extern float Yaw_Initail;
extern float Velocity_Easy_Now[3];

void Task_IMU_Read(void* pvParameters);

#endif

