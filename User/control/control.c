#include "control.h"
#include "can_Init.h"
#include "can.h"
#include "pid.h"
#include "remote.h"
#include "Task_readimu.h"
#include "FreeRTOS.h"
#include "task.h"

CAN_RxHeaderTypeDef RxHeader;
TaskHandle_t IMU_ReadHandle;
TaskHandle_t control_TaskHandle;
TaskHandle_t can_TaskHandle;

float YAW_Pfangle=0.0f;
float PIT_Pfangle=0.0f;

uint8_t RxData[8];
uint8_t KEY_CAN=0;
float angle[4]={0};
PID pid[4];


void angle_Cal(float Yaw_angle_Add,float Pitch_angle_Add)
{
    uint16_t angle_pid[2]={0};
    YAW_Pfangle+=Yaw_angle_Add;
    while(YAW_Pfangle>180.0f)
    {
        YAW_Pfangle-=360.0f;
    }
    while(YAW_Pfangle<-180.0f)
    {
        YAW_Pfangle+=360.0f;
    }
    PIT_Pfangle+=Pitch_angle_Add;
    while(PIT_Pfangle>180.0f)
    {
        PIT_Pfangle-=360.0f;
    }
    while(PIT_Pfangle<-180.0f)
    {
        PIT_Pfangle+=360.0f;
    }
    angle_pid[0]=PID_Calc(&pid[0],YAW_Pfangle,angle[0]);
    angle_pid[1]=PID_Calc(&pid[1],PIT_Pfangle,angle[1]);
    uint16_t angle_out[2]={0};
    angle_out[0]=(uint16_t)(angle_pid[0]/180.0f*I_Max);
    angle_out[1]=(uint16_t)(angle_pid[1]/180.0f*I_Max);
    uint8_t tx_data[8]={0};
    tx_data[0]=angle_out[0]>>8;
    tx_data[1]=angle_out[0];
    tx_data[2]=angle_out[1]>>8;
    tx_data[3]=angle_out[1];
    can_Send(0x200,tx_data);
}

void control_Task(void* pvParameters)
{
    while(1)
    {
        if(remote.s1)
        {
            angle_Cal(YAW_angle_Add,PIT_angle_Add);
        }
        else
        {
            vTaskDelay(20);
        }
    }
}

void can_Task(void* pvParameters)
{
    while(1)
    {
        if(KEY_CAN)
        {
            angle[0]=Yaw_Initail;
            KEY_CAN=0;
            switch(RxHeader.StdId)
            {
                case PIT_motor:
                    angle[1]=(float)((RxData[2]<<8|RxData[3])/8191.f*360.f);
                    if(angle[1]>180.0f)
                    {
                        angle[1]-=360.0f;
                    }
                    break;
                case Shoot_motor:
                    angle[2]=(float)((RxData[4]<<8|RxData[5])/8191.f*360.f);
                    if(angle[2]>180.0f)
                    {
                        angle[2]-=360.0f;
                    }
                    break;
                case Reshoot_motor:
                    angle[3]=(float)((RxData[6]<<8|RxData[7])/8191.f*360.f);
                    if(angle[3]>180.0f)
                    {
                        angle[3]-=360.0f;
                    }
                    break;
            }
        }
        else
        {
            vTaskDelay(5);
        }
    }
}

void control_Init()   
{
    can_Init(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_TX_MAILBOX_EMPTY);
    PID_Init_C(&pid[0], PID_P, PID_I, PID_D, MaxA_OUT, Max_IOUT);
    PID_Init_C(&pid[1], PID_P, PID_I, PID_D, MaxA_OUT, Max_IOUT);
    PID_Init_C(&pid[2], PID_P, PID_I, PID_D, MaxB_OUT, Max_IOUT);
    PID_Init_C(&pid[3], PID_P, PID_I, PID_D, MaxB_OUT, Max_IOUT);
    xTaskCreate(Task_IMU_Read,"IMU_Read",128*4,NULL,10,&IMU_ReadHandle);
    xTaskCreate(control_Task, "control_Task", 128, NULL, 10, &control_TaskHandle);
    xTaskCreate(can_Task, "can_Task", 128, NULL, 10, &can_TaskHandle);
}

void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    KEY_CAN=1;
    HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &RxHeader, RxData);
}
