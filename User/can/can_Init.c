#include "can_Init.h"

void can_Init(CAN_HandleTypeDef *hcan)
{
   CAN_FilterTypeDef  sFilterConfig;

  sFilterConfig.FilterBank = 0;              
  sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
  sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT; 
  sFilterConfig.FilterIdHigh = 0x0000;          
  sFilterConfig.FilterIdLow = 0x0000;              
  sFilterConfig.FilterMaskIdHigh = 0x0000;   
  sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0; 
  sFilterConfig.FilterActivation = ENABLE;        
  sFilterConfig.SlaveStartFilterBank = 14;      


  if (HAL_CAN_ConfigFilter(hcan, &sFilterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_CAN_Start(hcan);
}

void can_Send(uint32_t id, uint8_t *data)
{
    CAN_TxHeaderTypeDef TxHeader;
    uint32_t TxMailbox;

  TxHeader.StdId = id;        // Standard identifier
  TxHeader.ExtId = 0x00;         // Extended identifier (not used)
  TxHeader.RTR = CAN_RTR_DATA;   // Data frame
  TxHeader.IDE = CAN_ID_STD;     // Standard identifier
  TxHeader.DLC = 8;

    HAL_CAN_AddTxMessage(&hcan1, &TxHeader, data, &TxMailbox) ;
}
