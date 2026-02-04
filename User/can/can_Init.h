#ifndef __CAN_INIT_H__
#define __CAN_INIT_H__

#include "can.h"

void can_Init(CAN_HandleTypeDef *hcan);
void can_Send(uint32_t id, uint8_t *data);

#endif
