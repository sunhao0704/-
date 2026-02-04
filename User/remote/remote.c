#include "remote.h"

uint8_t Rx_rc[18];
Remote remote;
int16_t target_power;

void number_get(uint8_t *len)
{
  remote.ch0 = ((int16_t)len[0] | ((int16_t)len[1] << 8)) & 0x07FF;  
  remote.ch1 = (((int16_t)len[1] >> 3) | ((int16_t)len[2] << 5)) & 0x07FF; 
  remote.ch2 = (((int16_t)len[2] >> 6) | ((int16_t)len[3] << 2) | ((int16_t)len[4] << 10)) & 0x07FF; 
  remote.ch3 = (((int16_t)len[4] >> 1) | ((int16_t)len[5]<<7)) & 0x07FF; 
  remote.s1 = ((len[5] >> 4) & 0x000C) >> 2; 
  remote.s2 = ((len[5] >> 4) & 0x0003); 
}

 void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
 {
        number_get(Rx_rc);
        HAL_UART_Receive_DMA(&huart3, Rx_rc, 18);
 }

