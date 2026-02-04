#ifndef __REMOTE_H__
#define __REMOTE_H__

#include "main.h"
#include "usart.h"

extern uint8_t Rx_rc[18];
typedef struct {
    int16_t ch0;  
    int16_t ch1;  
    int16_t ch2;  
    int16_t ch3;  
    int8_t s1;    
    int8_t s2;    
} Remote;
extern Remote remote;

#endif
