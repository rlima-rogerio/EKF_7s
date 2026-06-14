#ifndef APPLICATION_HARDWARE_SYSTEM_INITIALIZATION_H
	#define APPLICATION_HARDWARE_SYSTEM_INITIALIZATION_H
	
#include "DSP2833x_Device.h"
#include "DSP2833x_Gpio.h"

void Gpio_select();
void SCIA_init();
void SPIA_init();
void I2CA_init();
void Setup_ePWM1A();


#endif // APPLICATION_HARDWARE_SYSTEM_INITIALIZATION_H
