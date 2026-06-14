/* ------------------------------------------------------------------------------
  File: DSP_BMP085.h
  Author: CH Robotics
  Version: 1.0
  
  Description: Code for interacting with the BMP085 pressure sensor
------------------------------------------------------------------------------ */ 
#include "DSP_I2C.h"
#include "stdint.h"

#ifndef	__DSP_BMP085_H
#define __DSP_BMP085_H

#define	BMP_SLAVE_ADDRESS7	0x77
// Register addresses for the BMP085
#define	BMP_REG_COEF_CALIB_ADD		0xAA
#define	BMP_REG_CTL_ADDRESS			0xF4
#define	BMP_REG_CTL_TEMPERATURE		0x2E
#define	BMP_REG_CTL_PRESSURE_0		0x34
#define	BMP_REG_CTL_PRESSURE_1		0x74
#define	BMP_REG_CTL_PRESSURE_2		0xB4
#define	BMP_REG_CTL_PRESSURE_3		0xF4
#define	BMP_REG_RESULT_ADDRESS		0xF6

// BMP085 function calls
int32_t initializeBMP( uint8_t* status_flag );
int32_t requestBMP_UT();
int32_t requestBMP_UP( uint8_t oss );
int32_t getBMP_UT( );
int32_t getBMP_UP( );
int32_t getBMPPressureData();

extern short AC1;
extern short AC2;
extern short AC3;
extern unsigned short AC4;
extern unsigned short AC5;
extern unsigned short AC6;
extern short B1;
extern short B2;
extern short MB;
extern short MC;
extern short MD;

extern short UT;
extern short UP;

extern uint8_t oversampling_setting;
extern int temperature;
extern long pressure;
extern const uint8_t pressure_conversiontime[4]; 


#endif
