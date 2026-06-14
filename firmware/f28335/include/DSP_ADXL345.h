/* ------------------------------------------------------------------------------
  File: DSP_ADXL345.h
  Author: Adapted from CH Robotics
  Version: 1.0
  
  Description: Code for interacting with the accel on the ADXL345
------------------------------------------------------------------------------ */ 

#ifndef	__DSP_ADXL345_H
#define __DSP_ADXL345_H

// ADXL345 function calls
int32_t initializeADXL( uint8_t* status_flag );
int32_t self_testADXL( uint8_t* status_flag );
int32_t getADXLData( );

// Register addresses for the ADXL345
#define ADXL_SLAVE_ADDRESS7		0x53	// Accelerometer slave address ADXL345 (Pin 12=GND)
#define ADXL_DEVID				0x00 	//    R  	11100101  Device ID. 
#define ADXL_THRESH_TAP 		0x1D 	//    R/W  	00000000  Tap threshold. 
#define ADXL_OFSX 				0x1E  	//    R/W  	00000000  X-axis offset. 
#define ADXL_OFSY				0x1F  	//    R/W   00000000  Y-axis offset. 
#define	ADXL_OFSZ				0x20  	//    R/W   00000000  Z-axis offset. 
#define ADXL_DUR				0x21 	//    R/W   00000000  Tap duration. 
#define	ADXL_Latent				0x22  	//    R/W   00000000  Tap latency. 
#define	ADXL_Window				0x23  	//    R/W   00000000  Tap window. 
#define	ADXL_THRESH_ACT			0x24  	//    R/W   00000000  Activity threshold. 
#define	ADXL_THRESH_INACT		0x25 	//    R/W   00000000  Inactivity threshold. 
#define	ADXL_TIME_INACT			0x26  	//    R/W   00000000  Inactivity time. 
#define	ADXL_ACT_INACT_CTL		0x27  	//    R/W   00000000  Axis enable control for activity and inactivity detection. 
#define	ADXL_THRESH_FF			0x28  	//    R/W   00000000  Free-fall threshold. 
#define	ADXL_TIME_FF			0x29  	//    R/W   00000000  Free-fall time. 
#define	ADXL_TAP_AXES			0x2A  	//    R/W   00000000  Axis control for tap/double tap. 
#define	ADXL_ACT_TAP_STATUS		0x2B  	//    R 	00000000  Source of tap/double tap. 
#define	ADXL_BW_RATE			0x2C  	//    R/W   00001010  Data rate and power mode control. 
#define	ADXL_POWER_CTL			0x2D  	//    R/W   00000000  Power-saving features control. 
#define	ADXL_INT_ENABLE			0x2E  	//    R/W   00000000  Interrupt enable control. 
#define	ADXL_INT_MAP			0x2F  	//    R/W   00000000  Interrupt mapping control. 
#define	ADXL_INT_SOURCE			0x30  	//    R  	00000010  Source of interrupts. 
#define	ADXL_DATA_FORMAT		0x31  	//    R/W   00000000  Data format control. 
#define	ADXL_DATAX0				0x32  	//    R  	00000000  X-Axis Data 0. 
#define	ADXL_DATAX1				0x33  	//    R  	00000000  X-Axis Data 1. 
#define	ADXL_DATAY0				0x34  	//    R  	00000000  Y-Axis Data 0. 
#define	ADXL_DATAY1				0x35  	//    R  	00000000  Y-Axis Data 1. 
#define	ADXL_DATAZ0				0x36  	//    R  	00000000  Z-Axis Data 0. 
#define	ADXL_DATAZ1				0x37  	//    R  	00000000  Z-Axis Data 1. 
#define	ADXL_FIFO_CTL			0x38  	//    R/W   00000000  FIFO control. 
#define ADXL_FIFO_STATUS		0x39  	//    R  	00000000  FIFO status. 

#endif
