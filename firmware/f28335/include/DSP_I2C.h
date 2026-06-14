/* ------------------------------------------------------------------------------
  File: DSP_i2c.h
  Author: Adapted from CH Robotics
  Version: 1.0
  
  Description: Code for working with i2c bus
------------------------------------------------------------------------------ */ 

#ifndef __DSP_I2C_H
#define __DSP_I2C_H

#include "DSP2833x_Device.h"
#include "DSP_TypeDefines.h"
#include "DSP_ADXL345.h"
#include "DSP_BMP085.h"
#include "DSP_HMC5883.h"
#include "DSP_ITG3200.h"
#include "DSP_HSC.h"


#define	I2C_TX_BUFSIZE			16
#define	I2C_RX_BUFSIZE			24

#define	I2C_ACK_ATTEMPTS		5000
#define	MAX_RETRIES				10000

#define	I2C_TRANSMITTER 		I2C_Direction_Transmitter
#define	I2C_RECEIVER			I2C_Direction_Receiver

#define	I2C_BIT_SET				1
#define	I2C_BIT_CLEAR			0

#define	I2C_ACK_DISABLE			1
#define	I2C_ACK_ENABLE			0

#define	I2C_SEND_START			1
#define	I2C_NO_START			0
#define	I2C_SEND_STOP			1
#define	I2C_NO_STOP				0

#define	I2C_SCL_PIN				GPIO_Pin_6
#define	I2C_SDA_PIN				GPIO_Pin_7
#define	I2C_PORT				GPIOB

#define	I2C_ARBITRATION_LOST	10
#define	I2C_NACK				1
#define	I2C_TIMEOUT				11

/*------------------------------------------------------------------------------
  F28335 Register I2CMDR 	
------------------------------------------------------------------------------*/
// BC Bits
#define I2C_BC_8BITS			0x0000
#define I2C_BC_1BITS			0x0001
#define I2C_BC_2BITS			0x0002
#define I2C_BC_3BITS			0x0003
#define I2C_BC_4BITS			0x0004
#define I2C_BC_5BITS			0x0005
#define I2C_BC_6BITS			0x0006
#define I2C_BC_7BITS			0x0007
// FDF
#define I2C_NO_FREE_DATA_FORMAT	0x0000
#define I2C_FREE_DATA_FORMAT	0x0008
// STB
#define I2C_NO_START_BYTE		0x0000
#define I2C_START_BYTE			0x0010
// IRS
#define I2C_RESET				0x0000
#define I2C_ENABLED				0x0020
// DLB
#define I2C_NO_LOOPBACK			0x0000
#define I2C_LOOPBACK			0x0040
// RM
#define I2C_NO_REPEAT			0x0000
#define I2C_REPEAT				0x0080

// Defines the length of time the i2c software will wait for clock stretching
// The number of attempts simply corresponds with the number of iterations
// through a for loop.
#define	I2C_MAX_ATTEMPTS		1000

#define	I2C_DELAY_INIT()		int _counter;
#define	I2C_DELAY()				for( _counter = 0; _counter < 5; _counter++ ) { asm volatile("mov r0, r0"); }
#define	I2C_DELAY_SHORT()		asm volatile("mov r0, r0")


// Structure for holding raw sensor data from I2C bus
typedef struct __I2CData {
	// Gyrometers
	int W_x;
	int W_y;
	int W_z;

	int new_gyro_data;

	// Accelerometers
	int A_x;
	int A_y;
	int A_z;

	// Flag specifies whether there is new accel data in the sensor data structure
	int new_accel_data;

	// Magnetometers
	int H_x;
	int H_y;
	int H_z;

	// Flag specifies whether there is new magnetometer data in the sensor data structure
	int new_mag_data;
    
	// Rate gyro temperature measurement
	int gyro_temperature;

	// Differential pressure
	int diff_press;

	// Flag specifies whether there is new differential pressure data in the sensor data structure
	int new_diff_press_data;

	// Absolute pressure
	int abs_press;

	// Flag specifies whether there is new differential pressure data in the sensor data structure
	int new_abs_press_data;


} I2C_RawSensorData;

// Prototype statements for functions found within this file.
void Gpio_select_I2C(void);

// Software-emulated i2c function calls.  Use these ones.
uint8_t i2cBatchWrite( uint8_t address7, uint8_t* txBuffer, uint8_t bytesToWrite );
uint8_t i2cBatchRead( uint8_t address7, uint8_t device_start_address, uint8_t* rxBuffer, uint8_t bytesToRead );

void I2C_Read( I2C_RawSensorData* i2c_data, unsigned char* g_sciTxBuf );
void I2C_InitSensors();

// Buffers for storing i2c data
extern uint8_t g_i2cTxBuf[I2C_TX_BUFSIZE];
extern uint8_t g_i2cRxBuf[I2C_RX_BUFSIZE];
extern uint8_t g_i2cBytesToTransmit;
extern uint8_t g_i2cBytesToReceive;
extern uint8_t g_i2cReadPrelude;
extern uint8_t g_i2cTxPtr;
extern uint8_t g_i2cRxPtr;
extern uint8_t g_i2cBusy;
extern uint8_t g_i2cBusError;
extern uint8_t g_i2cDirection;
extern uint8_t g_i2cCurrentSlaveAddress;
//unsigned char* i2c_status_flag;


#endif
