/* ------------------------------------------------------------------------------
  File: DSP_HMC5883.c
  Author: Adapted from CH Robotics
  Version: 1.0
  
  Description: Functions for interacting with HMC5843 magnetic sensor
------------------------------------------------------------------------------ */ 

#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"
#include "DSP_I2C.h"
#include "DSP_HMC5883.h"

uint8_t gHMC_Initialized = 0;

/*******************************************************************************
* Function Name  : initializeHMC
* Input          : None
* Output         : uint8_t* status_flag
* Return         : 1 if success, 0 if fail
* Description    : Sets the configuration registers of the HMC.  The registers
						 are set in an order that guarantees that the next register
						 accessed during a read will be 0x03 (i.e. getHMCData can be called
						 after initializeHMC is called.
						 
						 If the function succesfully initializes the HMC, then
						 the return value is 1.  If failed, then the function returns 0,
						 and status_flag is filled with one of the following error codes:
						 
						 HMC_REG0_FAILED => Couldn't set register 0
						 HMC_REG1_FAILED => Couldn't set register 1
						 HMC_REG2_FAILED => Couldn't set register 2
						 
*******************************************************************************/
int32_t initializeHMC( uint8_t* i2c_status_flag  )
{	 
	 uint8_t returnval;
	 int16_t aux_x, aux_y, aux_z;
	 
	 *i2c_status_flag = 0;


// ============================================================================
// 							Self-test procedure 
// ----------------------------------------------------------------------------
	g_i2cTxBuf[0] = 0x00;	// Configuration Register A (CRA) address
	g_i2cTxBuf[1] = 0x71;	// 8-average, 15 Hz, positive self test measurement
	returnval = i2cBatchWrite( MAG_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	DELAY_US(5);	
	if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;

	// Set gain setting on mag. sensor
	g_i2cTxBuf[0] = 0x01;	// Configuration Register B (CRB) address
	g_i2cTxBuf[1] = 0xA0;	// +/- 4.7 Gauss
	returnval = i2cBatchWrite( MAG_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	DELAY_US(5);	
	if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;

	 // Set magnetometer to run in continuous mode
	 g_i2cTxBuf[0] = 0x02;	// Mode Register address
	 g_i2cTxBuf[1] = 0x00;
	 returnval = i2cBatchWrite( MAG_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	 DELAY_US(5);
	 if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;
	
	DELAY_US(6000);			// wait 6 milliseconds

	// Continuar daqui...
	returnval = i2cBatchRead( MAG_SLAVE_ADDRESS7, 0x03, g_i2cRxBuf, 6 );
	if( returnval == 0 )
		return 0;

	aux_x = ((g_i2cRxBuf[0] << 8) | g_i2cRxBuf[1]);	// Hx
	aux_y = ((g_i2cRxBuf[2] << 8) | g_i2cRxBuf[3]);	// Hy
	aux_z = ((g_i2cRxBuf[4] << 8) | g_i2cRxBuf[5]);	// Hz

	// set result conditions
	/* 	For example, if the configuration register B is set to 0xA0 (Gain=5), 
		values around +452 LSb (1.16 Ga * 390 LSb/Ga) will be placed in the X and Y 
		data output registers and around +421 (1.08 Ga * 390 LSb/Ga) will be placed 
		in Z data output register. To leave the self test mode, change MS1 and MS0 bit of 
		the configuration register A back to 00 (Normal Measurement Mode).
		(243 to 575 for Gain=5
	*/

	// if( aux_x )
// ----------------------------------------------------------------------------
// 							Self-test procedure 
// ============================================================================


	// Set mag. update frequency to 75 Hz, normal measurement, 1 sample avereged
	g_i2cTxBuf[0] = 0x00;	// Configuration Register A (CRA) address
//	g_i2cTxBuf[1] = 0x00;	//  0.75 Hz
//	g_i2cTxBuf[1] = 0x04;	//  1.50 Hz
//	g_i2cTxBuf[1] = 0x08;	//  3.00 Hz
//	g_i2cTxBuf[1] = 0x0C;	//  7.50 Hz
//	g_i2cTxBuf[1] = 0x10;	// 15.00 Hz
//	g_i2cTxBuf[1] = 0x14;	// 30.00 Hz
	g_i2cTxBuf[1] = 0x18;	// 75.00 Hz
	 
	 returnval = i2cBatchWrite( MAG_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	 DELAY_US(5);
	 
	 if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;

	 	 
	// Set gain setting on mag. sensor
	g_i2cTxBuf[0] = 0x01;	// Configuration Register B (CRB) address
//	g_i2cTxBuf[1] = 0xE0;	// +/- 8.1 Gauss
//	g_i2cTxBuf[1] = 0xC0;	// +/- 5.6 Gauss
//	g_i2cTxBuf[1] = 0xA0;	// +/- 4.7 Gauss
//	g_i2cTxBuf[1] = 0x80;	// +/- 4.0 Gauss
	g_i2cTxBuf[1] = 0x60;	// +/- 2.5 Gauss
//	g_i2cTxBuf[1] = 0x40;	// +/- 1.9 Gauss
//	g_i2cTxBuf[1] = 0x20;	// +/- 1.3 Gauss
//	g_i2cTxBuf[1] = 0x00;	// +/- 0.88 Gauss
	 
	 returnval = i2cBatchWrite( MAG_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	 DELAY_US(5);

	 if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;
	 

	 // Set magnetometer to run in continuous mode
	 g_i2cTxBuf[0] = 0x02;	// Mode Register address
	 g_i2cTxBuf[1] = 0x00;
	 
	 returnval = i2cBatchWrite( MAG_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	 DELAY_US(5);

	 if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;
	 
	 gHMC_Initialized = 1;
	 *i2c_status_flag = 1;
	 
	 return 1;
}

/*******************************************************************************
* Function Name  : getHMCData
* Input          : None
* Output         : None
* Return         : 1 if success, 0 if fail
* Description    : Fills g_i2cRxBuf with 7 bytes of data - the first 6 bytes are
						 the magnetic readings from the x, y, and z axes (respectively)
						 of the HMC5843, while the last byte is the HMC status register.
						 This function call assumes that the internal register address
						 pointer of the HMC is set to register 0x03.
*******************************************************************************/
int32_t getHMCData( )
{

	uint8_t returnval;
	 
	returnval = i2cBatchRead( MAG_SLAVE_ADDRESS7, 0x03, g_i2cRxBuf, 6 );

	if( returnval == 0 )
		return 0;
	else	  
		return 1;
}

