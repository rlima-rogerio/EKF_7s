/* ------------------------------------------------------------------------------
  File: DSP_ADXL345.c
  Author: Adapted from CH Robotics
  Version: 1.0
  
  Description: Functions for interacting with ADXL345 accelerometer
------------------------------------------------------------------------------ */ 

#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"
#include "DSP_I2C.h"
#include "DSP_ADXL345.h"

uint8_t gADXL_Initialized = 0;
uint8_t gADXL_Tested = 0;


/*******************************************************************************
* Function Name  : initializeADXL
* Input          : None
* Output         : uint8_t* status_flag
* Return         : 1 if success, 0 if fail
* Description    : Initializes the ADXL345 accelerometer
						 
*******************************************************************************/
int32_t initializeADXL( uint8_t* i2c_status_flag  )
{
	uint8_t returnval;
	i2c_status_flag = 0;

	g_i2cTxBuf[0] = ADXL_POWER_CTL;	// Power-saving features control
	g_i2cTxBuf[1] = 0x00; 			//Go into standby mode to configure the device.
	returnval = i2cBatchWrite( ADXL_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	DELAY_US(5);
	if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;


	g_i2cTxBuf[0] = ADXL_DATA_FORMAT;	// Data format control
	g_i2cTxBuf[1] = 0x08;	// +/-2g, right justified, full resolution, self-test disabled
	returnval = i2cBatchWrite( ADXL_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	DELAY_US(5);
	if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;


	/*	 
	g_i2cTxBuf[0] = ADXL_OFSX;	// Configura offset dos 3 eixos
	g_i2cTxBuf[1] = 0x00;	// Offset-x
	g_i2cTxBuf[2] = 0x00;	// Offset-y
	g_i2cTxBuf[3] = 0x00;	// Offset-z
	returnval = i2cBatchWrite( ADXL_SLAVE_ADDRESS7, g_i2cTxBuf, 4 );
	*/

	g_i2cTxBuf[0] = ADXL_BW_RATE;	// Data rate and power mode control
//	g_i2cTxBuf[1] = 0x0F;	// Normal power mode, 3200.00 Hz output data rate
//	g_i2cTxBuf[1] = 0x0E;	// Normal power mode, 1600.00 Hz output data rate
//	g_i2cTxBuf[1] = 0x0D;	// Normal power mode,  800.00 Hz output data rate
//	g_i2cTxBuf[1] = 0x0C;	// Normal power mode,  400.00 Hz output data rate
	g_i2cTxBuf[1] = 0x0B;	// Normal power mode,  200.00 Hz output data rate
//	g_i2cTxBuf[1] = 0x0A;	// Normal power mode,  100.00 Hz output data rate
//	g_i2cTxBuf[1] = 0x09;	// Normal power mode,   50.00 Hz output data rate
//	g_i2cTxBuf[1] = 0x08;	// Normal power mode,   25.00 Hz output data rate
//	g_i2cTxBuf[1] = 0x07;	// Normal power mode,   12.50 Hz output data rate
//	g_i2cTxBuf[1] = 0x06;	// Normal power mode,    6.25 Hz output data rate
	returnval = i2cBatchWrite( ADXL_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	DELAY_US(5);	
	if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;

	/*  Para o modo FIFO Bypass, não é necessário configurar o registrador.
	g_i2cTxBuf[0] = ADXL_FIFO_CTL;	// FIFO control
//	g_i2cTxBuf[1] = 0x9F;			// Stream FIFO mode, 32 samples to trigger a watermark interrupt
	g_i2cTxBuf[1] = 0x00;			// Bypass FIFO MODE
	returnval = i2cBatchWrite( ADXL_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	DELAY_US(5);
	if( returnval == 0 )	// Return 0 if occur an error
		return 0;	
	*/


	g_i2cTxBuf[0] = ADXL_POWER_CTL;	// Power-saving features control
	g_i2cTxBuf[1] = 0x08; 			   // Places the accel into measurement mode
	returnval = i2cBatchWrite( ADXL_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	DELAY_US(5);
	if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;

	 gADXL_Initialized = 1;
	 *i2c_status_flag = 1;

	 return 1;
}


/*******************************************************************************
* Function Name  : self_testADXL
* Input          : None
* Output         : None
* Return         : 1 if success, 0 if fail
* Description    : 
*******************************************************************************/
int32_t self_testADXL( uint8_t* i2c_status_flag  )
{
	int i;
	uint8_t returnval;
	int16_t X_ST, Y_ST, Z_ST;
	int16_t X_ST_ON[100], Y_ST_ON[100], Z_ST_ON[100];
	int16_t X_ST_OFF[100], Y_ST_OFF[100], Z_ST_OFF[100];
	int32_t X_ON, Y_ON, Z_ON;
	int32_t X_OFF, Y_OFF, Z_OFF;

	i2c_status_flag = 0;

   // Standby mode: goes to configuration mode
	g_i2cTxBuf[0] = ADXL_POWER_CTL;	// Power-saving features control
	g_i2cTxBuf[1] = 0x00; 			//Go into standby mode to configure the device.
	returnval = i2cBatchWrite( ADXL_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	DELAY_US(5);
	if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;


	g_i2cTxBuf[0] = ADXL_DATA_FORMAT;	// Data format control
	g_i2cTxBuf[1] = 0x8C;	// +/-16g, right justified, full resolution, self-test enabled
	returnval = i2cBatchWrite( ADXL_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	DELAY_US(5);
	if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;


	g_i2cTxBuf[0] = ADXL_BW_RATE;	// Data rate and power mode control
//	g_i2cTxBuf[1] = 0x0F;	// Normal power mode, 3200.00 Hz output data rate
	g_i2cTxBuf[1] = 0x0E;	// Normal power mode, 1600.00 Hz output data rate
//	g_i2cTxBuf[1] = 0x0D;	// Normal power mode,  800.00 Hz output data rate
//	g_i2cTxBuf[1] = 0x0C;	// Normal power mode,  400.00 Hz output data rate
//	g_i2cTxBuf[1] = 0x0B;	// Normal power mode,  200.00 Hz output data rate
//	g_i2cTxBuf[1] = 0x0A;	// Normal power mode,  100.00 Hz output data rate
//	g_i2cTxBuf[1] = 0x09;	// Normal power mode,   50.00 Hz output data rate
//	g_i2cTxBuf[1] = 0x08;	// Normal power mode,   25.00 Hz output data rate
//	g_i2cTxBuf[1] = 0x07;	// Normal power mode,   12.50 Hz output data rate
//	g_i2cTxBuf[1] = 0x06;	// Normal power mode,    6.25 Hz output data rate
	returnval = i2cBatchWrite( ADXL_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	DELAY_US(5);	
	if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;

	// Para o modo FIFO Bypass, não é necessário configurar o registrador.
	g_i2cTxBuf[0] = ADXL_FIFO_CTL;  // FIFO control
	g_i2cTxBuf[1] = 0x00;			  // Bypass FIFO MODE
	returnval = i2cBatchWrite( ADXL_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	DELAY_US(5);
	if( returnval == 0 )	// Return 0 if occur an error
		return 0;	

   // Measuremente mode: exits from configuration mode
	g_i2cTxBuf[0] = ADXL_POWER_CTL;	// Power-saving features control
	g_i2cTxBuf[1] = 0x08; 			   // Places the accel into measurement mode
	returnval = i2cBatchWrite( ADXL_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	DELAY_US(5);
	if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;
	
	for( i = 0; i < 100; i++ )
   {
      returnval = i2cBatchRead( ADXL_SLAVE_ADDRESS7, ADXL_DATAX0, g_i2cRxBuf, 6 );
	 	if( returnval == 0 )	return 0;
	 	X_ST_ON[i] = ((g_i2cRxBuf[1] << 8) | g_i2cRxBuf[0]);
		Y_ST_ON[i] = ((g_i2cRxBuf[3] << 8) | g_i2cRxBuf[2]);
		Z_ST_ON[i] = ((g_i2cRxBuf[5] << 8) | g_i2cRxBuf[4]);
   }
    	
	// Standby mode: goes to configuration mode
	g_i2cTxBuf[0] = ADXL_POWER_CTL;	// Power-saving features control
	g_i2cTxBuf[1] = 0x00; 	         //Go into standby mode to configure the device.
	returnval = i2cBatchWrite( ADXL_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	DELAY_US(5);
	if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;
	
	
	g_i2cTxBuf[0] = ADXL_DATA_FORMAT;	// Data format control
	g_i2cTxBuf[1] = 0x0C;	// +/-16g, right justified, full resolution, self-test disabled
	returnval = i2cBatchWrite( ADXL_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
	DELAY_US(5);
	if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;
	

   for( i = 0; i < 100; i++ )
   {
      returnval = i2cBatchRead( ADXL_SLAVE_ADDRESS7, ADXL_DATAX0, g_i2cRxBuf, 6 );
	 	if( returnval == 0 )	return 0;
	 	X_ST_OFF[i] = ((g_i2cRxBuf[1] << 8) | g_i2cRxBuf[0]);
		Y_ST_OFF[i] = ((g_i2cRxBuf[3] << 8) | g_i2cRxBuf[2]);
		Z_ST_OFF[i] = ((g_i2cRxBuf[5] << 8) | g_i2cRxBuf[4]);
   }


   for( i = 0; i < 100; i++ )
   {		
		X_ON += X_ST_ON[i];
		Y_ON += Y_ST_ON[i];
		Z_ON += Z_ST_ON[i];
      
      X_OFF += X_ST_OFF[i];
		Y_OFF += Y_ST_OFF[i];
		Z_OFF += Z_ST_OFF[i];
   }
   
   X_ON = X_ON/100;
   Y_ON = Y_ON/100;
   Z_ON = Z_ON/100;
   X_OFF = X_OFF/100;
   Y_OFF = Y_OFF/100;
   Z_OFF = Z_OFF/100;
   
   X_ST = (int16_t)X_ON - (int16_t)X_OFF;
   Y_ST = (int16_t)Y_ON - (int16_t)Y_OFF;
   Z_ST = (int16_t)Z_ON - (int16_t)Z_OFF;
   
   if ( (X_ST < 50)||(X_ST > 540) )    return 0;
   if ( (Y_ST < -540)||(Y_ST > -50) )  return 0;
   if ( (Z_ST < 75)||(Z_ST > 875) )    return 0;   
   
	gADXL_Tested = 1;
	*i2c_status_flag = 1;
	 
	return 1;
}



/*******************************************************************************
* Function Name  : getADXLData
* Input          : None
* Output         : uint8_t* i2cBuf
* Return         : 1 if success, 0 if fail
* Description    : 
*******************************************************************************/
int32_t getADXLData( )
{
	uint8_t returnval;
	 
	returnval = i2cBatchRead( ADXL_SLAVE_ADDRESS7, ADXL_DATAX0, g_i2cRxBuf, 6 );
	 
	if( returnval == 0 )	return 0;
		  
	return 1;
}
