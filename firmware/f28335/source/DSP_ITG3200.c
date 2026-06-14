/* ------------------------------------------------------------------------------
  File: DSP_ITG3200.c
  Author: Adapted from CH Robotics
  Version: 1.0
  
  Description: Functions for interacting with ITG3200 angular rate sensor
------------------------------------------------------------------------------ */ 
#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"
#include "DSP_I2C.h"
#include "DSP_ITG3200.h"

uint8_t gITG_Initialized = 0;


/*******************************************************************************
* Function Name  : initializeITG
* Input          : None
* Output         : uint8_t* status_flag
* Return         : 1 if success, 0 if fail
* Description    : Initializes the ITG3200 rate gyro
						 
*******************************************************************************/
int32_t initializeITG( uint8_t* i2c_status_flag  )
{
    uint8_t txBuf[4];
    uint8_t returnval;

	*i2c_status_flag = 0;
	
    txBuf[0] = ITG_REG_SMPL;
	txBuf[1] = 0x04;     // Sample rate division = 4+1 -> 1kHz/(4+1) = 200Hz
    //txBuf[1] = 0x00;     // No sample rate division (update registers with most recent data as often as possible)
     txBuf[2] = 0x1C;     // Internal LPF at 20 Hz, +/- 2000 deg/s full-scale range
	//txBuf[2] = 0x1E;     // Internal LPF at 5 Hz, +/- 2000 deg/s full-scale range
    txBuf[3] = 0x90;     // No interrupt pins utilized (gyros sampled as soon as the processor is ready to get new data.
    returnval = i2cBatchWrite( ITG_SLAVE_ADDRESS7, txBuf, 4 );

	if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;

	// Delay necessário para configuração
	DELAY_US(2000);
    EALLOW;
		SysCtrlRegs.WDKEY = 0x55;	// service WD #1
		SysCtrlRegs.WDKEY = 0xAA;	// service WD #2
	EDIS;
	DELAY_US(2000);
    

    txBuf[0] = ITG_REG_PWR;
    txBuf[1] = 0x01;				// Set clock to X Gyro reference	
    returnval = i2cBatchWrite( ITG_SLAVE_ADDRESS7, txBuf, 2 );
	DELAY_US(10);

	if( returnval == 0 )	// Return 0 if occur an error
	 	return 0;
	

	gITG_Initialized = 1;
	*i2c_status_flag = 1;

	 return 1;
}


/*******************************************************************************
* Function Name  : getITGData
* Input          : None
* Output         : uint8_t* i2cBuf
* Return         : 1 if success, 0 if fail
* Description    : 
*******************************************************************************/
int32_t getITGData( )
{
    int8_t returnval;
    
    returnval = i2cBatchRead( ITG_SLAVE_ADDRESS7, ITG_REG_TEMP_HIGH, g_i2cRxBuf, 8 );
	//DELAY_US(15);

    if( returnval == 0 )
		return 0;
	else	  
		return 1;

}
