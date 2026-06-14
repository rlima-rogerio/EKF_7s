/* ------------------------------------------------------------------------------
  File: DSP_HSC.c
  Author: Adapted from CH Robotics
  Version: 1.0
  
  Description: Functions for interacting with HSC differential pressure
  Code: HSC-D-RR-N-010MD-2A3
------------------------------------------------------------------------------ */ 

#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"
#include "DSP_I2C.h"
#include "DSP_HSC.h"

uint8_t gHSC_Initialized = 0;
unsigned int diff_pressure = 0;


/*******************************************************************************
* Function Name  : initializeHSC
* Input          : None
* Output         : None
* Return         : None
* Description    : Initializes the HSC differential pressure sensor
						 
*******************************************************************************/
int32_t initializeHSC( uint8_t* i2c_status_flag )
{	
	return 1;
}


/*******************************************************************************
* Function Name  : getHSCData
* Input          : None
* Output         : uint8_t* i2cBuf
* Return         : 1 if success, 0 if fail
* Description    : 
*******************************************************************************/
int32_t getHSCData()
{
	uint8_t returnval;
	int i;	 
 	
 	I2caRegs.I2CSAR = HSC_SLAVE_ADDRESS7;		// I2C slave address register
	I2caRegs.I2CCNT	= 1;						// Enviar 1 byte
	
	// Send new start condition and initiate read
	I2caRegs.I2CCNT	= 2;						// Lê 2 bytes do sensor de pressão dinâmica HSC
	I2caRegs.I2CMDR.all = 0x6C20;				// Master-receiver, Start, Stop after all bytes trans.
	for( i = 0; i < 2; i++ )					// Lê 2 bytes do sensor de pressão dinâmica HSC
	{		
		while(I2caRegs.I2CSTR.bit.RRDY == 0);	// Aguarda dado ficar disponível no registrador
		g_i2cRxBuf[i] = I2caRegs.I2CDRR;			// Lê dado do buffer do DSP
	}
	 
	while(I2caRegs.I2CSTR.bit.SCD == 0);		// Aguarda Stop condition
	I2caRegs.I2CSTR.bit.SCD = 1;

	diff_pressure = g_i2cRxBuf[0] |= g_i2cRxBuf[1];

	returnval = I2caRegs.I2CSTR.bit.NACK;		// 0: ACK, 1: NACK
	if (returnval == 1)	return 0;
		  
	return 1;
}
