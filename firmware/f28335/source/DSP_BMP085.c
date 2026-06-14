/* ------------------------------------------------------------------------------
  File: DSP_BMP085.c
  Author: Adapted from CH Robotics
  Version: 1.0
  
  Description: Functions for interacting with BMP085 static pressure sensor
------------------------------------------------------------------------------ */ 
#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"
#include "DSP_I2C.h"
#include "DSP_BMP085.h"

extern int temperature = 0;
extern long pressure = 0;

short AC1 = 0;
short AC2 = 0;
short AC3 = 0;
unsigned short AC4 = 0;
unsigned short AC5 = 0;
unsigned short AC6 = 0;
short B1 = 0;
short B2 = 0;
short MB = 0;
short MC = 0;
short MD = 0;

short UT = 0;
short UP = 0;

uint8_t oversampling_setting = 0;
const uint8_t pressure_conversiontime[4] = { 5, 8, 14, 26 }; 


/*******************************************************************************
* Function Name  : initializeBMP
* Input          : None
* Output         : uint8_t* status_flag
* Return         : 1 if success, 0 if fail
* Description    : Initializes the BMP085 pressure sensor
						 
*******************************************************************************/
int32_t initializeBMP( uint8_t* i2c_status_flag )
{
    uint8_t returnval; 
	i2c_status_flag = 0;

    returnval = i2cBatchRead( BMP_SLAVE_ADDRESS7, BMP_REG_COEF_CALIB_ADD, g_i2cRxBuf, 22 );
    
	if( returnval == 0 )
		  return 0;

    // parameters AC1-AC6
	AC1 =  (g_i2cRxBuf[0] <<8) | g_i2cRxBuf[1];
	AC2 =  (g_i2cRxBuf[2] <<8) | g_i2cRxBuf[3];
	AC3 =  (g_i2cRxBuf[4] <<8) | g_i2cRxBuf[5];
	AC4 =  (g_i2cRxBuf[6] <<8) | g_i2cRxBuf[7];
	AC5 =  (g_i2cRxBuf[8] <<8) | g_i2cRxBuf[9];
	AC6 = (g_i2cRxBuf[10] <<8) | g_i2cRxBuf[11];
	// parameters B1, B2
	B1 =  (g_i2cRxBuf[12] <<8) | g_i2cRxBuf[13];
	B2 =  (g_i2cRxBuf[14] <<8) | g_i2cRxBuf[15];
	// parameters MB, MC, MD
	MB =  (g_i2cRxBuf[16] <<8) | g_i2cRxBuf[17];
	MC =  (g_i2cRxBuf[18] <<8) | g_i2cRxBuf[19];
	MD =  (g_i2cRxBuf[20] <<8) | g_i2cRxBuf[21];
	
	*i2c_status_flag = 1;
	return 1;
}


/*******************************************************************************
* Function Name  : requestBMP_UT
* Input          : None
* Output         : uint8_t* i2cBuf
* Return         : 1 if success, 0 if fail
* Description    : Request temperature data from the BMP085 pressure sensor
*******************************************************************************/
int32_t requestBMP_UT( )
{
    uint8_t returnval;
    
    g_i2cTxBuf[0] = BMP_REG_CTL_ADDRESS;
	g_i2cTxBuf[1] = BMP_REG_CTL_TEMPERATURE;

	returnval = i2cBatchWrite( BMP_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
 
    return returnval;

}
	

/*******************************************************************************
* Function Name  : requestBMP_UP
* Input          : None
* Output         : uint8_t* i2cBuf
* Return         : 1 if success, 0 if fail
* Description    : Request pressure data from the BMP085 pressure sensor
*******************************************************************************/
int32_t requestBMP_UP( uint8_t oss)
{
    uint8_t returnval;
    
    g_i2cTxBuf[0] = BMP_REG_CTL_ADDRESS;

	switch( oss )
     {
        case 0 : 	g_i2cTxBuf[1] = BMP_REG_CTL_PRESSURE_0;
					break;
        case 1 : 	g_i2cTxBuf[1] = BMP_REG_CTL_PRESSURE_1;
					break;
        case 2 : 	g_i2cTxBuf[1] = BMP_REG_CTL_PRESSURE_2;
					break;
        case 3 : 	g_i2cTxBuf[1] = BMP_REG_CTL_PRESSURE_3;
					break;
        default : 	g_i2cTxBuf[1] = BMP_REG_CTL_PRESSURE_0;
     }
	

	returnval = i2cBatchWrite( BMP_SLAVE_ADDRESS7, g_i2cTxBuf, 2 );
 	//DELAY_US(15);

    return returnval;

}


	
/*******************************************************************************
* Function Name  : getBMPTemperatureData
* Input          : None
* Output         : uint8_t* i2cBuf
* Return         : 1 if success, 0 if fail
* Description    : Gets the temperature from the BMP085 pressure sensor
*******************************************************************************/
int32_t getBMPTemperatureData(uint8_t* i2c_status_flag)
{
    uint8_t returnval;
	int x1, x2, x3, b3, b5, b6, p;
	unsigned long b4, b7;

	i2c_status_flag = 0;
    returnval = i2cBatchRead( BMP_SLAVE_ADDRESS7, BMP_REG_RESULT_ADDRESS, g_i2cRxBuf, 2 );

	if( returnval == 0 )
		  return 0;

	UT = (g_i2cRxBuf[0] << 8) | (g_i2cRxBuf[0]);

	//calculate true temperature
	x1 = ((long)UT - AC6) * AC5 >> 15;
	x2 = ((long) MC << 11) / (x1 + MD);
	b5 = x1 + x2;
	temperature = (b5 + 8) >> 4;

	*i2c_status_flag = 1;
    return returnval;
}



/*******************************************************************************
* Function Name  : getBMPPressureData
* Input          : None
* Output         : uint8_t* i2cBuf
* Return         : 1 if success, 0 if fail
* Description    : Gets the pressure from the BMP085 pressure sensor
*******************************************************************************/
int32_t getBMPPressureData()
{
    uint8_t returnval;
	long x1, x2, x3, b3, b5, b6, p;
	unsigned long b4, b7;

	returnval = i2cBatchRead( BMP_SLAVE_ADDRESS7, BMP_REG_RESULT_ADDRESS, g_i2cRxBuf, 3 );

	UP = (((long)g_i2cRxBuf[0]<<16) | ((long)g_i2cRxBuf[1]<<8) | ((long)g_i2cRxBuf[2])) >>(8-oversampling_setting);

  	//calculate true temperature
	x1 = ((long)UT - AC6) * AC5 >> 15;
	x2 = ((long) MC << 11) / (x1 + MD);
	b5 = x1 + x2;
  	//calculate true pressure
  	b6 = b5 - 4000;
  	x1 = (B2 * (b6 * b6 >> 12)) >> 11; 
  	x2 = AC2 * b6 >> 11;
  	x3 = x1 + x2;
  	b3 = (((int32_t) AC1 * 4 + x3)<<oversampling_setting + 2) >> 2;
  	x1 = AC3 * b6 >> 13;
  	x2 = (B1 * (b6 * b6 >> 12)) >> 16;
  	x3 = ((x1 + x2) + 2) >> 2;
  	b4 = (AC4 * (uint32_t) (x3 + 32768)) >> 15;
  	b7 = ((uint32_t) UP - b3) * (50000 >> oversampling_setting);
  	p = b7 < 0x80000000 ? (b7 * 2) / b4 : (b7 / b4) * 2;

  	x1 = (p >> 8) * (p >> 8);
  	x1 = (x1 * 3038) >> 16;
  	x2 = (-7357 * p) >> 16;
  	pressure = p + ((x1 + x2 + 3791) >> 4);


    return returnval;
}
