/* ------------------------------------------------------------------------------
  File: DSP_i2c.c
  Author: CH Robotics
  Version: 1.0
  
  Description: Functions for I2C module.
------------------------------------------------------------------------------ */ 

#include "DSP2833x_Device.h"
#include "DSP2833x_Examples.h"
#include "DSP_I2C.h"
//#include "UM6_usart.h"
//#include "UM6_startup.h"
//#include "CHR_delays.h"

// Buffers for storing i2c data
uint8_t g_i2cTxBuf[I2C_TX_BUFSIZE];
uint8_t g_i2cRxBuf[I2C_RX_BUFSIZE];
uint8_t g_i2cBytesToTransmit;
uint8_t g_i2cBytesToReceive;
uint8_t g_i2cReadPrelude;
uint8_t g_i2cTxPtr;
uint8_t g_i2cRxPtr;
uint8_t g_i2cBusy;
uint8_t g_i2cBusError;
uint8_t g_i2cDirection;
uint8_t g_i2cCurrentSlaveAddress;
uint8_t* i2c_status_flag;


/*******************************************************************************
* Function Name  : i2cBatchWrite
* Input          : uint8_t address7, uint8_t* txBuffer, uint8_t bytesToWrite
* Output         : uint8_t* status_flag
* Return         : 1 if success, 0 if fail
* Description    : Writes a pre-defined number of bytes (bytesToWrite) stored
				  in (txBuffer) into the slave addressed by (address7) address.						 
*******************************************************************************/
uint8_t i2cBatchWrite( uint8_t address7, uint8_t* txBuffer, uint8_t bytesToWrite )
{
	int i;
	uint8_t returnval;

 	
 	I2caRegs.I2CSAR = address7;	// I2C slave address register

	I2caRegs.I2CCNT	= bytesToWrite;				// Enviar 1 byte 
	I2caRegs.I2CMDR.all = 0x6E20;				// Master-transmitter, Start, Stop
	 
	for( i = 0; i < bytesToWrite; i++ )		// Send data bytes
	{
		I2caRegs.I2CDXR = txBuffer[i];			// Carrega dado no buffer do DSP
		while(I2caRegs.I2CSTR.bit.XRDY == 0);	// Aguarda fim da transmissão
	}

	while(I2caRegs.I2CSTR.bit.SCD == 0);		// Aguarda Stop condition
	I2caRegs.I2CSTR.bit.SCD = 1;				// Clear Stop condition flag

	returnval = I2caRegs.I2CSTR.bit.NACK;		// 0: ACK, 1: NACK
	if (returnval == 1)	return 0;
	 
	return 1;
}


/*******************************************************************************
* Function Name  : i2cBatchRead
* Input          : uint8_t address7, uint8_t device_start_address, 
				   uint8_t bytesToRead 
* Output         : uint8_t* rxBuffer
* Return         : 1 if success, 0 if fail
* Description    : Reads a pre-defined number of bytes (bytesToRead) stored
				  in (rxBuffer) started in the register (device_start_address) 
				  from the slave addressed by (address7) address.
*******************************************************************************/
uint8_t i2cBatchRead( uint8_t address7, uint8_t device_start_address, uint8_t* rxBuffer, uint8_t bytesToRead )
{
	int i, kk;
	uint8_t returnval;
	Uint32 timeout;
 	
	timeout = CpuTimer0Regs.TIM.all;

 	I2caRegs.I2CSAR = address7;					// I2C slave address register
	I2caRegs.I2CCNT	= 1;						// Enviar 1 byte
	// Send start address for read
	I2caRegs.I2CDXR = device_start_address;		// Endereço do registrador
	I2caRegs.I2CMDR.all = 0x6620;				// Master-transmitter, Start, No_Stop

	while(I2caRegs.I2CSTR.bit.ARDY == 0);		// 1 = a previous cycle has completed (wait for access ready condition)

	//while(I2caRegs.I2CSTR.bit.XRDY == 0);		// Aguarda fim da transmissão

	returnval = I2caRegs.I2CSTR.bit.NACK;		// 0: ACK, 1: NACK
	if (returnval == 1)	return 0;

	 // Send new start condition and initiate read
	I2caRegs.I2CCNT	= bytesToRead;				// Enviar 1 byte 
	I2caRegs.I2CMDR.all = 0x6C20;				// Master-receiver, Start, Stop after all bytes trans.
	
/*
	for( i = 0; i < bytesToRead; i++ )
	{
		flag = 0;
		while( (CpuTimer0Regs.TIM.all-timeout < 150000) && (flag == 0) )
		{
			if(I2caRegs.I2CSTR.bit.RRDY == 1)
			{
				rxBuffer[i] = I2caRegs.I2CDRR;			// Lê dado do buffer do DSP
				flag = 1;
			}
		}
	}
*/

	for( i = 0; i < bytesToRead; i++ )
	{		
		//while(I2caRegs.I2CSTR.bit.RRDY == 0 );	// Aguarda dado ficar disponível no registrador 
		
		// debug
		kk = 0;
		while(I2caRegs.I2CSTR.bit.RRDY == 0 )
		{	
			if(kk > 5000)
				GpioDataRegs.GPASET.bit.GPIO6 = 1;
			kk++;
		}	
		// debug

		rxBuffer[i] = I2caRegs.I2CDRR;			// Lê dado do buffer do DSP
	}
	 
	while(I2caRegs.I2CSTR.bit.SCD == 0);		// Aguarda Stop condition
	I2caRegs.I2CSTR.bit.SCD = 1;

	return 1;
}


void Gpio_select_I2C(void)
{
	EALLOW;
	GpioCtrlRegs.GPBMUX1.bit.GPIO32 = 1;	// GPIO32 = I2C - SDA
	GpioCtrlRegs.GPBMUX1.bit.GPIO33 = 1;	// GPIO33 = I2C - SCL

	GpioCtrlRegs.GPBPUD.bit.GPIO32 = 0;    // Enable pull-up for GPIO32 (SDAA)
	GpioCtrlRegs.GPBPUD.bit.GPIO33 = 0;	   // Enable pull-up for GPIO33 (SCLA)

	GpioCtrlRegs.GPBQSEL1.bit.GPIO32 = 3;  // Asynch input GPIO32 (SDAA)
    GpioCtrlRegs.GPBQSEL1.bit.GPIO33 = 3;  // Asynch input GPIO33 (SCLA)
	 
	GpioCtrlRegs.GPBDIR.bit.GPIO32 = 0;		// GPIO32 (SDAA) as input
	GpioCtrlRegs.GPBDIR.bit.GPIO33 = 0; 	// GPIO33 (SCLA) as input
	EDIS;
}  


/*******************************************************************************
* Function Name  : i2cBatchRead
* Input          : uint8_t address7, uint8_t device_start_address, 
				   uint8_t bytesToRead 
* Output         : uint8_t* rxBuffer
* Return         : 1 if success, 0 if fail
* Description    : Reads a pre-defined number of bytes (bytesToRead) stored
				  in (rxBuffer) started in the register (device_start_address) 
				  from the slave addressed by (address7) address.
*******************************************************************************/
void I2C_Read( I2C_RawSensorData* i2c_data, unsigned char* g_sciTxBuf )
{

	// Início da string
	g_sciTxBuf[0] = 'A';

	// Solicita dados de pressão barométrica - BMP085
	requestBMP_UP(oversampling_setting);
	DELAY_US(5);

	getITGData();
	DELAY_US(5);		
	i2c_data->gyro_temperature = ((g_i2cRxBuf[0] << 8) | g_i2cRxBuf[1]);
	i2c_data->W_x = ((g_i2cRxBuf[2] << 8) | g_i2cRxBuf[3]);	// Wx
	i2c_data->W_y = ((g_i2cRxBuf[4] << 8) | g_i2cRxBuf[5]);	// Wy
	i2c_data->W_z = ((g_i2cRxBuf[6] << 8) | g_i2cRxBuf[7]);	// Wz
	i2c_data->new_gyro_data = 1;
	// Preenche vetor SCI_TX com dados do girômetro
	g_sciTxBuf[1] = g_i2cRxBuf[0];	// T_high
	g_sciTxBuf[2] = g_i2cRxBuf[1];	// T_low
	g_sciTxBuf[3] = g_i2cRxBuf[2];	// Wx_high
	g_sciTxBuf[4] = g_i2cRxBuf[3];	// Wx_low
	g_sciTxBuf[5] = g_i2cRxBuf[4];	// Wy_high
	g_sciTxBuf[6] = g_i2cRxBuf[5];	// Wy_low
	g_sciTxBuf[7] = g_i2cRxBuf[6];	// Wz_high
	g_sciTxBuf[8] = g_i2cRxBuf[7];	// Wz_low
	
	getADXLData( );
	DELAY_US(5);
	i2c_data->A_x = ((g_i2cRxBuf[1] << 8) | g_i2cRxBuf[0]);	// Ax
	i2c_data->A_y = ((g_i2cRxBuf[3] << 8) | g_i2cRxBuf[2]);	// Ay
	i2c_data->A_z = ((g_i2cRxBuf[5] << 8) | g_i2cRxBuf[4]);	// Az
	i2c_data->new_accel_data = 1;
	// Preenche vetor SCI_TX com dados do acelerômetro
	g_sciTxBuf[9] = g_i2cRxBuf[1];	// Ax_high
	g_sciTxBuf[10] = g_i2cRxBuf[0];	// Ax_low
	g_sciTxBuf[11] = g_i2cRxBuf[3];	// Ay_high
	g_sciTxBuf[12] = g_i2cRxBuf[2];	// Ay_low
	g_sciTxBuf[13] = g_i2cRxBuf[5];	// Az_high
	g_sciTxBuf[14] = g_i2cRxBuf[4];	// Az_low

	getHMCData( );
	DELAY_US(5);
	i2c_data->H_x = ((g_i2cRxBuf[0] << 8) | g_i2cRxBuf[1]);	// Hx
	i2c_data->H_y = ((g_i2cRxBuf[2] << 8) | g_i2cRxBuf[3]);	// Hy
	i2c_data->H_z = ((g_i2cRxBuf[4] << 8) | g_i2cRxBuf[5]);	// Hz
	i2c_data->new_mag_data = 1;
	// Preenche vetor SCI_TX com dados do magnetômetro
	g_sciTxBuf[15] = g_i2cRxBuf[0];	// Mx_high
	g_sciTxBuf[16] = g_i2cRxBuf[1];	// Mx_low
	g_sciTxBuf[17] = g_i2cRxBuf[2];	// My_high
	g_sciTxBuf[18] = g_i2cRxBuf[3];	// My_low
	g_sciTxBuf[19] = g_i2cRxBuf[4];	// Mz_high
	g_sciTxBuf[20] = g_i2cRxBuf[5];	// Mz_low

	getHSCData();
	DELAY_US(5);
	i2c_data->diff_press = ((g_i2cRxBuf[0] << 8) | g_i2cRxBuf[1]);
	i2c_data->new_diff_press_data = 1;
	// Preenche vetor SCI_TX com dados do sensor de pressâo dinâmica
	g_sciTxBuf[21] = (g_i2cRxBuf[0] && 0x3F);	// diff_press_high, 0x3F = 0011-1111b para mascarar os bits de status 
	g_sciTxBuf[22] = g_i2cRxBuf[1];	// diff_press_low


	pressure = getBMPPressureData();	// Realiza leitura no barômetro BMP085
	i2c_data->abs_press = pressure;
	i2c_data->new_abs_press_data = 1;
	// Preenche vetor SCI_TX com dados do sensor de pressâo dinâmica
	g_sciTxBuf[23] = (uint8_t)( (pressure && 0xFF000000) >> 24 );	// diff_press(24:31)
	g_sciTxBuf[24] = (uint8_t)( (pressure && 0x00FF0000) >> 16 );	// diff_press(16:23)
	g_sciTxBuf[25] = (uint8_t)( (pressure && 0x0000FF00) >> 8  );	// diff_press(8:15)
	g_sciTxBuf[26] = (uint8_t)(pressure && 0x000000FF);				// diff_press(0:7)

	// Dados do GPS convertidos para o referencial do veículo
	// Velocidades lineares
	g_sciTxBuf[27] = 0x00;	// U_high
	g_sciTxBuf[28] = 0x00;	// U_low
	g_sciTxBuf[29] = 0x00;	// V_high
	g_sciTxBuf[30] = 0x00;	// V_low
	g_sciTxBuf[31] = 0x00;	// W_high
	g_sciTxBuf[32] = 0x00;	// W_low
	// Acelerações lineares
	g_sciTxBuf[33] = 0x00;	// U_dot_high
	g_sciTxBuf[34] = 0x00;	// U_dot_low
	g_sciTxBuf[35] = 0x00;	// V_dot_high
	g_sciTxBuf[36] = 0x00;	// V_dot_low
	g_sciTxBuf[37] = 0x00;	// W_dot_high
	g_sciTxBuf[38] = 0x00;	// W_dot_low


//	g_sciTxBuf[27] = 0xF0 >> 8;	// high byte
//	g_sciTxBuf[28] = 0x0F & 0x00FF;	// low byte

	// Encerra string com:
//	g_sciTxBuf[29] = 'Z';	// Letra 'Z'
//	g_sciTxBuf[30] = '\n';	// Nova linha
//	g_sciTxBuf[31] = '\r';	// Retorno

}


/*******************************************************************************
* Function Name  : I2C_Read
* Input          : none
* Output         : I2C_RawSensorData* i2c_data
* Return         : 1 if success, 0 if fail
* Description    : Reads all data from the sensors which are connected to the 
				   I2C bus.
*******************************************************************************/
void I2C_InitSensors()
{

	DELAY_US(5);
	initializeBMP(i2c_status_flag );

	DELAY_US(5);
	initializeITG(i2c_status_flag );		// Initialises gyrometer
	DELAY_US(5);
	initializeADXL(i2c_status_flag );	// Initialises accelerometer
	DELAY_US(5);
	initializeHMC(i2c_status_flag );		// Initialises magnetometer
	DELAY_US(5);

}

//===========================================================================
// End of SourceCode.
//===========================================================================
