//
//      Lab9_4: TMS320F28335
//      (c) Rogério Lima and Plínio Pereira
//
//###########################################################################
//
// FILE:	app_main.c
// 
// TITLE:	Main function where contain all the functions used to configure
// 			the peripherals.
//
//###########################################################################
//  Ver | dd mmm yyyy | Who  | Description of changes
// =====|=============|======|===============================================
//  3.0 | 08 Jul 2009 | RL PP | adapted for ControlCard28335 @ 20MHz
//  3.1 | 15 Nov 2009 | RL PP | Lab9_4 for F28335 @30MHz and PE revision 5
//###########################################################################
#include "Application_Hardware_&_System_Initialization.h"
#include "Application_Control_Variables.h"
#include "Application_IO_Functions.h"
#include "DSP2833x_Device.h"
#include "DSP2833x_Gpio.h"
#include "DSP2833x_GlobalPrototypes.h"
#include "GPS.h"
#include "ISR.h"
#include "ekf_types.h"
#include "ekf.h"
#include "ekf_quat.h"
#include "ekf_matrix.h"
#include "platform_sensor_adapter.h"
#include "DSP_I2C.h"
#include "Gumstix.h"
#include <string.h>
  
// External Function prototypes
extern void InitSysCtrl(void);
extern void InitPieCtrl(void);
extern void InitPieVectTable(void);
extern void EnableInterrupts();
extern void InitCpuTimers(void);
extern void ConfigCpuTimer(struct CPUTIMER_VARS *, float, float);


// Prototype statements for functions found within this file.
void Escalonador();
	//extern void Gpio_select(void);
	//extern void SCIA_init(void);
	//interrupt void SCIA_TX_isr(void);	 // SCI-A Transmit Interrupt Service
	//interrupt void SCIA_RX_isr(void);	 // SCI-A Receive  Interrupt Service

// Global Variables
char message[] = {"CORO Airplane Solutions\n\r\0"};
char message2[] = {"ok\n\r\0"};
Uint32 Timer0_count_before=0, Timer0_count_after=0, diff=0;		// Timer0 counter
Uint32 idMessage = 0;
char internal_timing = 0;	// 0: external timing - GPS
							// 1: internal timing - DSP

AHRS_state_data states;
RawSensorData sensor_dat;
I2C_RawSensorData i2c_dat;
//struct gps_data_translated gps_dat;
struct gps_data_translated gps_dat;
unsigned char g_sciTxBuf[68];
float gps_speed, gps_heading;
//data_packet dp;


//###########################################################################
//						main code									
//###########################################################################
void main(void)
{
	InitSysCtrl();	// Basic Core Initialization
					// SYSCLK=150MHz, HISPCLK=75MHz, LSPCLK=37.5MHz
	EALLOW;
   		SysCtrlRegs.WDCR = 0x00E8;	// Re-enable the watchdog 
   	EDIS;							// 0x00E8  to disable the Watchdog , Prescaler = 1
   									// 0x00AF  to NOT disable the Watchdog, Prescaler = 64
	
	Gpio_select();	// GPIO9, GPIO11, GPIO34 and GPIO49 as output
					// to 4 LEDs at Peripheral Explorer			
	
	InitPieCtrl();		// default status of PIE; in DSP2833x_PieCtrl.c
	
	InitPieVectTable(); // init PIE vector table; in DSP2833x_PieVect.c
	
	// re-map PIE - entry for SCI-A-TX and SCI-A-RX
	EALLOW;  
   	PieVectTable.SCITXINTA = &SCIA_TX_isr;
	PieVectTable.SCIRXINTA = &SCIA_RX_isr;
	PieVectTable.SPIRXINTA = &SPI_RxFifoIsr;
    PieVectTable.SPITXINTA = &SPI_TxFifoIsr; 
	//PieVectTable.I2CINT1A = &I2C_basic_isr;
	//PieVectTable.I2CINT2A = &I2C_fifo_isr;  
	PieVectTable.XINT1 = &spi_cs_isr;
	PieVectTable.XINT2 = &timing_isr;
	PieVectTable.TINT0 = &cpu_timer0_isr;
	PieVectTable.XINT13 = &cpu_timer1_isr;
	PieVectTable.EPWM1_INT = &ePWM1A_compare_isr;
   	EDIS;    
   		
	InitCpuTimers();		// basic setup CPU Timer0, 1 and 2
	Setup_ePWM1A();			// Basic ePWM1A setup	
   	SCIA_init();  			// Initialize SCI 
   	SPIA_init();			// Initialize SPI
	I2CA_init();			// Initialize I2C
   
	ConfigCpuTimer(&CpuTimer0,150,20100);	// CPU - Timer0 at 20.1 milliseconds
    ConfigCpuTimer(&CpuTimer1,150,5000);	// CPU - Timer1 at 5 milliseconds


	// Enable SPI-A RX Interrupt Group6 interupt 1
	PieCtrlRegs.PIEIER6.bit.INTx1 = 1;
	// Enable SPI-A TX Interrupt Group6 interupt 2
	PieCtrlRegs.PIEIER6.bit.INTx2 = 1;
	// Enable SCI-A RX Interrupt Group9 interupt 1
	PieCtrlRegs.PIEIER9.bit.INTx1 = 1;
    // Enable SCI-A TX Interrupt Group9 interupt 2
	PieCtrlRegs.PIEIER9.bit.INTx2 = 0;
	// Enable I2C-basic Interrupt Group8 interupt 1
	//PieCtrlRegs.PIEIER8.bit.INTx1 = 1;   // i2c - basic  
	// Enable I2C-FIFO Interrupt Group8 interupt 2
	//PieCtrlRegs.PIEIER8.bit.INTx2 = 1;   // i2c - FIFO 
	// Enable GPIO23-SPI_CS External Interrupt (XINT1) Group1 interupt 4 
	PieCtrlRegs.PIEIER1.bit.INTx4 = 1;
	// Enable GPIO20-Timing External Interrupt (XINT2) Group1 interupt 5 
	PieCtrlRegs.PIEIER1.bit.INTx5 = 1;
	// Enable Timer0 Interrupt Group1 interrupt 7
	PieCtrlRegs.PIEIER1.bit.INTx7 = 1;
	// Enable EPWM1A INT in the PIE: Group 3 interrupt 1
   	PieCtrlRegs.PIEIER3.bit.INTx1 = 1;

	// External interrupt XINT1 configuration for spi_cs
	XIntruptRegs.XINT1CR.bit.ENABLE = 1; 	// Enables external interrupt
	XIntruptRegs.XINT1CR.bit.POLARITY = 3; 	// 00 = falling edge (high-to-low transition)
											// 01 = rising edge (low-to-high transition)
											// 10 = falling edge (high-to-low transition)
 											// 11 = rising and falling edge

	// External interrupt XINT2 configuration for timing
	XIntruptRegs.XINT2CR.bit.ENABLE = 1; 	// Enables external interrupt
	XIntruptRegs.XINT2CR.bit.POLARITY = 0; 	// 00 = falling edge (high-to-low transition)
											// 01 = rising edge (low-to-high transition)
											// 10 = falling edge (high-to-low transition)
											// 11 = rising and falling edge
	
	// External interrupt XINT13 configuration for CpuTimer1
	EALLOW;
	XIntruptRegs.XNMICR.bit.ENABLE = 0;	 // Timer1 connected to XINT13
 	XIntruptRegs.XNMICR.bit.SELECT = 0;	 // Disable NMI
	EDIS;


	// Enable group interrupt
	IER |= 0x01;		// enable INT1 for /SPISTE and Timing
	IER |= 0x04;		// enable INT3 for ePWM1
	IER |= 0x20;		// enable INT6 for SPI
	//IER |= 0x80;		// enable INT8 for I2C
	//IER |= 0x100;		// enable INT9 for SCIA-TX and SCIA-RX
    IER |= 0x1000;		// enable INT13 for CPU-Timer 1
    
	// Enable global Interrupts and higher priority real-time debug events:
	EnableInterrupts();
   	ERTM;   // Enable Global realtime interrupt DBGM
   	
//	SCIA_TX_String(message);

	CpuTimer0Regs.TCR.bit.TSS = 0;	// start timer0

	// Initializes all I2C sensors
	I2C_InitSensors();

	// EKF initialization
	Initialization(&states );
	states.Ts = 0.02;

//	dp.header.id = 99;
//	dp.header.messageCount = 0;
//	dp.header.time = 1;
//	dp.vetor[0] = 0xA5;

	Escalonador();
} 	


	
	 


//===========================================================================
// End of SourceCode.
//===========================================================================






void Escalonador ()
{
	while(1)
	{
		EALLOW;
		SysCtrlRegs.WDKEY = 0x55;			// Service watchdog #1
		SysCtrlRegs.WDKEY = 0xAA;			// Service watchdog #2
		EDIS;

//		Waits I2C_Read flag be set to scan all I2C sensors
//		I2CRead_flag = 0;
		Timer0_count_before = CpuTimer0Regs.TIM.all;
		GpioDataRegs.GPACLEAR.bit.GPIO6 = 1;
//		GpioDataRegs.GPASET.bit.GPIO6 = 1;
		if (I2CRead_flag){
			//GpioDataRegs.GPATOGGLE.bit.GPIO6 = 1;
			//I2C_Read( &i2c_dat );
			I2C_Read( &i2c_dat, g_sciTxBuf);
			//GpioDataRegs.GPATOGGLE.bit.GPIO6 = 1;
			I2CRead_flag = 0;

		//	Timer0_count_after = CpuTimer0Regs.TIM.all;	

			// Temporização
		//	if (Timer0_count_after > Timer0_count_before)
		//		diff = Timer0_count_after - Timer0_count_before;
		//	else
		//		diff = Timer0_count_before - Timer0_count_after;
		}

//		Waits for a new message from GPS
//		GpsMessageReady = 1;

		if (GpsMessageReady){
			Process_GPS(&gps_dat);


			// Alterna o estado do pino de saída GPIO6
			//GpioDataRegs.GPATOGGLE.bit.GPIO6 = 1;
//			Timer0_count_after = CpuTimer0Regs.TIM.all;	
//			SCIA_TX_String(message2);
			GpsMessageReady = 0;
//			NewGpsMessage = 1;

			// Temporização
		//	if (Timer0_count_after > Timer0_count_before)
		//		diff = Timer0_count_after - Timer0_count_before;
		//	else
		//		diff = Timer0_count_before - Timer0_count_after;
		}

//		SPI_msg();
//		if (SPI_msg_ind == 31){

//			SPI_RX_Message[3] = 0xAA00;// (char)(Timer0_count_before & 0x000000FF);
//			SPI_RX_Message[2] = 0xBB00;//(char)((Timer0_count_before & 0x0000FF00) >> 8);
//			SPI_RX_Message[1] = 0xCC00;//(char)((Timer0_count_before & 0x00FF0000) >> 16);
//			SPI_RX_Message[0] = 0xDD00;//(char)((Timer0_count_before & 0xFF000000) >> 24);

//			for(c=0;c<16;c++)
//				SpiaRegs.SPITXBUF = a[c];//(c & 0x00FF) << 8;//(SPI_RX_Message[i] << 8) & 0xFF00;// 0xAAAA;//(i & 0x00FF) << 8;// & 0x00FF;	// Write data

//			SPI_msg();
//			SPI_received_ok = 1;
						
//		}

		// Quantificar o tempo gasto pelas rotinas do EKF ...
//		Timer0_count_before = CpuTimer0Regs.TIM.all;
//		GpioDataRegs.GPATOGGLE.bit.GPIO6 = 1;
//		GpioDataRegs.GPASET.bit.GPIO6 = 1;

		FillSensorDataStruct( &i2c_dat, &gps_dat, &sensor_dat );
		ConvertRawSensorData( &states, &sensor_dat);
		EKF_Estimate_States( &states );
		Fill_SCI_Array( &states, g_sciTxBuf );

//		Fill_SPI_RxTx_Buffer( &states, g_sciTxBuf );

		SPI_Gumstix( &states, &i2c_dat, &gps_dat);
//		GpsMessageReady = 0;	// Verificar este problema de sinalizar uma nova msg do GPS...

		//GpioDataRegs.GPATOGGLE.bit.GPIO6 = 1;
//		GpioDataRegs.GPACLEAR.bit.GPIO6 = 1;
		Timer0_count_after = CpuTimer0Regs.TIM.all;
		
		// Temporização
		if (Timer0_count_after > Timer0_count_before)
			diff = Timer0_count_after - Timer0_count_before;
		else
			diff = Timer0_count_before - Timer0_count_after;

		sciBatchWrite( g_sciTxBuf, 68 ); // final da main

//	count++;
		

	}	


}

