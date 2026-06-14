#include "Application_Hardware_&_System_Initialization.h"


void Gpio_select(void)
{
	EALLOW;
	GpioCtrlRegs.GPAMUX1.all = 0;			// GPIO15 ... GPIO0 = General Puropse I/O
	GpioCtrlRegs.GPAMUX2.all = 0;			// GPIO31 ... GPIO16 = General Purpose I/O
	
	// ************************************************************************
	// SCI-A I/O config
	// ------------------------------------------------------------------------
	GpioCtrlRegs.GPAMUX2.bit.GPIO28 = 1;	// SCIRXDA
	GpioCtrlRegs.GPAMUX2.bit.GPIO29 = 1;	// SCITXDA	
	// ************************************************************************

	
	// ************************************************************************
	// SPI-A I/O config
	// ------------------------------------------------------------------------
	/* Enable internal pull-up for the selected pins */
	// Pull-ups can be enabled or disabled by the user.  
	// This will enable the pullups for the specified pins.
	// Comment out other unwanted lines.

    GpioCtrlRegs.GPAPUD.bit.GPIO16 = 0;   // Enable pull-up on GPIO16 (SPISIMOA)
    GpioCtrlRegs.GPAPUD.bit.GPIO17 = 0;   // Enable pull-up on GPIO17 (SPISOMIA)
    GpioCtrlRegs.GPAPUD.bit.GPIO18 = 0;   // Enable pull-up on GPIO18 (SPICLKA)
    GpioCtrlRegs.GPAPUD.bit.GPIO19 = 0;   // Enable pull-up on GPIO19 (SPISTEA)

	/* Set qualification for selected pins to asynch only */
	// This will select asynch (no qualification) for the selected pins.
	// Comment out other unwanted lines.

    GpioCtrlRegs.GPAQSEL2.bit.GPIO16 = 3; // Asynch input GPIO16 (SPISIMOA)
    GpioCtrlRegs.GPAQSEL2.bit.GPIO17 = 3; // Asynch input GPIO17 (SPISOMIA)
    GpioCtrlRegs.GPAQSEL2.bit.GPIO18 = 3; // Asynch input GPIO18 (SPICLKA)
    GpioCtrlRegs.GPAQSEL2.bit.GPIO19 = 3; // Asynch input GPIO19 (SPISTEA)
    
	/* Configure SPI-A pins using GPIO regs*/
	// This specifies which of the possible GPIO pins will be SPI functional pins.
	// Comment out other unwanted lines.

    GpioCtrlRegs.GPAMUX2.bit.GPIO16 = 1; // Configure GPIO16 as SPISIMOA
    GpioCtrlRegs.GPAMUX2.bit.GPIO17 = 1; // Configure GPIO17 as SPISOMIA
    GpioCtrlRegs.GPAMUX2.bit.GPIO18 = 1; // Configure GPIO18 as SPICLKA
	GpioCtrlRegs.GPAMUX2.bit.GPIO19 = 1; // Configure GPIO19 as SPISTEA
//	GpioCtrlRegs.GPADIR.bit.GPIO19 = 1;
//	GpioDataRegs.GPASET.bit.GPIO19 = 1;
	// ************************************************************************


	// ************************************************************************
	// I2C-A I/O config
	// ------------------------------------------------------------------------
	GpioCtrlRegs.GPBMUX1.bit.GPIO32 = 1;	// GPIO32 = I2C - SDA
	GpioCtrlRegs.GPBMUX1.bit.GPIO33 = 1;	// GPIO33 = I2C - SCL

	GpioCtrlRegs.GPBPUD.bit.GPIO32 = 0;    	// Enable pull-up for GPIO32 (SDAA)
	GpioCtrlRegs.GPBPUD.bit.GPIO33 = 0;	   	// Enable pull-up for GPIO33 (SCLA)

	GpioCtrlRegs.GPBQSEL1.bit.GPIO32 = 3;  	// Asynch input GPIO32 (SDAA)
    GpioCtrlRegs.GPBQSEL1.bit.GPIO33 = 3;  	// Asynch input GPIO33 (SCLA)
	 
	GpioCtrlRegs.GPBDIR.bit.GPIO32 = 0;		// GPIO32 (SDAA) as input
	GpioCtrlRegs.GPBDIR.bit.GPIO33 = 0; 	// GPIO33 (SCLA) as input
	// ************************************************************************


	// ************************************************************************
	// XINT1 I/O config
	// ------------------------------------------------------------------------
	// Make GPIO23 the input source for XINT1
	GpioCtrlRegs.GPAPUD.bit.GPIO23 = 0;   // Enable pull-up on GPIO23 
   	GpioCtrlRegs.GPAMUX2.bit.GPIO23 = 0;  // GPIO23 = GPIO23
   	GpioCtrlRegs.GPADIR.bit.GPIO23 = 0;   // GPIO23 = input
   	GpioIntRegs.GPIOXINT1SEL.all = 23;    // XINT1 connected to GPIO23
	// ************************************************************************


	// ************************************************************************
	// XINT2 I/O config
	// ------------------------------------------------------------------------
	// Make GPIO20 the input source for XINT2
	GpioCtrlRegs.GPAPUD.bit.GPIO20 = 0;   // Enable pull-up on GPIO20 
   	GpioCtrlRegs.GPAMUX2.bit.GPIO20 = 0;  // GPIO20 = GPIO20
   	GpioCtrlRegs.GPADIR.bit.GPIO20 = 0;   // GPIO20 = input
   	GpioIntRegs.GPIOXINT2SEL.all = 20;    // XINT2 connected to GPIO20
	// ************************************************************************

	// ************************************************************************
	// GPIO06 I/O config
	// ------------------------------------------------------------------------
	// GPIO set for output to generate an output signal for GPS timing
	GpioCtrlRegs.GPAMUX1.bit.GPIO6 = 0;		// GPIO06 = General Purpose I/O
	GpioCtrlRegs.GPADIR.bit.GPIO6 = 1;		// Output: Buzzer at GPIO06
	// ************************************************************************

	
	/*	
	GpioCtrlRegs.GPBMUX1.all = 0;			// GPIO47 ... GPIO32 = General Purpose I/O
	GpioCtrlRegs.GPBMUX2.all = 0;			// GPIO63 ... GPIO48 = General Purpose I/O
	GpioCtrlRegs.GPCMUX1.all = 0;			// GPIO79 ... GPIO64 = General Purpose I/O
	GpioCtrlRegs.GPCMUX2.all = 0;			// GPIO87 ... GPIO80 = General Purpose I/O
	 
	GpioCtrlRegs.GPADIR.all = 0;
	GpioCtrlRegs.GPADIR.bit.GPIO9 = 1;		// peripheral explorer: LED LD1 at GPIO9
	GpioCtrlRegs.GPADIR.bit.GPIO11 = 1;		// peripheral explorer: LED LD2 at GPIO11

	GpioCtrlRegs.GPBDIR.all = 0;			// GPIO63-32 as inputs
	GpioCtrlRegs.GPBDIR.bit.GPIO34 = 1;	// peripheral explorer: LED LD3 at GPIO34
	GpioCtrlRegs.GPBDIR.bit.GPIO49 = 1; // peripheral explorer: LED LD4 at GPIO49

	GpioCtrlRegs.GPCDIR.all = 0;			// GPIO87-64 as inputs
	*/
	EDIS;
} 

void SCIA_init()
{    
   	SciaRegs.SCICCR.all =0x0007;   	// 1 stop bit,  No loopback 
                                   	// No parity,8 char bits,
                                   	// async mode, idle-line protocol
	SciaRegs.SCICTL1.all =0x0003;  	// enable TX, RX, internal SCICLK, 
                                   	// Disable RX ERR, SLEEP, TXWAKE
	
	// SYSCLOCKOUT = 150MHz; LSPCLK = 1/4 = 37.5 MHz
	// BRR = (LSPCLK / (9600 x 8)) -1
	// BRR = 487  gives 9605 Baud
	// BRR = 121  gives 38422 Baud
	// BRR =  40  gives 114329 Baud
	SciaRegs.SCIHBAUD    = 40 >> 8;		// Highbyte
	SciaRegs.SCILBAUD    = 40 & 0x00FF;	// Lowbyte

	SciaRegs.SCICTL2.bit.TXINTENA = 1; 		// disable SCI-A Tx-ISR buffer
	SciaRegs.SCICTL2.bit.RXBKINTENA = 1; 	// disable SCI_A Rx-ISR buffer

//	SciaRegs.SCIFFTX.all = 0xC060;	// bit 15 = 1 : relinquish from Reset
									// bit 14 = 1 : Enable FIFO
									// bit 6 = 1 :  CLR TXFFINT-Flag
									// bit 5 = 1 :  enable TX FIFO match
									// bit 4-0 :  TX-ISR, if TX FIFO is 0(empty) 
	SciaRegs.SCIFFCT.all = 0x0000;	// Set FIFO transfer delay to 0
	
	SciaRegs.SCIFFRX.all = 0xE070;	// Rx interrupt level = 16

	SciaRegs.SCICTL1.all = 0x0023;	// Relinquish SCI from Reset 
}  


//########################## SPI_INITIALIZATION ##############################
// SPI-A initialization
void SPIA_init()
{    
	//InitSpiaGpio();

	// Initialize SPI FIFO registers
	SpiaRegs.SPICCR.bit.SPISWRESET = 0; 	// Reset SPI

	// SPICCR: SPI-A Configuration Control Register
	SpiaRegs.SPICCR.bit.SPICHAR = 0x7;		// 8-bit character
	SpiaRegs.SPICCR.bit.CLKPOLARITY = 1;	// falling edge data transfer
//	SpiaRegs.SPICCR.bit.SPISWRESET = 0;		// SPI flags reset

	// SPICTL: SPI-A Operation Control Register
	SpiaRegs.SPICTL.all = 0;
	SpiaRegs.SPICTL.bit.SPIINTENA = 1;		// disable interrupt
	SpiaRegs.SPICTL.bit.TALK = 1;			// transmission enabled
	SpiaRegs.SPICTL.bit.MASTER_SLAVE = 0;	// slave
	SpiaRegs.SPICTL.bit.CLK_PHASE = 0;		// no clock delay
	SpiaRegs.SPICTL.bit.OVERRUNINTENA = 0;	// disable overrun interrupt

	// SPISTS: SPI-A Status Register
	SpiaRegs.SPISTS.all=0x0000;
//	SpiaRegs.SPISTS.bit.OVERRUN_FLAG

	// SPIFFTX: SPI-A FIFO Transmit Register
	SpiaRegs.SPIFFTX.all = 0;				// reset TX FIFO
	SpiaRegs.SPIFFTX.bit.TXFFIL = 0;		// TX-ISR, if TX FIFO is 0(empty)
	SpiaRegs.SPIFFTX.bit.TXFFIENA = 1;		// do not enable TX FIFO interrupt, until there is something to send -- enable interrupt on TX FIFO match
	SpiaRegs.SPIFFTX.bit.TXFFINTCLR = 1;	// clear TXFFINT flag
	SpiaRegs.SPIFFTX.bit.TXFIFO = 0;		// reset TX FIFO (pointer to 0)
	SpiaRegs.SPIFFTX.bit.SPIFFENA = 1;		// enable SPI FIFO Enhancements
	SpiaRegs.SPIFFTX.bit.SPIRST = 1;		// resumes SPI FIFO for transmit and receive
 
	// SPIFFRX: SPI-A FIFO Receive Register
	SpiaRegs.SPIFFRX.all = 0;				// reset RX FIFO
	SpiaRegs.SPIFFRX.bit.RXFFIL = 16;		// RX-ISR, if RX FIFO is 16(full)
	SpiaRegs.SPIFFRX.bit.RXFFIENA = 1;		// enable interrupt on RX FIFO match
	SpiaRegs.SPIFFRX.bit.RXFFINTCLR = 1;	// clear RXFFINT flag
	SpiaRegs.SPIFFRX.bit.RXFIFORESET = 1;	// reset RX FIFO (pointer to 0)
	SpiaRegs.SPIFFRX.bit.RXFFOVFCLR = 1;	// clear RXFFOVF flag

	// SPIFFCT: SPI-A FIFO Control Register
  	SpiaRegs.SPIFFCT.all=0x00;				// set FIFO transmit delay to 0

	// SPIPRI: SPI-A Priority Control Register
	SpiaRegs.SPIPRI.bit.FREE = 1;			// Halts due emulation don't stop transmission
	SpiaRegs.SPIPRI.bit.SOFT = 1;			// of bytes or FIFOs

	SpiaRegs.SPICCR.bit.SPISWRESET = 1;		// enable SPI 

	SpiaRegs.SPIFFTX.bit.SPIRST = 0; 		// reset the TX & RX Buffers
	SpiaRegs.SPIFFTX.bit.SPIRST = 1;

	SpiaRegs.SPIFFTX.bit.TXFIFO=1;			// re-enable TX FIFO operation
//	SpiaRegs.SPIFFRX.bit.RXFIFORESET=1;		// re-enable RX FIFO operation

}
//########################## SPI_INITIALIZATION ##############################


void I2CA_init(void)
{
	I2caRegs.I2CMDR.bit.IRS = 0;	// Reset the I2C module
	
	// I2C Prescale Register
	I2caRegs.I2CPSC.all = 14;		// Internal I2C module clock = SYSCLK/(PSC +1)
								    // = 10 MHz
								    
	I2caRegs.I2CCLKL = 45;			// Tmaster = (PSC +1)[ICCL + 5 + ICCH + 5] / 150MHz
	I2caRegs.I2CCLKH = 45;			// Tmaster =  15 [ICCL + ICCH + 10] / 150 MHz 
									// d = 5  for IPSC >1
									
									// for I2C 10 kHz:
									// Tmaster = 100 탎 * 150 MHz / 15 = 1000 = (ICCL + ICCH +10)  
									// ICCL + ICCH = 990
									// ICCL = ICH = 990/2 = 495

									// for I2C 50 kHz:
									// Tmaster = 20 탎 * 150 MHz / 15 = 200 = (ICCL + ICCH +10)  
									// ICCL + ICCH = 190
									// ICCL = ICH = 190/2 = 95

									// for I2C 100 kHz:
									// Tmaster = 10 탎 * 150 MHz / 15 = 100 = (ICCL + ICCH +10)  
									// ICCL + ICCH = 90
									// ICCL = ICH = 90/2 = 45	

									// for I2C 400 kHz:
									// Tmaster = 2.5 탎 * 150 MHz / 15 = 25 = (ICCL + ICCH +10)  
									// ICCL + ICCH = 15
									// ICCL = 10
									// ICH = 5

	I2caRegs.I2CMDR.bit.IRS = 1;	// Take I2C out of reset
}

void Setup_ePWM1A(void)
{
	EPwm1Regs.TBCTL.bit.CLKDIV =  4;	// CLKDIV = 4 		(0x0100) /16
	EPwm1Regs.TBCTL.bit.HSPCLKDIV = 2;	// HSPCLKDIV = 2	(0x0001) /2
										// CLKDIV*HSPCLKDIV -> Divided by 32
	EPwm1Regs.TBCTL.bit.CTRMODE = 0;	// up mode

	EPwm1Regs.AQCTLA.all = 0x0008;		// set ePWM1A on CTR = PRD

	EPwm1Regs.TBPRD = 46875;			// timer period for 50 Hz

//	EPwm1Regs.CMPA.half.CMPA = EPwm1Regs.TBPRD / 2;	// 50% duty cycle first
	
	EPwm1Regs.ETSEL.all = 0;
	EPwm1Regs.ETSEL.bit.INTEN = 0;		// interrupt disable for ePWM1 (enable at Timer0 ISR)
	EPwm1Regs.ETSEL.bit.INTSEL = 2;		// interrupt on CTR = PRD
	EPwm1Regs.ETPS.bit.INTPRD = 1;		// interrupt on first event
	
} 
