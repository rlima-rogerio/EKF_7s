#include "Application_IO_Functions.h"
#include "DSP2833x_Device.h"
#include "Application_Control_Variables.h"
#include <string.h>


char SciTxQtd;				// quantity to be send
char SciTxStatus = 'f';		// can be 'f' - free, or 'b' - busy 	
char *SCI_TX_Message;

#ifdef ___SPI_8BITS
char SPI_RX_Message[16];
#endif
#ifdef ___SPI_16BITS
Uint16 SPI_RX_Message[16];
Uint16 *SPI_TX_Message_W;
#endif

char *SPI_TX_Message_C;
int SpiTxQtd;				// quantity to be send
char SpiTxStatus = 'f';		// can be 'f' - free, 'c' - busy in char mode or 'w' - busy in word mode
char SPI_received_ok = 0;
char SPI_msg_ind = 0;

/*
char SCIA_Read_Byte()
{
	char *byte = 0;
	
	while(SciaRegs.SCIRXST.bit.RXRDY == 0);
	byte = SciaRegs.SCIRXBUF.bit.RXDT;
	
	return *byte;
}
*/



void SCIA_TX(char* vec, int qtd)
{
	if (qtd == 0 || vec == 0) return;
	// wait while SCI_TX is busy
	while (SciTxStatus == 'b'){};
	SciTxStatus = 'b';			// busy
	SCI_TX_Message = vec;
	SciTxQtd = qtd;
	SciaRegs.SCIFFTX.bit.TXFIFOXRESET =1;  // enable TXFIFO
	SciaRegs.SCIFFTX.bit.TXFFINTCLR = 1 ;  // force TX-ISR		
}


void SCIA_TX_String(char *str)
{
	int i;
	char qtd;
	qtd = strlen(str);
	if (qtd == 0 || str == 0) return;
	// wait while SCI_TX is busy
	while (SciTxStatus == 'b'){
		i++;
	}
	SciTxStatus = 'b';			// busy
	SCI_TX_Message = str;
	SciTxQtd = qtd;
	SciaRegs.SCIFFTX.bit.TXFIFOXRESET = 1;  // enable TXFIFO
	SciaRegs.SCIFFTX.bit.TXFFIENA = 1;
	SciaRegs.SCIFFTX.bit.TXFFINTCLR = 1 ;  // force TX-ISR		
}


//===========================================================================
// Send a vector by SPI
// used for SPI in slave mode
#ifdef ___SPI_8BITS
void SPI_TX(char* vec, int qtd)
{
	if (qtd == 0 || vec == 0) return;
	// wait while SPI_TX is busy
	while (SpiTxStatus == 'c'){};
	SpiTxStatus = 'c';			// busy
	SPI_TX_Message_C = vec;
	SpiTxQtd = qtd;
	SpiaRegs.SPIFFTX.bit.TXFIFO =1;   // reenable transmit fifo operation
	// automaticly interrupt will be done because the match. (TXFFIL4-0)		
}
#endif 
#ifdef ___SPI_16BITS
void SPI_TX(Uint16* vec, int qtd)
{
	if (qtd == 0 || vec == 0) return;
	// wait while SPI_TX is busy
	while (SpiTxStatus == 'c' || SpiTxStatus == 'w'){};
	SpiTxStatus = 'w';			// busy
	SPI_TX_Message_W = vec;
	SpiTxQtd = qtd;
	SpiaRegs.SPIFFTX.bit.TXFIFO =1;   // reenable transmit fifo operation
	// automaticly interrupt will be done because the match. (TXFFIL4-0)		
}
#endif 

//===========================================================================
// Send a string by SPI
// Used for SPI in Slave mode
void SPI_TX_String(char *str)
{
	int qtd;
	qtd = strlen(str);
	if (qtd == 0 || str == 0) return;
	// wait while SCI_TX is busy
	while (SpiTxStatus == 'c' || SpiTxStatus == 'w'){};
	SpiTxStatus = 'c';			// busy in char mode
	SPI_TX_Message_C = str;
	SpiTxQtd = qtd;
	SpiaRegs.SPIFFTX.bit.TXFIFO =1;   // reenable transmit fifo operation
	// automaticly interrupt will be done because the match. (TXFFIL4-0)		
}


char sciBatchWrite( unsigned char* txBuffer, unsigned char bytesToWrite )
{
	int i;

	 
	for( i = 0; i < bytesToWrite; i++ )		// Send data bytes
	{
		SciaRegs.SCITXBUF = txBuffer[i];	// Carrega dado no buffer do DSP
		while(SciaRegs.SCICTL2.bit.TXEMPTY == 0);
	}
	 
	return 1;
}
