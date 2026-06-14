#ifndef APPLICATION_IO_FUNCTION_H
	#define APPLICATION_IO_FUNCTION_H

void SCIA_TX(char* vec, int qtd);
void SCIA_TX_String(char *str);
//char SCIA_Read_Byte();
char sciBatchWrite( unsigned char* txBuffer, unsigned char bytesToWrite );

#ifdef ___SPI_8BITS
void SPI_TX(char* vec, int qtd);
#endif
#ifdef ___SPI_16BITS
void SPI_TX(Uint16* vec, int qtd);
#endif 
void SPI_TX_String(char *str);

#endif // APPLICATION_IO_FUNCTION_H 
