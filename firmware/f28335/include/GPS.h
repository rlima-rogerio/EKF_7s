#ifndef GPS_H
	#define GPS_H

#include "nmea_translator.h"

int Process_GPS(struct gps_data_translated* gps_dat);
void Init_GPS();
char Read_Byte_RS232();
void Transmit_Byte_RS232(char *byte);
void Wait_for_char_RS232(char c);
// Read one messange until a new line is fouded.
int RS232_gets(char* line, int max);
int get_line(char* line, char* msg_in);


#endif // GPS_H
