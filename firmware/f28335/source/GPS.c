// nmea_translator.c : main project file.
#include "GPS.h"
#include "nmea_translator.h"

//char GpsMessageReady = 0;
char gps_in[200];// = {"$GPGGA,184450.000,1954.3925,S,440437.10,W,2,5,1.03,902,M,55.2,M,,*76"};		// messenge received from GPS
char line[80];
char gps_in_flag = 1;
extern struct gps_data_translated gps_data;
extern float gps_speed, gps_heading;

    // Abrir arquivo contendo mensagens do GPS
	// Separar mensagem que começa com $ e termina com * + 2 caracteres(check)
	// Esperar por caracteres <CR><LF que de fato terminam a mensagem

	// Conferir sequencia GP no 2 e 3 digitos
	// Descobrir tipo da mensagem no 4, 5, 6 digitos (ex: GGA)

	// For each kind of messanges use property translate rules


	// DATA NEEDED BY VANT
	// GGA:
	// -> Time
	// -> Latitude
	// -> Latitude sector
	// -> Longitude
	// -> Longitude sector
	// -> Altitude above sea level

	// GLL
	// VTG
	// -> Speed over ground
	// -> Course over ground
	// -> Speed over ground



int Process_GPS (struct gps_data_translated* gps_dat)
{
	int flag_ok = 1;
	int num_lines = 0;

	// Colocar aqui a função dinâmica dentro de um FOR para ir construindo as 
	// linhas das mensagens GPS. Se houver apenas uma linha, o FOR é executado
	// apenas uma vez...
	for (num_lines=0; num_lines<2; num_lines++){
		flag_ok &= get_line(line, gps_in);
		translate_msg(line, gps_dat);
	}
	print_serial_gps (gps_dat);

	// Indicates a if there is (1) or not (0) a new GPS message.
	gps_dat->GpsMessageReady = 1;

//	gps_speed = gps_dat->Speed;
//	gps_heading = gps_dat->Course;

	return flag_ok;
}


void Init_GPS()
{

}

/*
char Read_Byte_RS232()
{
	char *byte = 0;

	sciBatchRead( byte, 1 );
	return *byte;
}

void Transmit_Byte_RS232(char *byte)
{

	sciBatchWrite( byte, 1 );
}


void Wait_for_char_RS232(char c)
{
	char *byte = 0;
	
	while (*byte != c){
		sciBatchRead( byte, 1 );
	}
}


// Read one messange until a new line is fouded.
int RS232_gets(char* line, int max)
{
	int i = -1;
		
	if (max == 0) return NULL;
	do{
		i++;
		line[i] = Read_Byte_RS232();		
	} while (i != max || line[i]=='\0' || line[i]=='\n');
	
	return i; 
}*/


// Receive the GPS line and check the header
// Separar mensagem que começa com $ e termina com * + 2 caracteres(checksum)
// Esperar por caracteres <CR><LF que de fato terminam a mensagem
// Check if the sequence started witch "GP" on 2 and 3 character
int get_line(char* line, char* msg_in)
{
	int j, exitLoop;
	char check;
//	char msg_check[2];
	static int h = 0;
	static int num_lines = 0;
	static char state = 's';

	exitLoop = 1;
	check = 0;
	
	if(h >= 160 || num_lines >= 2)	
		h = 0;

	while (exitLoop && h<160)
	{
		switch (state){
			// start state - looking for '$'
			case 's':	
					{
						j = 0;
						if (msg_in[h++] == '$')	state = 'p';
						break;
					}
			// in progress state of reading
			case 'p':	
					{
						if (msg_in[h] == '*')
						{
							state = 'e';
							j++;
							line[j] = '\n';
							num_lines++;
							// GPS message checksum
							//msg_check[0] = msg_in[h+1];
							//msg_check[1] = msg_in[h+2];
						}else
						{
							line[j] = msg_in[h];
							check = check ^ line[j];
							j++;
							h++;
						}
						
						break;
					}
			// exit FOR loop
			case 'e':
					{
						state = 's';
						exitLoop = 0;

						if(num_lines >= 2)	num_lines = 0;
						//GpsMessageReady = 1;
					break;
					}
		} // end-switch
	} //end-while

}
	

/*	Wait_for_char_RS232('$');
	if (RS232_gets(line, 80) != NULL){
		if(line[0] == '$' && line[1] == 'G' && line[2] == 'P'){
			p = strchr (line, '*');		// look for *
			if (p == NULL) return 0;
			*p = '\0';					// finish the string at *  
			return 1;					// line is ok
		}
	}
	return 0;
}
*/
