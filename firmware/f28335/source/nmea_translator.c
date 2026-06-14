#include "nmea_translator.h"

// For each kind of messanges use property translate rules
void translate_msg (char* line, struct gps_data_translated* gps_data)
{
	char header[10];
	char msgtype;

	strcpy_len(header, line, 2, 3);				// get the header eliminating the $GP -> position should be 2 instead of originally 3
	msgtype = get_NMEA_type(header);
	switch (msgtype){
		case GGA:	translate_GGA( line, gps_data);
					break;

		//case GSA:	translate_GSA( gps_in, gps_data);
		//			break;

		//case GSV:	translate_GSV( gps_in, gps_data);
		//			break;

		//case RMC:	translate_RMC( gps_in, gps_data);
		//			break;

		case VTG:	translate_VTG( line, gps_data);
					break;

		//case GLL:	translate_GLL( gps_in, gps_data);
		//			break;

		//case ZDA:	translate_ZDA( gps_in, gps_data);
		//			break;
	}		
}


enum NMEA_type get_NMEA_type(char * str)
{
	if (!strcmp(str, "GGA")) return GGA; 
	if (!strcmp(str, "GSA")) return GSA; 
	if (!strcmp(str, "GSV")) return GSV; 
	if (!strcmp(str, "RMC")) return RMC; 
	if (!strcmp(str, "VTG")) return VTG; 
	if (!strcmp(str, "GLL")) return GLL; 
	if (!strcmp(str, "ZDA")) return ZDA;
	return FAIL;
}

void translate_GGA( char* line, struct gps_data_translated* gps_data)
{
	char token[20];
	char aux[20];
	float faux;
	int end;
	int start = 0;
	char flag;
	char estate = 0;
	
	while (estate != 10){
		end = str_split(line, start, ',', &flag);
		strcpy_len(token, line, start, end);
		if (flag) break;		 
				
		switch (estate){
			case 0:		// Ignore message's type
						break;

			case 1:		// gets the time [hhmmss.ss]
						if (end != 0)
						{
							strcpy_len(aux, token, 0, 2);	// get hour [(hh)mmss.ss]
							gps_data->hour = atoi(aux);
							strcpy_len(aux, token, 2, 2);	// get min [hh(mm)ss.ss]
							gps_data->min = atoi(aux);
							strcpy_len(aux, token, 4, 4);	// get sec [hhmm(ss.ss)]
							faux = CvtStF (aux);
							gps_data->sec = faux;
							break;
						}else	// empty field
						{
							gps_data->hour = 0;
							gps_data->min = 0;
							gps_data->sec = 0.0;
							break;
						}


			case 2:		// gets the latitude [ddmm.mmmm]
						if (end != 0)
						{
							strcpy_len(aux, token, 0, 2);	// get degree [(dd)mm.mmmm]
							gps_data->Latitude_degree = atoi(aux);
							strcpy_len(aux, token, 2, 9);	// get minuts [dd(mm.mmmm)]
							faux = CvtStF (aux);
							gps_data->Latitude_min = faux;
							break;
						}else	// empty field
						{
							gps_data->Latitude_degree = 0;
							gps_data->Latitude_min = 0.0;
							break;
						}

			case 3:		// gets the latitude's sector [char]
						if (end != 0)
						{
							gps_data->Lat_sector = token[0];
							break;
						}else
						{
							gps_data->Lat_sector = 0;
							break;
						}

			case 4:		// gets the longitude [dddmm.mmmm]
						if (end != 0)
						{
							strcpy_len(aux, token, 0, 3);	// get degree [(ddd)mm.mmmm]
							gps_data->Longitude_degree = atoi(aux);
							strcpy_len(aux, token, 3, 9);	// get minuts [ddd(mm.mmmm)]
							faux = CvtStF (aux);
							gps_data->Longitude_min = faux;
							break;
						}else
						{
							gps_data->Longitude_degree = 0;
							gps_data->Longitude_min = 0.0;
							break;
						}

			case 5:		// gets the longitude's sector [char]
						if (end != 0)
						{
							gps_data->Long_sector = token[0];
							break;
						}else
						{
							gps_data->Long_sector = 0;
							break;
						}

			case 6:		// gets GPS quality indicator [char]
						if (end != 0)
						{
							gps_data->Position_Fix_Status = token[0];
							break;
						}else
						{
							gps_data->Position_Fix_Status = 0;
							break;
						}

			case 7:		// gets Number of SVs used in position estimation [char char]
						if (end != 0)
						{
							strcpy_len(aux, token, 0, 2);	// get number of sat. used [char char]
							gps_data->NoSV = atoi(aux);
							break;
						}else
						{
							gps_data->NoSV = 0;
							break;
						}

			case 8:		// gets HDOP [char]
						if (end != 0)
						{
							faux = CvtStF (token);
							gps_data->HDOP = faux;
							break;
						}else
						{
							gps_data->HDOP = 0.0;
							break;
						}

			case 9:		// gets Altitude above mean sea level
						if (end != 0)
						{
							faux = CvtStF (token);
							gps_data->Altitude = faux;
							break;
						}else
						{
							gps_data->Altitude = 0.0;
							break;
						}
		}
		start = start + end + 1;
		estate++;
	}

// ignore the rest

}


void translate_VTG( char* line, struct gps_data_translated* gps_data)
{
	char token[20];
	char aux[20];
	float faux;
	int end;
	int start = 0;
	char flag;
	char estate = 0;
	
	while (estate != 9){
		end = str_split(line, start, ',', &flag);
		strcpy_len(token, line, start, end);
		if (flag) break;		 
				
		switch (estate){
			case 0:		// Ignore message's type
						break;

			case 1:		// gets course over ground (degrees)
						if (end != 0)
						{
							faux = CvtStF (token);
							gps_data->Course = faux;
							break;
						}else
						{
							gps_data->Course = 0.0;
							break;
						}

			case 2:		// gets T (true) char from true course
						if (end != 0)
						{
							gps_data->Course_type = token[0];
							break;
						}else
						{
							gps_data->Course_type = 0;
							break;
						}

			case 3:		// jump empty field
						break;

			case 4:		// jump M (magnetic) char from magnetic course
						break;

			case 5:		// jump speed over ground (sog) in knots
						break;

			case 6:		// jump N (knots) char from sog				
						break;

			case 7:		// get speed over ground (kph) in km/h
						if (end != 0)
						{
							faux = CvtStF (token);
							gps_data->Speed = faux;
							break;
						}else
						{
							gps_data->Speed = 0.0;
							break;
						}

			case 8:		// get K char from speed over ground in km/h
						if (end != 0)
						{
							gps_data->Speed_unit= token[0];
							break;
						}else
						{
							gps_data->Speed_unit= 0;
							break;
						}

		}
		start = start + end + 1;
		estate++;
	}

// ignore the rest

}


void print_serial_gps (struct gps_data_translated* gps_data)
{
//	printf ("Hora: %d: %d: %d\nAltitude = %f \nVelocidade = %f m/s \nLat = %d* %f\" %c\nLong = %d*  %f\" %c\n", 
//		gps_data->hour, gps_data->min, gps_data->sec, gps_data->Altitude, gps_data->Speed,
//		gps_data->Latitude_degree, gps_data->Latitude_min, gps_data->Lat_sector, 
//		gps_data->Longitude_degree, gps_data->Longitude_min, gps_data->Long_sector);

}


void strcpy_len(char* destination, char* source, unsigned start, unsigned lenght)
{
	memcpy (destination, source + start, lenght);
	destination[lenght] = '\0';
}


double CvtStF (char* str)
{
	// converte string to float
	double inteiro = 0.0; // convert 1st 
	double decimal = 0.0;
	double divisor = 10;
	int i = 0;
	
	// Convert character before point
	while (str[i] != '\0' && str[i] != '.'){
		inteiro = (inteiro * 10) + str[i] - '0';
		i++;
	}
	if (str[i] == '.') i++; 
	while (str[i] != '\0'){
		decimal += (str[i] - '0') / divisor;
		divisor *= 10;
		i++;
	}
	return inteiro + decimal; 
}


// It's similar to strtok
// return the diference between start and the first char c found
// if flag = 1 end of string was found
int str_split(char* str, int start, char c, char *flag)
{
	int i = start;

	*flag = 0;
	while (str[i] != NULL){
		if (str[i] == c) return i - start;
		i++;
	}
	*flag = 1;
	return i - start;
}

