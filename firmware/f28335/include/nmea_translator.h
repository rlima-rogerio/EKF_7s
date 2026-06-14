#ifndef TRADUTOR_NMEA
#define TRADUTOR_NMEA

#include "stdlib.h"
#include "string.h"
#include "stdio.h"

#define NULL 0

struct gps_data_translated {
	int Latitude_degree;
	double Latitude_min;
	char Lat_sector;
	
	int Longitude_degree;
	double Longitude_min;
	char Long_sector;

	double Altitude;
	double Speed;
	char Speed_unit;
	double Course;
	char Course_type;

	char hour;
	char min;
	float sec;

	char Position_Fix_Status;
	char NoSV;
	float HDOP;

	int GpsMessageReady;
};

enum NMEA_type {FAIL, GGA, GSA, GSV, RMC, VTG, GLL, ZDA};


// PROTOTYPES
int get_line(char* line, char* msg_in);
void translate_msg (char* line, struct gps_data_translated* gps_data);
enum NMEA_type get_NMEA_type(char * str);
void translate_GGA( char* line, struct gps_data_translated* gps_data);
void translate_VTG( char* line, struct gps_data_translated* gps_data);
void print_serial_gps (struct gps_data_translated* gps_data);
void strcpy_len(char* destination, char* source, unsigned start, unsigned lenght);
double CvtStF (char* str);
int str_split(char* str, int start, char c, char *flag);


#endif //TRADUTOR_NMEA
