#ifndef GUMSTIX_H
	#define GUMSTIX_H

#include "DSP_I2C.h"
#include "ekf_types.h"
#include "nmea_translator.h"

// Gumstix variables
extern char gtx_msg_ind_in;			// Variable to index Gumstix_Message_in
extern char gtx_msg_ind_out;		// Variable to index Gumstix_Message_out
extern char Gumstix_Message_in[80];
extern char Gumstix_Message_out[80];

typedef struct __packet_header{
//  int16 id;
  int32 messageCount;
  int32 DSP_timer;
}packet_header;

typedef struct __Gumstix_data_packet_out{
  packet_header header;
  int32 roll;
  int32 pitch;
  int32 yaw;
  int16 accel_x;
  int16 accel_y;
  int16 accel_z;
  int16 gyro_x;
  int16 gyro_y;
  int16 gyro_z;
  int16 mag_x;
  int16 mag_y;
  int16 mag_z;
  int16 abs_press;
  int16 diff_press;
  int16 GPS_hour;
  int16 GPS_min;
  int16 GPS_sec;
  int16 GPS_Lat_deg;
  int32 GPS_Lat_min;
  int16 GPS_Lon_deg;
  int32 GPS_Lon_min;
  int16 GPS_Altitude;
  int32 GPS_SpeedOverGround;
  int16 GPS_Course;
  int16 GPS_PosFix;
  int16 GPS_NoSV;
  int16 GPS_HDOP;
  int16 GPS_NewMessageFlag;
  int16 Checksum;

} Gumxtix_data_packet_out;


// Gumstix functions
void SPI_Gumstix( AHRS_state_data* ekf_states, I2C_RawSensorData* i2c_dat, struct gps_data_translated* gps_dat);

#endif  // GUMSTIX_H 
