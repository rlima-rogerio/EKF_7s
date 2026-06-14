#include "DSP2833x_Device.h"
#include "Application_Control_Variables.h"
#include "Gumstix.h"

char Gumstix_Message_in[80];
char Gumstix_Message_out[80];
//extern Gumxtix_data_packet_out dpo;



void SPI_Gumstix( AHRS_state_data* ekf_states, I2C_RawSensorData* i2c_dat, struct gps_data_translated* gps_dat)
{
	int i, len, checksum, aux[50];

	Gumxtix_data_packet_out dp;

	// Header
//	dp.header.id = 1;
	dp.header.DSP_timer = 0xABCDEF23;
	dp.header.messageCount = idMessage++;
	// Attitude
	dp.roll = (int32)(ekf_states->phi*1000);
	dp.pitch = (int32)(ekf_states->theta*1000);
	dp.yaw = (int32)(ekf_states->psi*1000);
	// Accelerometer
	dp.accel_x = i2c_dat->A_x;
	dp.accel_y = i2c_dat->A_y;
	dp.accel_z = i2c_dat->A_z;
	// Gyrometer
	dp.gyro_x = i2c_dat->W_x;
	dp.gyro_y = i2c_dat->W_y;
	dp.gyro_z = i2c_dat->W_z;
	// Magnetometer
	dp.mag_x = i2c_dat->H_x;
	dp.mag_y = i2c_dat->H_y;
	dp.mag_z = i2c_dat->H_z;
	// Absolute pressure
	dp.abs_press = i2c_dat->abs_press;
	// Differential pressure
	dp.diff_press = i2c_dat->diff_press;
	// GPS data
	// Obs.: all data multiplied by factor 10^x should be divided by the same factor
	//       on the other receiver device to get appropriate values.
	dp.GPS_hour = (int16)gps_dat->hour;						// hour
	dp.GPS_min = (int16)gps_dat->min;						// min
	dp.GPS_sec = (int16)(gps_dat->sec*100);					// sec
	dp.GPS_Lat_deg = (int16)gps_dat->Latitude_degree;		// Latitude [degree]
	dp.GPS_Lat_min = (int32)(gps_dat->Latitude_min*100000);	// Latitude [minutes]
	dp.GPS_Lon_deg = (int16)gps_dat->Longitude_degree;		// Longitude [degree]
	dp.GPS_Lon_min = (int32)(gps_dat->Longitude_min*100000);	// Longitude [minutes]
	dp.GPS_Altitude = (int16)(gps_dat->Altitude*10);			// Altitude
	dp.GPS_SpeedOverGround = (int32)(gps_dat->Speed*1000);	// Speed Over Ground
	dp.GPS_Course = (int16)(gps_dat->Course*100);				// True course (heading)
	dp.GPS_PosFix = (int16)gps_dat->Position_Fix_Status;	// Position Fix Status
	dp.GPS_NoSV = (int16)gps_dat->NoSV;						// Number of Sattelites Used
	dp.GPS_HDOP = (int16)(gps_dat->HDOP*100);					// Horizontal Dilution of Precision
	dp.GPS_NewMessageFlag = gps_dat->GpsMessageReady;		// Message status
 
	memcpy(aux, &dp, 50);

	// ==================================  checksum ==================================  
	checksum = 0;
	len = sizeof(dp) - 1;
	for (i=0; i<len; i++)
	{
		checksum = checksum^aux[i];
	}
	dp.Checksum = checksum;
	// ==================================  checksum ================================== 

	memcpy(Gumstix_Message_out, &dp, 50);

	gps_dat->GpsMessageReady = 0;
}
