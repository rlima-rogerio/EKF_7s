//############################################################################
//
// File:   		ekf_init.c
// Version:		0.1
//
// Description:	Function implementations of EKF.
//
//############################################################################
// Author: Rogério Lima
// Release Date: July 2012
//############################################################################

#include "ekf_types.h"
#include "ekf.h"
#include "platform_sensor_adapter.h"
#include <math.h>

// Declarar estas variáveis no programa "main()"
// Data structures for holding sensor data and estimated states.
//RawSensorData SensorData;
//AHRS_state_data StateData;

// ---------------------------------------------------------------------------
// Function Name  : EKF_Init
// Input          : None
// Output         : Pre-initialized state estimate structure
// Return         : None
// Description    : Fills an AHRS_states structure with zero initial values.
// ---------------------------------------------------------------------------

void Initialization( AHRS_state_data* estimated_states )
{
	float phi_, the_, psi_, cos_phi;
	float Ax, Ay, Az, q0, q1, q2, q3;
	float Hx, Hy, Hz, H1, H2;

	// Accel	 
	Ax = estimated_states->accel_x;
	Ay = estimated_states->accel_y;
	Az = estimated_states->accel_z;
	// Gyro
	Hx = estimated_states->mag_x;
	Hy = estimated_states->mag_y;
	Hz = estimated_states->mag_z;
	// H1 and H2 calculations
	phi_ = atan2(Ay,Az);
	cos_phi = cos(phi_);
	the_ = atan2(-Ax*cos_phi,Az);

	H1 = Hx*cos(the_) + Hy*sin(phi_)*sin(the_) + Hz*cos(phi_)*sin(the_);
	H2 = Hy*cos(phi_) - Hz*sin(phi_);

	psi_ = atan2(-H2,H1);

	q0 = ( cos(phi_/2)*cos(the_/2)*cos(psi_/2) + sin(phi_/2)*sin(the_/2)*sin(psi_/2) );
	q1 = ( sin(phi_/2)*cos(the_/2)*cos(psi_/2) - cos(phi_/2)*sin(the_/2)*sin(psi_/2) );
	q2 = ( cos(phi_/2)*sin(the_/2)*cos(psi_/2) + sin(phi_/2)*cos(the_/2)*sin(psi_/2) );
	q3 = ( cos(phi_/2)*cos(the_/2)*sin(psi_/2) - sin(phi_/2)*sin(the_/2)*cos(psi_/2) );

	 estimated_states->phi = phi_;
	 estimated_states->theta = the_;
	 estimated_states->psi = psi_;
	 
	 estimated_states->phi_dot = 0.0;
	 estimated_states->theta_dot = 0.0;
	 estimated_states->psi_dot = 0.0;

	 estimated_states->bias_p = 0.0;
	 estimated_states->bias_q = 0.0;
	 estimated_states->bias_r = 0.0;

	 estimated_states->accel_var = ACCEL_VARIANCE;
	 estimated_states->gyro_var = GYRO_VARIANCE;
	 estimated_states->gyro_bias_var = GYRO_BIAS_VARIANCE;
	 estimated_states->mag_var = MAGNETO_VARIANCE;
	 estimated_states->GPS_var = GPS_VARIANCE;

	 

	mat_create_identity( &estimated_states->P, 7, 7 );	// Error covariance matrix
	estimated_states->P.data[0][0] = 10;
	estimated_states->P.data[1][1] = 10;
	estimated_states->P.data[2][2] = 10;
	estimated_states->P.data[3][3] = 10;
	//mat_print(&estimated_states->P);
	
	mat_zero( &estimated_states->Q, 6, 6 );	// Process covariance matrix
	mat_zero( &estimated_states->R, 4, 4 );	// Measurement covariance matrix
		  
	// Process covariance matrix
	estimated_states->Q.data[0][0] = estimated_states->gyro_var;
	estimated_states->Q.data[1][1] = estimated_states->gyro_var;
	estimated_states->Q.data[2][2] = estimated_states->gyro_var;
	estimated_states->Q.data[3][3] = estimated_states->gyro_bias_var;
	estimated_states->Q.data[4][4] = estimated_states->gyro_bias_var;
	estimated_states->Q.data[5][5] = estimated_states->gyro_bias_var;

	/*	TBD	
	estimated_states->R.data[0][0] = estimated_states->process_var*0.00001;
	estimated_states->R.data[1][1] = estimated_states->process_var*0.00001;
	estimated_states->R.data[2][2] = estimated_states->process_var*0.00001;
	estimated_states->R.data[3][3] = estimated_states->process_var*0.00001;
	*/
	 
	// Quaternions initialization
	estimated_states->qib.a = q0;
	estimated_states->qib.b = q1;
	estimated_states->qib.c = q2;
	estimated_states->qib.d = q3;
	 
	// R_phi_theta
	mat_zero( &estimated_states->R_phi_theta, 12, 12 );
	estimated_states->R_phi_theta.data[0][0] = estimated_states->accel_var;
	estimated_states->R_phi_theta.data[1][1] = estimated_states->accel_var;
	estimated_states->R_phi_theta.data[2][2] = estimated_states->accel_var;
	estimated_states->R_phi_theta.data[3][3] = 2*estimated_states->GPS_var;
	estimated_states->R_phi_theta.data[4][4] = 2*estimated_states->GPS_var;
	estimated_states->R_phi_theta.data[5][5] = 2*estimated_states->GPS_var;
	estimated_states->R_phi_theta.data[6][6] = estimated_states->GPS_var;
	estimated_states->R_phi_theta.data[7][7] = estimated_states->GPS_var;
	estimated_states->R_phi_theta.data[8][8] = estimated_states->GPS_var;
	estimated_states->R_phi_theta.data[9][9] = estimated_states->gyro_var;
	estimated_states->R_phi_theta.data[10][10] = estimated_states->gyro_var;
	estimated_states->R_phi_theta.data[11][11] = estimated_states->gyro_var;
	// R_psi
	mat_zero( &estimated_states->R_psi, 3, 3 );
	estimated_states->R_psi.data[0][0] = estimated_states->mag_var;
	estimated_states->R_psi.data[1][1] = estimated_states->mag_var;
	estimated_states->R_psi.data[2][2] = estimated_states->mag_var;

	//CopyConfigArrayToStates();	 
}



/*******************************************************************************
* Function Name  : ConvertRawSensorData
* Input          : RawSensorData* sensor_data
* Output         : AHRS_state_data* estimated_states
* Return         : None
* Description    : 

Converts the raw sensor data in sensor_data to actual data (angular rates, 
acceleration in gravities, etc. and stores in state_data.  Also performs
calibration functions.
						  
*******************************************************************************/
extern void ConvertRawSensorData( AHRS_state_data* estimated_states, RawSensorData* sensor_data )
{
	float aux_mag_x, aux_mag_y, aux_mag_z;
	float scaleFactor_SI;				// Scale factor for Soft-Iron correction
	float theta_SI;					// Rotation angle for Soft-Iron correction
	float rotMx, rotMy, rotMxCorr;	// Auxilary variables for Soft-Iron correction
	float gps_ground_speed_kph, gps_heading_rad, V_N, V_E, V_D;
	float sin_phi, cos_phi, sin_the, cos_the, sin_psi, cos_psi;


	sin_phi = sin(DEG2RAD*estimated_states->phi);
	cos_phi = cos(DEG2RAD*estimated_states->phi);
	sin_the = sin(DEG2RAD*estimated_states->theta);
	cos_the = cos(DEG2RAD*estimated_states->theta);
	sin_psi = sin(DEG2RAD*estimated_states->psi);
	cos_psi = cos(DEG2RAD*estimated_states->psi);

	// Soft-Iron parameters
	//		theta: 0.7243
    //		scaleFactor: 1.2538
	theta_SI = 0.7243;
	scaleFactor_SI = 1.2538;

	// Converts accel count unit to the physical quantity units
	estimated_states->accel_x = (float)sensor_data->accel_x*ACCEL_SCALE_FACTOR*(-9.81);	
	estimated_states->accel_y = (float)sensor_data->accel_y*ACCEL_SCALE_FACTOR*(-9.81);
	estimated_states->accel_z = (float)sensor_data->accel_z*ACCEL_SCALE_FACTOR*(-9.81);

	// Converts gyro count unit to the physical quantity units
	estimated_states->gyro_x = (float)sensor_data->gyro_x*GYRO_SCALE_FACTOR_RAD;
	estimated_states->gyro_y = (float)sensor_data->gyro_y*GYRO_SCALE_FACTOR_RAD;
	estimated_states->gyro_z = (float)sensor_data->gyro_z*GYRO_SCALE_FACTOR_RAD;

	// Converts magneto count unit to the physical quantity units
	aux_mag_x = (float)sensor_data->mag_x*MAG_SCALE_FACTOR;	
	aux_mag_y = (float)sensor_data->mag_z*MAG_SCALE_FACTOR;	// Eixo-y trocado com o
	aux_mag_z = (float)sensor_data->mag_y*MAG_SCALE_FACTOR;	// eixo-z
	// Hard-Iron Correction for magnetometers
	aux_mag_x = aux_mag_x - 0.0909;
	aux_mag_y = aux_mag_y - 0.0697;

	// Soft-Iron Correction for magnetometers
    rotMx = aux_mag_x*cos(theta_SI) + aux_mag_y*sin(theta_SI);
    rotMy = aux_mag_y*cos(theta_SI) - aux_mag_x*sin(theta_SI);
	// Rotation matrix correction
    rotMxCorr = rotMx/scaleFactor_SI;
    // rotate back to original position
    estimated_states->mag_x = rotMxCorr*cos(-theta_SI) + rotMy*sin(-theta_SI);	
    estimated_states->mag_y = rotMy*cos(-theta_SI) - rotMxCorr*sin(-theta_SI);	
	estimated_states->mag_z = aux_mag_z;

	// GPS data should be updated only if there is new GPS message
	if (sensor_data->new_GPS_data)
	{
		sensor_data->new_GPS_data = 0; // this variable is set in Process_GPS();

		estimated_states->GPS_h = (float)sensor_data->GPS_altitude;

		gps_ground_speed_kph = (float)sensor_data->GPS_speed;
		gps_heading_rad = (float)sensor_data->GPS_course*DEG2RAD;

		V_N = (float)KM2M*gps_ground_speed_kph*cos(gps_heading_rad);
		V_E = (float)KM2M*gps_ground_speed_kph*sin(gps_heading_rad);
		V_D = (float)(estimated_states->GPS_h - estimated_states->GPS_h_ant)/estimated_states->Ts;

		estimated_states->U = cos_psi*cos_the*V_N + sin_psi*cos_the*V_E - sin_the*V_D;
		estimated_states->V = (-sin_psi*cos_phi + cos_psi*sin_the*sin_phi)*V_N + (cos_psi*cos_phi + sin_psi*sin_the*sin_phi)*V_E + cos_the*sin_phi*V_D;
		estimated_states->W = (sin_psi*sin_phi + cos_psi*sin_the*cos_phi)*V_N + (-cos_psi*sin_phi + sin_psi*sin_the*cos_phi)*V_E + cos_the*cos_phi*V_D;

		estimated_states->U_dot = (estimated_states->U - estimated_states->U_ant)/estimated_states->Ts;
		estimated_states->V_dot = (estimated_states->V - estimated_states->V_ant)/estimated_states->Ts;
		estimated_states->W_dot = (estimated_states->W - estimated_states->W_ant)/estimated_states->Ts;

		// Update past variables
		estimated_states->GPS_h_ant = estimated_states->GPS_h;
		estimated_states->U_ant = estimated_states->U;
		estimated_states->V_ant = estimated_states->V;
		estimated_states->W_ant = estimated_states->W;
	}

}



/*******************************************************************************
* Function Name  : FillSensorDataArray
* Input          : I2C_Struct* i2c_array
* Output         : RawSensorData* sensor_data
* Return         : None
* Description    : 

Gathers data from sensors through I2C bus and copy them into the RawSensorData
structure.
						  
*******************************************************************************/
extern void FillSensorDataStruct( I2C_RawSensorData* i2c_array, struct gps_data_translated* gps_data, RawSensorData* sensor_data )
{
	// Copy accel data from I2C struct to sensor data struct.
	sensor_data->accel_x = i2c_array->A_x;
	sensor_data->accel_y = i2c_array->A_y;
	sensor_data->accel_z = i2c_array->A_z;

	// Copy gyro data from I2C struct to sensor data struct.
	sensor_data->gyro_x = i2c_array->W_x;
	sensor_data->gyro_y = i2c_array->W_y;
	sensor_data->gyro_z = i2c_array->W_z;

	// Copy accel data from I2C struct to sensor data struct.
	sensor_data->mag_x = i2c_array->H_x;
	sensor_data->mag_y = i2c_array->H_y;
	sensor_data->mag_z = i2c_array->H_z;

	// Copy GPS data from gps data struct to sensor data struct.
	sensor_data->GPS_speed = gps_data->Speed;
	sensor_data->GPS_course = gps_data->Course;
	sensor_data->GPS_altitude = gps_data->Altitude;
	sensor_data->new_GPS_data = gps_data->GpsMessageReady;

}


extern void Fill_SCI_Array( AHRS_state_data* states, unsigned char* g_sciTxBuf )
{
	long phi_long, the_long, psi_long;
	long bias_p_long, bias_q_long, bias_r_long;

	// PREENCHE STRING
	phi_long = (long)(states->phi*1000);
	the_long = (long)(states->theta*1000);
	psi_long = (long)(states->psi*1000);
	bias_p_long = (long)(states->bias_p*100000);
	bias_q_long = (long)(states->bias_q*100000);
	bias_r_long = (long)(states->bias_r*100000);
	// roll angle: phi
	g_sciTxBuf[39] = ( (phi_long & 0xFF000000) >> 24 );	// diff_press(24:31)
	g_sciTxBuf[40] = ( (phi_long & 0x00FF0000) >> 16 );	// diff_press(16:23)
	g_sciTxBuf[41] = ( (phi_long & 0x0000FF00) >> 8  );	// diff_press(8:15)
	g_sciTxBuf[42] = (phi_long & 0x000000FF);				// diff_press(0:7)
	// roll angle: theta
	g_sciTxBuf[43] = ( (the_long & 0xFF000000) >> 24 );	// diff_press(24:31)
	g_sciTxBuf[44] = ( (the_long & 0x00FF0000) >> 16 );	// diff_press(16:23)
	g_sciTxBuf[45] = ( (the_long & 0x0000FF00) >> 8  );	// diff_press(8:15)
	g_sciTxBuf[46] = (the_long & 0x000000FF);				// diff_press(0:7)
	// roll angle: psi
	g_sciTxBuf[47] = ( (psi_long & 0xFF000000) >> 24 );	// diff_press(24:31)
	g_sciTxBuf[48] = ( (psi_long & 0x00FF0000) >> 16 );	// diff_press(16:23)
	g_sciTxBuf[49] = ( (psi_long & 0x0000FF00) >> 8  );	// diff_press(8:15)
	g_sciTxBuf[50] = (psi_long & 0x000000FF);				// diff_press(0:7)
	// x-axis gyrometer bias: bias_p
	g_sciTxBuf[51] = ( (bias_p_long & 0xFF000000) >> 24 );	// diff_press(24:31)
	g_sciTxBuf[52] = ( (bias_p_long & 0x00FF0000) >> 16 );	// diff_press(16:23)
	g_sciTxBuf[53] = ( (bias_p_long & 0x0000FF00) >> 8  );	// diff_press(8:15)
	g_sciTxBuf[54] = (bias_p_long & 0x000000FF);				// diff_press(0:7)
	// y-axis gyrometer bias: bias_q
	g_sciTxBuf[55] = ( (bias_q_long & 0xFF000000) >> 24 );	// diff_press(24:31)
	g_sciTxBuf[56] = ( (bias_q_long & 0x00FF0000) >> 16 );	// diff_press(16:23)
	g_sciTxBuf[57] = ( (bias_q_long & 0x0000FF00) >> 8  );	// diff_press(8:15)
	g_sciTxBuf[58] = (bias_q_long & 0x000000FF);				// diff_press(0:7)
	// z-axis gyrometer bias: bias_r
	g_sciTxBuf[59] = ( (bias_r_long & 0xFF000000) >> 24 );	// diff_press(24:31)
	g_sciTxBuf[60] = ( (bias_r_long & 0x00FF0000) >> 16 );	// diff_press(16:23)
	g_sciTxBuf[61] = ( (bias_r_long & 0x0000FF00) >> 8  );	// diff_press(8:15)
	g_sciTxBuf[62] = (bias_r_long & 0x000000FF);				// diff_press(0:7)

	g_sciTxBuf[63] = 0xF0 >> 8;	// high byte
	g_sciTxBuf[64] = 0x0F & 0x00FF;	// low byte

	// Encerra string com:
	g_sciTxBuf[65] = 'Z';	// Letra 'Z'
	g_sciTxBuf[66] = '\n';	// Nova linha
	g_sciTxBuf[67] = '\r';	// Retorno
}





extern void EKF_Estimate_States( AHRS_state_data* states )
{
	Prediction( states );	// Predict states
	Correction( states );	// Correct states
}
