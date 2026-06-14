#ifndef PLATFORM_SENSOR_ADAPTER_H
#define PLATFORM_SENSOR_ADAPTER_H

#include "DSP_I2C.h"
#include "ekf_types.h"
#include "nmea_translator.h"

/*
 * Copies platform sensor packets into the EKF raw sensor structure.
 *
 * Inputs:
 *   i2c_array - latest I2C IMU and magnetometer readings.
 *   gps_dat - latest translated GPS fields.
 *   sensor_data - destination raw sensor structure.
 *
 * Outputs:
 *   sensor_data - merged raw sensor packet for EKF conversion.
 *
 * Return:
 *   None.
 */
void FillSensorDataStruct(I2C_RawSensorData *i2c_array,
                          struct gps_data_translated *gps_dat,
                          RawSensorData *sensor_data);

/*
 * Packs EKF output into the legacy SCI transmit buffer.
 *
 * Inputs:
 *   states - estimated attitude and gyro bias.
 *   g_sciTxBuf - destination transmit buffer.
 *
 * Outputs:
 *   g_sciTxBuf - encoded telemetry frame.
 *
 * Return:
 *   None.
 */
void Fill_SCI_Array(AHRS_state_data *states, unsigned char *g_sciTxBuf);

#endif
