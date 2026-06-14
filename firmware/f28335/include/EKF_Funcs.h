//############################################################################
//
// File:   		EKF_Funcs.h
// Version:		0.1
//
// Description:	Preprocessor definitions and function declarations for EKF 
//				calculations.
//
//############################################################################
// Author: Rogério Lima
// Release Date: July 2012
//############################################################################

#include "DSP_I2C.h"
#include "Tradutor_NMEA.h"

// Function declarations

/*
 * Initializes covariance, noise matrices and the initial quaternion.
 * Inputs: estimated_states contains the latest accel/mag samples.
 * Outputs: estimated_states receives initialized EKF state and matrices.
 * Return: none.
 */
extern void Initialization( AHRS_state_data* estimated_states );

// EKF prediction functions
/*
 * Runs the EKF prediction step.
 * Inputs: estimated_states has current state, gyro rates and sample time.
 * Outputs: estimated_states receives propagated quaternion and covariance.
 * Return: none.
 */
extern void Prediction( AHRS_state_data* estimated_states);

/*
 * Computes the 7x7 state transition Jacobian.
 * Inputs: estimated_states has quaternion, gyro rates, bias and Ts.
 * Outputs: stm receives the state transition matrix F.
 * Return: none.
 */
extern void StateTransitionMatrix(AHRS_state_data* estimated_states, fMatrix* stm);

/*
 * Propagates the a priori covariance P = FPF plus LQL.
 * Inputs: estimated_states has P and Q; F is the transition matrix.
 * Outputs: estimated_states receives the propagated covariance P.
 * Return: none.
 */
extern void apriori_Covariance(AHRS_state_data* estimated_states, fMatrix* F);

/*
 * Propagates the a priori quaternion estimate.
 * Inputs: estimated_states has quaternion, gyro rates, bias and Ts.
 * Outputs: estimated_states receives the propagated quaternion state.
 * Return: none.
 */
extern void apriori_Estimate(AHRS_state_data* estimated_states);

// EKF correction functions
/*
 * Runs the EKF correction step using accel, magnetometer and quat norm.
 * Inputs: estimated_states has predicted state and latest sensor samples.
 * Outputs: estimated_states receives corrected state, bias and covariance.
 * Return: none.
 */
extern void Correction( AHRS_state_data* estimated_states);

/*
 * Computes the measurement Jacobian for Euler angles and quaternion norm.
 * Inputs: estimated_states has current quaternion estimate.
 * Outputs: H receives the 4x7 measurement matrix.
 * Return: none.
 */
extern void H_Matrix(AHRS_state_data* estimated_states, fMatrix* H);

// General functions
/*
 * Runs one complete EKF cycle: prediction followed by correction.
 * Inputs: states has current EKF state and latest converted samples.
 * Outputs: states receives the updated EKF estimate.
 * Return: none.
 */
extern void EKF_Estimate_States( AHRS_state_data* states );

// General functions
//void EKF_Init( AHRS_state_data* estimated_states );
//void EKF_InitFromSensors( AHRS_state_data* estimated_states, RawSensorData* sensor_data );
//void EKF_EstimateStates( AHRS_state_data* estimated_states, RawSensorData* sensor_data );
//void EKF_Predict( AHRS_state_data* estimated_states, RawSensorData* sensor_data );
//void EKF_Update( AHRS_state_data* estimated_states, RawSensorData* sensor_data );
//void EKF_Correction( fMatrix* C, float sensor_data, float sensor_hat, float sensor_covariance, AHRS_state_data* estimated_states, int sensor_type );

/*
 * Converts raw sensor counts and GPS data to physical units used by the EKF.
 * Inputs: estimated_states provides attitude for velocity transforms; sensor_data has raw values.
 * Outputs: estimated_states receives converted accel, gyro, mag, body velocity and derivatives.
 * Return: none.
 */
extern void ConvertRawSensorData( AHRS_state_data* estimated_states, RawSensorData* sensor_data );

/*
 * Copies platform sensor packets into the EKF raw sensor structure.
 * Inputs: i2c_array has IMU/magnetometer readings; gps_dat has translated GPS fields.
 * Outputs: sensor_data receives the merged raw sensor packet.
 * Return: none.
 */
extern void FillSensorDataStruct( I2C_RawSensorData* i2c_array, struct gps_data_translated* gps_dat, RawSensorData* sensor_data  );

/*
 * Converts quaternion attitude to Euler angles in degrees.
 * Inputs: estimated_states has current quaternion estimate.
 * Outputs: estimated_states receives phi, theta and psi.
 * Return: none.
 */
extern void compute_euler_angles( AHRS_state_data* estimated_states );

/*
 * Packs EKF output into the legacy SCI transmit buffer.
 * Inputs: states has estimated attitude and gyro bias; g_sciTxBuf is the destination buffer.
 * Outputs: g_sciTxBuf receives the encoded telemetry frame.
 * Return: none.
 */
extern void Fill_SCI_Array( AHRS_state_data* states, unsigned char* g_sciTxBuf );

