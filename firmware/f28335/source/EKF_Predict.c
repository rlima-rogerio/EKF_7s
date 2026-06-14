//############################################################################
//
// File:   		EKF_Predict.c
// Version:		0.1
//
// Description:	Implementation of EKF prediction functions.
//
//############################################################################
// Author: Rogério Lima
// Release Date: July 2012
//############################################################################

#include "EKF_Types.h"
#include "EKF_Funcs.h"
#include <math.h>

// EKF prediction step
void Prediction( AHRS_state_data* estimated_states)
{
	fMatrix F;

	// Computes state transition matrix
	StateTransitionMatrix(estimated_states, &F);
	
	// Computes a priori covariance matrix: 
	// P[k]_ = F[k-1]*P[k-1]*F[k-1]' + L[k-1] *Q[k-1]*L[k-1]'
	apriori_Covariance(estimated_states, &F);

	apriori_Estimate(estimated_states);
	// Continuar daqui...

	compute_euler_angles( estimated_states );
	// Quaternion normalization
	quat_norm(&estimated_states->qib);
}

/*******************************************************************************
* Function Name  : StateTransitionMatrix
* Input          : AHRS_states* estimated_states
* Output         : None
* Return         : None
* Description    : Computes the state transition matrix based on previous step
*					states (quaternions, gyros and gyro biases).
*******************************************************************************/
void StateTransitionMatrix(AHRS_state_data* estimated_states, fMatrix* stm){

	float q0, q1, q2, q3, p, q, r, bp, bq, br,t;
	
	stm->rows = 7;
	stm->columns = 7;

	// quaternion variables
	q0 = estimated_states->qib.a;
	q1 = estimated_states->qib.b;
	q2 = estimated_states->qib.c;
	q3 = estimated_states->qib.d;
	// angular rates [rad/s]
	p = estimated_states->gyro_x;
	q = estimated_states->gyro_y;
	r = estimated_states->gyro_z;
	// gyro bias [rad/s]
	bp = estimated_states->bias_p;
	bq = estimated_states->bias_q;
	br = estimated_states->bias_r;
	// time sampling [s]
	t = estimated_states->Ts;

	mat_zero( stm, stm->rows, stm->columns );

	stm->data[0][0] = 1.0;
	stm->data[0][1] = t*(bp*(1.0/4.0)-p*(1.0/2.0));
	stm->data[0][2] = t*(bq*(1.0/4.0)-q*(1.0/2.0));
	stm->data[0][3] = t*(br*(1.0/4.0)-r*(1.0/2.0));
	stm->data[0][4] = q1*t*(1.0/4.0);
	stm->data[0][5] = q2*t*(1.0/4.0);
	stm->data[0][6] = q3*t*(1.0/4.0);
	stm->data[1][0] = -t*(bp*(1.0/4.0)-p*(1.0/2.0));
	stm->data[1][1] = 1.0;
	stm->data[1][2] = -t*(br*(1.0/4.0)-r*(1.0/2.0));
	stm->data[1][3] = t*(bq*(1.0/4.0)-q*(1.0/2.0));
	stm->data[1][4] = q0*t*(-1.0/4.0);
	stm->data[1][5] = q3*t*(1.0/4.0);
	stm->data[1][6] = q2*t*(-1.0/4.0);
	stm->data[2][0] = -t*(bq*(1.0/4.0)-q*(1.0/2.0));
	stm->data[2][1] = t*(br*(1.0/4.0)-r*(1.0/2.0));
	stm->data[2][2] = 1.0;
	stm->data[2][3] = -t*(bp*(1.0/4.0)-p*(1.0/2.0));
	stm->data[2][4] = q3*t*(-1.0/4.0);
	stm->data[2][5] = q0*t*(-1.0/4.0);
	stm->data[2][6] = q1*t*(1.0/4.0);
	stm->data[3][0] = -t*(br*(1.0/4.0)-r*(1.0/2.0));
	stm->data[3][1] = -t*(bq*(1.0/4.0)-q*(1.0/2.0));
	stm->data[3][2] = t*(bp*(1.0/4.0)-p*(1.0/2.0));
	stm->data[3][3] = 1.0;
	stm->data[3][4] = q2*t*(1.0/4.0);
	stm->data[3][5] = q1*t*(-1.0/4.0);
	stm->data[3][6] = q0*t*(-1.0/4.0);
//	// Fill some matrix entries with zeroes
//	for( i = 4; i < 7 ; i++ )
//		for( j = 0; j < 7; j++ )
//			stm->data[i][j] = 0.0;
//	// ************************************************
	stm->data[4][4] = 1.0;
	stm->data[5][5] = 1.0;
	stm->data[6][6] = 1.0;
}



/*******************************************************************************
* Function Name  : apriori_Covariance
* Input          : AHRS_states* estimated_states, fMatrix* F
* Output         : None
* Return         : None
* Description    : Computes the state transition matrix based on previous step
*					states (quaternions, gyros and gyro biases).
*******************************************************************************/
void apriori_Covariance(AHRS_state_data* estimated_states, fMatrix* F){

	
//	fMatrix L, Ftranspose, Ltranspose, FPF, LQL, temp1;
	fMatrix L;
	fMatrix Ltranspose;
	fMatrix Ftranspose;
	fMatrix FPF;
	fMatrix LQL;
	float q0, q1, q2, q3;

	Ftranspose.rows = 7;	Ftranspose.columns = 7;	
	L.rows = 7;			L.columns = 6;	
	FPF.rows = 7;			FPF.columns = 7;
	Ltranspose.rows = 6;	Ltranspose.columns = 7;
	LQL.rows = 7;			LQL.columns = 7;

//	Ftranspose.rows = 7;	Ftranspose.columns = 7;	
//	L.rows = 7;				L.columns = 6;
//	Ltranspose.rows = 6;	Ltranspose.columns = 7;
//	FPF.rows = 7;			FPF.columns = 7;
//	LQL.rows = 7;			LQL.columns = 7;
//	temp1.rows = 7;			temp1.columns = 7;

	// Initializes the sum vector
	mat_zero( &L, L.rows, L.columns );

	// quaternion variables
	q0 = estimated_states->qib.a;
	q1 = estimated_states->qib.b;
	q2 = estimated_states->qib.c;
	q3 = estimated_states->qib.d;

	L.data[0][0] = q1*(-1.0/2.0);
	L.data[0][1] = q2*(-1.0/2.0);
	L.data[0][2] = q3*(-1.0/2.0);
	L.data[1][0] = q0*(1.0/2.0);
	L.data[1][1] = q3*(-1.0/2.0);
	L.data[1][2] = q2*(1.0/2.0);
	L.data[2][0] = q3*(1.0/2.0);
	L.data[2][1] = q0*(1.0/2.0);
	L.data[2][2] = q1*(-1.0/2.0);
	L.data[3][0] = q2*(-1.0/2.0);
	L.data[3][1] = q1*(1.0/2.0);
	L.data[3][2] = q0*(1.0/2.0);
	L.data[4][3] = 1.0;
	L.data[5][4] = 1.0;
	L.data[6][5] = 1.0;

	// Compute "a priori" error covariance matrix
	// FPF'
	mat_transpose( F, &Ftranspose );
	mat_mult( F, &estimated_states->P, F );
	mat_mult( F, &Ftranspose, &FPF );
	// LQL'
	mat_transpose( &L, &Ltranspose );
	mat_mult( &L, &estimated_states->Q, F );
	mat_mult( F, &Ltranspose, &LQL );
	// P = FPF' + LQL'
	mat_add( &FPF, &LQL, &estimated_states->P );
//	mat_add( &FPF, &LQL, &Ftranspose );
//	estimated_states->P = Ftranspose;



	
	/*
	// 
	L.data[0][0] = q1*(-1.0/2.0);
	L.data[0][1] = q2*(-1.0/2.0);
	L.data[0][2] = q3*(-1.0/2.0);
	L.data[1][0] = q0*(1.0/2.0);
	L.data[1][1] = q3*(-1.0/2.0);
	L.data[1][2] = q2*(1.0/2.0);
	L.data[2][0] = q3*(1.0/2.0);
	L.data[2][1] = q0*(1.0/2.0);
	L.data[2][2] = q1*(-1.0/2.0);
	L.data[3][0] = q2*(-1.0/2.0);
	L.data[3][1] = q1*(1.0/2.0);
	L.data[3][2] = q0*(1.0/2.0);
	L.data[4][3] = 1.0;
	L.data[5][4] = 1.0;
	L.data[6][5] = 1.0;
	*/

	// Estava testando este trecho do código (des)comentando linha por linha abaixo:
	// Compute "a priori" error covariance matrix
	// FPF'
//	mat_transpose( F, &Ftranspose );
//	mat_mult( F, &StateData->P, &temp1 );
//	mat_mult( &temp1, &Ftranspose, &FPF );
	// LQL'
//	mat_transpose( &L, &Ltranspose );
//	mat_mult( &L, &StateData->Q, &temp1 );
//	mat_mult( &temp1, &Ltranspose, &LQL );
	// P = FPF' + LQL'
//	mat_add( &FPF, &LQL, &StateData->P );

	
}



/*******************************************************************************
* Function Name  : apriori_Estimate
* Input          : AHRS_states* estimated_states, fMatrix* F
* Output         : None
* Return         : None
* Description    : Computes the state transition matrix based on previous step
*					states (quaternions, gyros and gyro biases).
*******************************************************************************/
void apriori_Estimate(AHRS_state_data* estimated_states){

	float q0, q1, q2, q3, p, q, r, bp, bq, br,t;

	// quaternion variables
	q0 = estimated_states->qib.a;
	q1 = estimated_states->qib.b;
	q2 = estimated_states->qib.c;
	q3 = estimated_states->qib.d;
	// angular rates [rad/s]
	p = estimated_states->gyro_x;
	q = estimated_states->gyro_y;
	r = estimated_states->gyro_z;
	// gyro bias [rad/s]
//	bp = estimated_states->bias_p;
//	bq = estimated_states->bias_q;
//	br = estimated_states->bias_r;
//	TESTE
//	estimated_states->bias_p = 0.0303;
//	estimated_states->bias_q = -0.0558;
//	estimated_states->bias_r = 0.0169;
	bp = estimated_states->bias_p;
	bq = estimated_states->bias_q;
	br = estimated_states->bias_r;
	// time sampling [s]
	t = estimated_states->Ts;

	//mat_zero( stm, stm->rows, stm->columns );

	estimated_states->qib.a = q0+q1*t*bp*(1.0/4.0)+q2*t*bq*(1.0/4.0)+q3*t*br*(1.0/4.0)+t*q1*(bp*(1.0/4.0)-p*(1.0/2.0))+t*q2*(bq*(1.0/4.0)-q*(1.0/2.0))+t*q3*(br*(1.0/4.0)-r*(1.0/2.0));
	estimated_states->qib.b = q1-q0*t*bp*(1.0/4.0)-q2*t*br*(1.0/4.0)+q3*t*bq*(1.0/4.0)-t*q0*(bp*(1.0/4.0)-p*(1.0/2.0))+t*q3*(bq*(1.0/4.0)-q*(1.0/2.0))-t*q2*(br*(1.0/4.0)-r*(1.0/2.0));
	estimated_states->qib.c = q2-q0*t*bq*(1.0/4.0)+q1*t*br*(1.0/4.0)-q3*t*bp*(1.0/4.0)-t*q3*(bp*(1.0/4.0)-p*(1.0/2.0))-t*q0*(bq*(1.0/4.0)-q*(1.0/2.0))+t*q1*(br*(1.0/4.0)-r*(1.0/2.0));
	estimated_states->qib.d = q3-q0*t*br*(1.0/4.0)-q1*t*bq*(1.0/4.0)+q2*t*bp*(1.0/4.0)+t*q2*(bp*(1.0/4.0)-p*(1.0/2.0))-t*q1*(bq*(1.0/4.0)-q*(1.0/2.0))-t*q0*(br*(1.0/4.0)-r*(1.0/2.0));
	estimated_states->bias_p = bp;
	estimated_states->bias_q = bq;
	estimated_states->bias_r = br;
}

