//############################################################################
//
// File:   		EKF_Update.c
// Version:		0.1
//
// Description:	Implementation EKF update functions.
//
//############################################################################
// Author: Rogério Lima
// Release Date: July 2012
//############################################################################

#include "EKF_Types.h"
#include "EKF_Funcs.h"
#include <math.h>

char NewGpsMessage = 1;


void Correction( AHRS_state_data* estimated_states)
{
	fMatrix Mxyz, MxyzTranspose;
	fMatrix H, h, PhT, sigma2_phi_theta, M_phi_theta, M_phi_thetaTranspose;
	fMatrix M_H12, M_H12Transpose, M_psi, M_psiTranspose, sigma2_psi;
	fMatrix temp11, temp71, temp77, temp77_, temp2_12, temp23, sum;
	fMatrix temp12, temp13;
	fMatrix y, h_meas, h_meas_aux, error, K;
	float q0, q1, q2, q3, scalar, H1, H2;
	float phi_, the_, psi_, cos_phi, sin_phi, cos_the, sin_the;
	float Ax, Ay, Az, Wx, Wy, Wz, bWx, bWy, bWz, gx, gy, gz;
	float Hx, Hy, Hz, U, V, W, U_dot, V_dot, W_dot;
	float phi_apriori, theta_apriori;
	int k;

	H.rows = 7;							H.columns = 7;						
	h.rows = 1;							h.columns = 7;
	PhT.rows = 7;						PhT.columns = 1;					
	sigma2_phi_theta.rows = 2;			sigma2_phi_theta.columns = 2;
	sigma2_psi.rows = 1;				sigma2_psi.columns = 1;
	y.rows = 4;							y.columns = 1;
	h_meas.rows = 4;					h_meas.columns = 1 ;
	h_meas_aux.rows = 4;				h_meas_aux.columns = 1 ;
	error.rows = 4;						error.columns = 1 ;
	Mxyz.rows = 3;						Mxyz.columns = 12;
	MxyzTranspose.rows = 12;			MxyzTranspose.columns = 3;
	M_phi_theta.rows = 2;				M_phi_theta.columns = 3;
	M_phi_thetaTranspose.rows = 3;		M_phi_thetaTranspose.columns = 2;
	M_psi.rows = 1;						M_psi.columns = 2;
	M_psiTranspose.rows = 2;			M_psiTranspose.columns = 1;
	M_H12.rows = 2;						M_H12.columns = 3;
	M_H12Transpose.rows = 3;			M_H12Transpose.columns = 2;
	sum.rows = 7;						sum.columns = 1;
	K.rows = 7;							K.columns = 1;
	temp11.rows = 1;					temp11.columns = 1;	//temp3
	temp12.rows = 1;					temp12.columns = 2;
	temp13.rows = 1;					temp13.columns = 3;
	temp23.rows = 2;					temp23.columns = 3; 	// temp6
	temp2_12.rows = 2;					temp2_12.columns = 12;	// temp5
	temp71.rows = 7;					temp71.columns = 1;	// temp1
	temp77.rows = 7;					temp77.columns = 7;	// temp4
	temp77_.rows = 7;					temp77_.columns = 7; 	// temp4_

	
	// quaternion variables
	q0 = estimated_states->qib.a;
	q1 = estimated_states->qib.b;
	q2 = estimated_states->qib.c;
	q3 = estimated_states->qib.d;
	// Accelerometer variables
	Ax = estimated_states->accel_x;
	Ay = estimated_states->accel_y;
	Az = estimated_states->accel_z;
	// Gyrometer variables
	Wx = estimated_states->gyro_x;
	Wy = estimated_states->gyro_y;
	Wz = estimated_states->gyro_z;
	bWx = estimated_states->bias_p;
	bWy = estimated_states->bias_q;
	bWz = estimated_states->bias_r;
//	bWx = 0;
//	bWy = 0;
//	bWz = 0;
	// Magnetometer variables
	Hx = estimated_states->mag_x;
	Hy = estimated_states->mag_y;
	Hz = estimated_states->mag_z;
	
	// CONTINUAR A PARTE DO GPS APENAS...

	// GPS Variables
	U = estimated_states->U;	// Check if GPS provides 3 velocities.
	V = estimated_states->V;
	W = estimated_states->W;
	U_dot = estimated_states->U_dot;
	V_dot = estimated_states->V_dot;
	W_dot = estimated_states->W_dot;

//	U = 0.0;
//	V = 0.0;
//	W = 0.0;
//	U_dot = 0.0;
//	V_dot = 0.0;
//	W_dot = 0.0;

		// Initializes some matrix
	mat_zero( &h, h.rows, h.columns );
	mat_zero( &temp11, temp11.rows, temp11.columns );
	mat_zero( &Mxyz, Mxyz.rows, Mxyz.columns );

/*
	if (estimated_states->U == 0.0)
	{
		estimated_states->U_dot = 0.0;
		estimated_states->V_dot = 0.0;
		estimated_states->W_dot = 0.0;
	}
	else if(NewGpsMessage == 1)
	{
		estimated_states->U_dot = (estimated_states->U - estimated_states->U_ant)/estimated_states->Ts;
		estimated_states->V_dot = (estimated_states->V - estimated_states->V_ant)/estimated_states->Ts;
		estimated_states->W_dot = (estimated_states->W - estimated_states->W_ant)/estimated_states->Ts;

		NewGpsMessage = 0;
	}

	U_dot = estimated_states->U_dot;
	V_dot = estimated_states->V_dot;
	W_dot = estimated_states->W_dot;
*/


	// Gravity acceleration components
	gx = Ax - (U_dot + (W*(Wy-bWy) - V*(Wz-bWz)));
	gy = Ay - (V_dot + (U*(Wz-bWz) - W*(Wx-bWx)));
	gz = Az - (W_dot + (V*(Wx-bWx) - U*(Wy-bWy)));
	
	// Past velocities
//	estimated_states->U_ant = estimated_states->U;
//	estimated_states->V_ant = estimated_states->V;
//	estimated_states->W_ant = estimated_states->W;

	// "a priori" estimated attitude angles
	phi_apriori = DEG2RAD*estimated_states->phi;
	theta_apriori = DEG2RAD*estimated_states->theta;

	

	phi_ = atan2(gy,gz);
	cos_phi = cos(phi_);
	the_ = atan2(-gx*cos_phi,gz);

	H1 = Hx*cos(theta_apriori) + Hy*sin(phi_apriori)*sin(theta_apriori) + Hz*cos(phi_apriori)*sin(theta_apriori);
	H2 = Hy*cos(phi_apriori) - Hz*sin(phi_apriori);

	psi_ = atan2(H1,H2); // <- Sinal de H2 está(va) invertido!

	sin_phi = sin(phi_);
	cos_phi = cos(phi_);
	sin_the = sin(the_);
	cos_the = cos(the_);

	// **********************************************************************************
	// Phi and Theta variances
	// Matrix Mxyz - Declarar esta matriz na estrutura AHRS_state para reduzir cálculos
	Mxyz.data[0][0] = 1.0;
	Mxyz.data[0][3] = -1.0;
	Mxyz.data[0][7] = Wz;
	Mxyz.data[0][8] = -Wy;
	Mxyz.data[0][10] = -W;
	Mxyz.data[0][11] = V;
	Mxyz.data[1][1] = 1.0;
	Mxyz.data[1][4] = -1.0;
	Mxyz.data[1][6] = -Wz;
	Mxyz.data[1][8] = Wx;
	Mxyz.data[1][9] = W;
	Mxyz.data[1][11] = -U;
	Mxyz.data[2][2] = 1.0;
	Mxyz.data[2][5] = -1.0;
	Mxyz.data[2][6] = Wy;
	Mxyz.data[2][7] = -Wx;
	Mxyz.data[2][9] = -V;
	Mxyz.data[2][10] = U;
	// Mxyz'
	mat_transpose( &Mxyz, &MxyzTranspose );
	
	// Matrix M_phi_theta
	// Matrix M_phi_theta
	M_phi_theta.data[0][0] = 0.0;
	M_phi_theta.data[0][1] =  gz/(gy*gy + gz*gz);
	M_phi_theta.data[0][2] = -gy/(gy*gy + gz*gz);
	M_phi_theta.data[1][0] = -gz*cos_phi/( gx*gx*cos_phi*cos_phi + gz*gz);
	M_phi_theta.data[1][1] =  gx*gz*gz*sin_phi/((gy*gy + gz*gz)*(gx*gx*cos_phi*cos_phi+gz*gz ));
	M_phi_theta.data[1][2] = ( (gy*gy + gz*gz)*gx*cos_phi - gx*gy*gz*sin_phi )/( (gy*gy + gz*gz)*(gx*gx*cos_phi*cos_phi + gz*gz) );
	// M_phi_theta'
	mat_transpose( &M_phi_theta, &M_phi_thetaTranspose );
	
	// Roll (phi) and pitch (theta) variances
	// sigma2_phi_theta = M_phi_theta * Mxyz * R_phi_theta * Mxyz' * M_phi_theta'
	// temp5(2,12) = M_phi_theta(2,3)*Mxyz(3,12)
	mat_mult( &M_phi_theta, &Mxyz, &temp2_12 );
	
	// temp5(2,12) = temp5(2,12)*R_phi_theta(12,12)
	mat_mult( &temp2_12, &estimated_states->R_phi_theta, &temp2_12 );

	// temp6(2,3) = temp5(2,12)*MxyzTranspose(12,3)
	mat_mult( &temp2_12, &MxyzTranspose, &temp23 );

	// sigma2_phi_theta(2,2) = temp6(2,3)*MxyzTranspose(12,3)
	mat_mult( &temp23, &M_phi_thetaTranspose, &sigma2_phi_theta );

	estimated_states->R.data[0][0] = sigma2_phi_theta.data[0][0];	// sigma_theta^2
	estimated_states->R.data[1][1] = sigma2_phi_theta.data[1][1];	// sigma_phi^2

	// 444 flops
	// **********************************************************************************

	
	// **********************************************************************************
	// Psi variance
	// Matrix Mxyz - Declarar esta matriz na estrutura AHRS_state para reduzir cálculos
	M_H12.data[0][0] = cos_the;
	M_H12.data[0][1] = sin_the*sin_phi;
	M_H12.data[0][2] = cos_phi*sin_the;
	M_H12.data[1][0] = 0.0;
	M_H12.data[1][1] = cos_phi;
	M_H12.data[1][2] = -sin_phi;
	// Mxyz'
	mat_transpose( &M_H12, &M_H12Transpose );
	
	// H1 and H2 calculations
	H1 = Hx*cos_the + Hy*sin_phi*sin_the + Hz*cos_phi*sin_the;
	H2 = Hy*cos_phi - Hz*sin_phi;
	
	// Matrix M_psi
	M_psi.data[0][0] = -H2/(H1*H1 + H2*H2);
	M_psi.data[0][1] =  H1/(H1*H1 + H2*H2);
	// M_psi'
	mat_transpose( &M_psi, &M_psiTranspose );

	// Heading (psi) variance
	// sigma2_psi = M_psi * M_H12 * R_psi *  M_H12' * M_psi'
	// temp13(1,3) = M_psi(1,2) * M_H12(2,3)
	mat_mult( &M_psi, &M_H12, &temp13 );

	// temp13(1,3) = temp13(1,3) * R_psi(3,3)
	mat_mult( &temp13, &estimated_states->R_psi, &temp13 );
	
	// temp12(1,2) = temp13(1,3) * M_H12Transpose(3,2)
	mat_mult( &temp13, &M_H12Transpose, &temp12 );

	// sigma2_psi(1,1) = temp12(1,2) * M_psiTranspose(2,1)
	mat_mult( &temp12, &M_psiTranspose, &sigma2_psi );
	
	estimated_states->R.data[2][2] = sigma2_psi.data[0][0];	// sigma_psi^2

	estimated_states->R.data[3][3] = QUATERNION_NORM_VARIANCE;	// sigma_psi^2

	// xxx flops
	// **********************************************************************************

	// y: measurement vector
	y.data[0][0] = phi_;
	y.data[1][0] = the_;
	y.data[2][0] = psi_;
	y.data[3][0] = 1.0;
	
	// Forced normalization
	quat_norm(&estimated_states->qib);
	// quaternion variables
	q0 = estimated_states->qib.a;
	q1 = estimated_states->qib.b;
	q2 = estimated_states->qib.c;
	q3 = estimated_states->qib.d;

	// h_meas: output equation measurement
	h_meas.data[0][0] = atan2((q0*q1*2.0+q2*q3*2.0), (q0*q0-q1*q1-q2*q2+q3*q3));
	h_meas.data[1][0] = asin(q0*q2*2.0-q1*q3*2.0);
	h_meas.data[2][0] = atan2((q0*q3*2.0+q1*q2*2.0), (q0*q0+q1*q1-q2*q2-q3*q3));
	h_meas.data[3][0] = q0*q0+q1*q1+q2*q2+q3*q3;

	// Computes linearized measurement equation
	H_Matrix(estimated_states, &H);

	// Computes Kalman gain and Process covariance serially

	// Initializes the sum vector
	mat_zero( &sum, sum.rows, sum.columns );
	//mat_zero( &error, error.rows, error.columns );

	for(k = 0; k < 4; k++)
	{
		// h = H(k,:)
		h.data[0][0] = H.data[k][0];
		h.data[0][1] = H.data[k][1];
		h.data[0][2] = H.data[k][2];
		h.data[0][3] = H.data[k][3];
		h.data[0][4] = H.data[k][4];
		h.data[0][5] = H.data[k][5];
		h.data[0][6] = H.data[k][6];

		// *** PhT ***
		// temp1 = hT
		mat_transpose( &h, &temp71 );	
		// PhT = P*hT = P*temp1
		mat_mult( &estimated_states->P, &temp71, &PhT );
		
		// *** h*PhT ***
		// temp3 = h*PhT
		mat_mult( &h, &PhT, &temp11 );

		// *** h*PhT + R(k,k) ***
		scalar = temp11.data[0][0] + estimated_states->R.data[k][k];

		// *** K = PhT/( h*PhT + R(k,k) ) ***
		// temp1 = K
		//mat_scalar_mult( 1.0/scalar, &PhT, &temp71 );
		mat_scalar_mult( 1.0/scalar, &PhT, &K );

		// *** K*PhT' ***
		// PhT2 = PhT' = temp17
//		mat_transpose( &PhT, &temp17 );
		// K*PhT' = temp1*temp2 = temp4
		//mat_mult( &temp71, &temp17, &temp77 );
		mat_mult( &K, &h, &temp77 );

		// K*h*P = K*temp77 = temp77
		mat_mult( &temp77, &estimated_states->P, &temp77 );
		
		// *** -K*PhT' ***
		mat_scalar_mult( -1.0, &temp77, &temp77_ );

		// *** P = P_ - K*PhT' ***
		mat_add( &estimated_states->P, &temp77_, &estimated_states->P );

		// Updated error covariance matrix
		//mat_copy( &temp4, &estimated_states.P);

		// error(k) = y(k) - h_meas(k)
		mat_scalar_mult( -1.0, &h_meas, &h_meas_aux );
		mat_add( &y, &h_meas_aux, &error );
		// K = temp1
		// K*error(k) = K*( y(k) - h_meas(k) )
		temp11.data[0][0] = error.data[k][0];
		// temp3 = error(k)
		//mat_mult( &temp71, &temp11, &temp71 );
		mat_mult( &K, &temp11, &temp71 );
		// temp1 = K*error
		mat_add( &sum, &temp71, &sum );
		// sum = sum + K*( y(k) - h_meas(k) )

	}

	estimated_states->qib.a = estimated_states->qib.a + sum.data[0][0];
	estimated_states->qib.b = estimated_states->qib.b + sum.data[1][0];
	estimated_states->qib.c = estimated_states->qib.c + sum.data[2][0];
	estimated_states->qib.d = estimated_states->qib.d + sum.data[3][0];
	estimated_states->bias_p = estimated_states->bias_p + sum.data[4][0];
	estimated_states->bias_q = estimated_states->bias_q + sum.data[5][0];
	estimated_states->bias_r = estimated_states->bias_r + sum.data[6][0];

	// Symmetrize Error Covariance Matrix 
	// *** Psym = (P + P')/2 ***
	// temp77 = P'
	mat_transpose( &estimated_states->P, &temp77 );
	// temp77_ = (P + P')/2;
	mat_add( &estimated_states->P, &temp77, &temp77_ );
	mat_scalar_mult( 0.5, &temp77_, &estimated_states->P );

	// Quaternion normalization
	quat_norm(&estimated_states->qib);

	compute_euler_angles( estimated_states );

}



void H_Matrix(AHRS_state_data* estimated_states, fMatrix* H){

	float q0, q1, q2, q3, aux1, aux2, aux3, aux4, aux5, p_aux1, p_aux2, p_aux3;

	// quaternion variables
	q0 = estimated_states->qib.a;
	q1 = estimated_states->qib.b;
	q2 = estimated_states->qib.c;
	q3 = estimated_states->qib.d;
	// temp variables to speedup the code
	aux1 = q0*q0-q1*q1-q2*q2+q3*q3;
	aux2 = q0*q1*2.0+q2*q3*2.0;
	aux3 = q0*q2*2.0-q1*q3*2.0;
	aux4 = q0*q0+q1*q1-q2*q2-q3*q3;
	aux5 = q0*q3*2.0+q1*q2*2.0;

	// Verificar estas equações. O 1o. parêntese que se abre nas linhas 245 e 247 foi colocado sem certeza.
	p_aux1 = (aux2/(aux1*aux1)*2.0)/( (aux2*aux2)/(aux1*aux1)+1.0);
	if (aux3 > 0.999999) aux3 = 0.999999;
	if (aux3 < -0.999999) aux3 = -0.999999;
	p_aux2 = 1.0/sqrt(-(aux3*aux3)+1.0);	
	p_aux3 = (aux5/(aux4*aux4)*2.0)/((aux5*aux5)/(aux4*aux4)+1.0);

	H->data[0][0] = (q1*2.0)/(aux1)-q0*p_aux1;
	H->data[0][1] = (q0*2.0)/(aux1)+q1*p_aux1;
	H->data[0][2] = (q3*2.0)/(aux1)+q2*p_aux1;
	H->data[0][3] = (q2*2.0)/(aux1)-q3*p_aux1;
	H->data[0][4] = 0.0;
	H->data[0][5] = 0.0;
	H->data[0][6] = 0.0;
	H->data[1][0] = q2*p_aux2*2.0;
	H->data[1][1] = q3*p_aux2*(-2.0);
	H->data[1][2] = q0*p_aux2*2.0;
	H->data[1][3] = q1*p_aux2*(-2.0);
	H->data[1][4] = 0.0;
	H->data[1][5] = 0.0;
	H->data[1][6] = 0.0;
	H->data[2][0] = (q3*2.0)/(aux4)-q0*p_aux3;
	H->data[2][1] = (q2*2.0)/(aux4)-q1*p_aux3;
	H->data[2][2] = (q1*2.0)/(aux4)+q2*p_aux3;
	H->data[2][3] = (q0*2.0)/(aux4)+q3*p_aux3;
	H->data[2][4] = 0.0;
	H->data[2][5] = 0.0;
	H->data[2][6] = 0.0;
	H->data[3][0] = q0*2.0;
	H->data[3][1] = q1*2.0;
	H->data[3][2] = q2*2.0;
	H->data[3][3] = q3*2.0;
	H->data[3][4] = 0.0;
	H->data[3][5] = 0.0;
	H->data[3][6] = 0.0;

}



//void Psi_Variance(AHRS_state_data* estimated_states, fMatrix* R){}

/*******************************************************************************
* Function Name  : compute_euler_angles
* Input          : AHRS_states* states
* Output         : None
* Return         : None
* Description    : Converts quaternion attitude estimate to euler angles (yaw, pitch, roll)
*******************************************************************************/
void compute_euler_angles( AHRS_state_data* estimated_states )
{
	 float q0, q1, q2, q3;
	 
	 q0 = estimated_states->qib.a;
	 q1 = estimated_states->qib.b;
	 q2 = estimated_states->qib.c;
	 q3 = estimated_states->qib.d;	 

	 estimated_states->phi = atan2(2*(q0*q1 + q2*q3),q3*q3 - q2*q2 - q1*q1 + q0*q0)*180/3.14159;
	 estimated_states->theta = -asin(2*(q1*q3 - q0*q2))*180/3.14159;
	 estimated_states->psi = atan2(2*(q0*q3+q1*q2),q1*q1 + q0*q0 - q3*q3 - q2*q2)*180/3.14159;
}
