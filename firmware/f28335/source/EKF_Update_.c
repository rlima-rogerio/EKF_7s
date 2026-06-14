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
//#include <stdio.h>


void Correction( AHRS_state_data* estimated_states, RawSensorData* sensor_data )
{

	fMatrix PhT;
	fMatrix temp11;
	fMatrix temp17;
	fMatrix temp71;
	fMatrix temp77;
	fMatrix temp77_;
	fMatrix error;
	fMatrix h;
	fMatrix H;
	fMatrix sum;
	fMatrix h_meas;
	fMatrix y;
//	fMatrix *Mxyz, *MxyzTranspose;
	float q0, q1, q2, q3, scalar, H1, H2;
	float phi_, the_, psi_, cos_phi, sin_phi, cos_the, sin_the;
	float Ax, Ay, Az, Wx, Wy, Wz, bWx, bWy, bWz, gx, gy, gz, Hx, Hy, Hz, U, V, W, U_dot, V_dot, W_dot;
	float sigma_ax, sigma_ay, sigma_az, sigma_U_dot, sigma_V_dot, sigma_W_dot, sigma_U, sigma_V, sigma_W, sigma_Wx, sigma_Wy, sigma_Wz, sigma_Hx, sigma_Hy, sigma_Hz;
	float t2, t3, t5, t6, t9, t10, t12, t13, t15, t16, t18, t19;
	float t21, t22, t24, t25, t28, t29, t31, t32, t34, t35, t37, t38;
	float t42, t43, t44, t45, t46, t47, t48, t49, t50, t51, t52, t53, t54, t55;
	float m11, m12, m13, m21, m22, m23;
	float mh11, mh12, mh13, mh21, mh22, mh23;
	int k;

	H.rows = 7;							H.columns = 7;						
	h.rows = 1;							h.columns = 7;
	PhT.rows = 7;						PhT.columns = 1;					
	y.rows = 4;							y.columns = 1;
	h_meas.rows = 4;					h_meas.columns = 1 ;
	error.rows = 4;						error.columns = 1 ;
	sum.rows = 7;						sum.columns = 1;
	temp11.rows = 1;					temp11.columns = 1;	//temp3
	temp17.rows = 1;					temp17.columns = 7;	// temp2
	temp71.rows = 7;					temp71.columns = 1;	// temp1
	temp77.rows = 7;					temp77.columns = 7;	// temp4
	temp77_.rows = 7;					temp77_.columns = 7; 	// temp4_				

	sigma_ax = estimated_states->accel_var;
	sigma_ay = estimated_states->accel_var;
	sigma_az = estimated_states->accel_var;

	sigma_Wx = estimated_states->gyro_var;
	sigma_Wy = estimated_states->gyro_var;      
	sigma_Wz = estimated_states->gyro_var;

	sigma_U = estimated_states->GPS_var;
	sigma_V = estimated_states->GPS_var;       
	sigma_W = estimated_states->GPS_var;
                    
	sigma_U_dot = 2*estimated_states->GPS_var;
	sigma_V_dot = 2*estimated_states->GPS_var;
	sigma_W_dot = 2*estimated_states->GPS_var;

	sigma_Hx = estimated_states->mag_var;
	sigma_Hy = estimated_states->mag_var; 
	sigma_Hz = estimated_states->mag_var;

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
	
	// CONTINUAR A PARTE DO GPS APENAS...

	// GPS Variables
//	U = estimated_states->		// Check if GPS provides 3 velocities.
//	V = estimated_states->
//	W = estimated_states->
	U = 0.0;
	V = 0.0;
	W = 0.0;
	U_dot = 0.0;
	V_dot = 0.0;
	W_dot = 0.0;


	// Gravity acceleration components
	gx = Ax - (U_dot + (W*(Wy-bWy) - V*(Wz-bWz)));
	gy = Ay - (V_dot + (U*(Wz-bWz) - W*(Wx-bWx)));
	gz = Az - (W_dot + (V*(Wx-bWx) - U*(Wy-bWy)));

	phi_ = atan2(gy,gz);
	the_ = atan2(-gx*cos_phi,gz);
	psi_ = atan2(-H2,H1); // <- Sinal de H2 está invertido!

	sin_phi = sin(phi_);
	cos_phi = cos(phi_);
	sin_the = sin(the_);
	cos_the = cos(the_);


	// Initializes h
	mat_zero( &h, h.rows, h.columns );
	mat_zero( &temp11, temp11.rows, temp11.columns );
//	mat_zero( &h, h.rows, h.columns );
//	mat_zero( &h, h.rows, h.columns );

	// **********************************************************************************
	// Phi and Theta variances
	// Matrix Mxyz - Declarar esta matriz na estrutura AHRS_state para reduzir cálculos

	// Elementos da matriz M_phi_theta
	m11 = 0;
	m12 = gz/(gy*gy+gz*gz);
	m13 = -gy/(gy*gy+gz*gz);
	m21 = -gz*cos_phi/(gx*gx*cos_phi*cos_phi + gz*gz);
	m22 = gx*gz*gz*sin_phi/((gy*gy+gz*gz)*(gx*gx*cos_phi*cos_phi+gz*gz ));
	m23 = ( (gy*gy+gz*gz)*gx*cos_phi-gx*gy*gz*sin_phi )/( (gy*gy+gz*gz)*(gx*gx*cos_phi*cos_phi+gz*gz) );

	// Cálculo relativo à R[0][0]
	t2 = U*m12;
	t3 = t2-V*m11;
//	W = (W);
	t5 = Wx*m12;
	t6 = t5-Wy*m11;
//	Wz = (Wz);
//	U = (U);
	t9 = U*m13;
	t10 = t9-W*m11;
//	V = (V);
	t12 = V*m13;
	t13 = t12-W*m12;
//	Wx = (Wx);
	t15 = Wx*m13;
	t16 = t15-Wz*m11;
//	Wy = (Wy);
	t18 = Wy*m13;
	t19 = t18-Wz*m12;
// 	R[0][0] ->	t0 = (m13)*(m13*sigma_az+m13*sigma_W_dot+sigma_Wx*V*t13+sigma_V*Wx*t16+sigma_U*Wy*t19+sigma_Wy*t10*U)-(m11)*(-m11*sigma_ax-m11*sigma_U_dot+sigma_Wz*V*t3+sigma_Wy*t10*W+sigma_W*Wy*t6+sigma_V*t16*Wz)+(m12)*(m12*sigma_ay+m12*sigma_V_dot-sigma_Wx*t13*W+sigma_W*Wx*t6-sigma_U*t19*Wz+sigma_Wz*t3*U);

	// Cálculo relativo à R[1][1]	
	t21 = U*m22;
	t22 = t21-V*m21;
//	W = (W);
	t24 = Wx*m22;
	t25 = t24-Wy*m21;
//	Wz = (Wz);
//	U = (U);
	t28 = U*m23;
	t29 = t28-W*m21;
//	V = (V);
	t31 = V*m23;
	t32 = t31-W*m22;
//	Wx = (Wx);
	t34 = Wx*m23;
	t35 = t34-Wz*m21;
//	Wy = (Wy);
	t37 = Wy*m23;
	t38 = t37-Wz*m22;
//	R[1][1] -> t0 = -(m21)*(-m21*sigma_ax-m21*sigma_U_dot+sigma_Wy*W*t29+sigma_Wz*t22*V+sigma_V*Wz*t35+sigma_W*t25*Wy)+(m22)*(m22*sigma_ay+m22*sigma_V_dot+sigma_Wz*t22*U-sigma_Wx*W*t32+sigma_W*t25*Wx-sigma_U*Wz*t38)+(m23)*(m23*sigma_az+m23*sigma_W_dot+sigma_Wy*U*t29+sigma_Wx*V*t32+sigma_V*Wx*t35+sigma_U*Wy*t38);

	estimated_states->R.data[0][0] = (m13)*(m13*sigma_az+m13*sigma_W_dot+sigma_Wx*V*t13+sigma_V*Wx*t16+sigma_U*Wy*t19+sigma_Wy*t10*U)-(m11)*(-m11*sigma_ax-m11*sigma_U_dot+sigma_Wz*V*t3+sigma_Wy*t10*W+sigma_W*Wy*t6+sigma_V*t16*Wz)+(m12)*(m12*sigma_ay+m12*sigma_V_dot-sigma_Wx*t13*W+sigma_W*Wx*t6-sigma_U*t19*Wz+sigma_Wz*t3*U);
	//estimated_states->R.data[0][1] = (cos_phi*gz*((U*gz*sigma_Wz*V)/(gy*gy+gz*gz)-(U*gy*sigma_Wy*W)/(gy*gy+gz*gz)-(Wx*gy*sigma_V*Wz)/(gy*gy+gz*gz)+(Wx*gz*sigma_W*Wy)/(gy*gy+gz*gz)))/(gz*gz+cos_phi*cos_phi*gx*gx)-((cos_phi*gx*(gy*gy+gz*gz)-gx*gy*gz*sin_phi)*((gy*sigma_az)/(gy*gy+gz*gz)+(gy*sigma_W_dot)/(gy*gy+gz*gz)+sigma_Wx*V*((V*gy)/(gy*gy+gz*gz)+(W*gz)/(gy*gy+gz*gz))+sigma_U*Wy*((Wy*gy)/(gy*gy+gz*gz)+(Wz*gz)/(gy*gy+gz*gz))+(U*gy*sigma_Wy*U)/(gy*gy+gz*gz)+(Wx*gy*sigma_V*Wx)/(gy*gy+gz*gz)))/((gz*gz+cos_phi*cos_phi*gx*gx)*(gy*gy+gz*gz))+(gx*gz*gz*sin_phi*((gz*sigma_ay)/(gy*gy+gz*gz)+(gz*sigma_V_dot)/(gy*gy+gz*gz)+sigma_Wx*W*((V*gy)/(gy*gy+gz*gz)+(W*gz)/(gy*gy+gz*gz))+sigma_U*Wz*((Wy*gy)/(gy*gy+gz*gz)+(Wz*gz)/(gy*gy+gz*gz))+(U*gz*sigma_Wz*U)/(gy*gy+gz*gz)+(Wx*gz*sigma_W*Wx)/(gy*gy+gz*gz)))/((gz*gz+cos_phi*cos_phi*gx*gx)*(gy*gy+gz*gz));
	//estimated_states->R.data[1][0] = -(gy*(sigma_Wy*U*((W*cos_phi*gz)/(gz*gz+(cos_phi*cos_phi)*(gx*gx))+(U*(cos_phi*gx*(gy*gy+gz*gz)-gx*gy*gz*sin_phi))/((gz*gz+(cos_phi*cos_phi)*(gx*gx))*(gy*gy+gz*gz)))+sigma_V*Wx*((Wz*cos_phi*gz)/(gz*gz+(cos_phi*cos_phi)*(gx*gx))+(Wx*(cos_phi*gx*(gy*gy+gz*gz)-gx*gy*gz*sin_phi))/((gz*gz+(cos_phi*cos_phi)*(gx*gx))*(gy*gy+gz*gz)))+sigma_Wx*V*((V*(cos_phi*gx*(gy*gy+gz*gz)-gx*gy*gz*sin_phi))/((gz*gz+(cos_phi*cos_phi)*(gx*gx))*(gy*gy+gz*gz))-(W*gx*(gz*gz)*sin_phi)/((gz*gz+(cos_phi*cos_phi)*(gx*gx))*(gy*gy+gz*gz)))+sigma_U*Wy*((Wy*(cos_phi*gx*(gy*gy+gz*gz)-gx*gy*gz*sin_phi))/((gz*gz+(cos_phi*cos_phi)*(gx*gx))*(gy*gy+gz*gz))-(Wz*gx*(gz*gz)*sin_phi)/((gz*gz+(cos_phi*cos_phi)*(gx*gx))*(gy*gy+gz*gz)))+(sigma_az*(cos_phi*gx*(gy*gy+gz*gz)-gx*gy*gz*sin_phi))/((gz*gz+(cos_phi*cos_phi)*(gx*gx))*(gy*gy+gz*gz))+(sigma_W_dot*(cos_phi*gx*(gy*gy+gz*gz)-gx*gy*gz*sin_phi))/((gz*gz+(cos_phi*cos_phi)*(gx*gx))*(gy*gy+gz*gz))))/(gy*gy+gz*gz)+(gz*(sigma_Wz*U*((V*cos_phi*gz)/(gz*gz+(cos_phi*cos_phi)*(gx*gx))+(U*gx*(gz*gz)*sin_phi)/((gz*gz+(cos_phi*cos_phi)*(gx*gx))*(gy*gy+gz*gz)))-sigma_Wx*W*((V*(cos_phi*gx*(gy*gy+gz*gz)-gx*gy*gz*sin_phi))/((gz*gz+(cos_phi*cos_phi)*(gx*gx))*(gy*gy+gz*gz))-(W*gx*(gz*gz)*sin_phi)/((gz*gz+(cos_phi*cos_phi)*(gx*gx))*(gy*gy+gz*gz)))+sigma_W*Wx*((Wy*cos_phi*gz)/(gz*gz+(cos_phi*cos_phi)*(gx*gx))+(Wx*gx*(gz*gz)*sin_phi)/((gz*gz+(cos_phi*cos_phi)*(gx*gx))*(gy*gy+gz*gz)))-sigma_U*Wz*((Wy*(cos_phi*gx*(gy*gy+gz*gz)-gx*gy*gz*sin_phi))/((gz*gz+(cos_phi*cos_phi)*(gx*gx))*(gy*gy+gz*gz))-(Wz*gx*(gz*gz)*sin_phi)/((gz*gz+(cos_phi*cos_phi)*(gx*gx))*(gy*gy+gz*gz)))+(gx*(gz*gz)*sigma_ay*sin_phi)/((gz*gz+(cos_phi*cos_phi)*(gx*gx))*(gy*gy+gz*gz))+(gx*(gz*gz)*sigma_V_dot*sin_phi)/((gz*gz+(cos_phi*cos_phi)*(gx*gx))*(gy*gy+gz*gz))))/(gy*gy+gz*gz);
	estimated_states->R.data[1][1] = -(m21)*(-m21*sigma_ax-m21*sigma_U_dot+sigma_Wy*W*t29+sigma_Wz*t22*V+sigma_V*Wz*t35+sigma_W*t25*Wy)+(m22)*(m22*sigma_ay+m22*sigma_V_dot+sigma_Wz*t22*U-sigma_Wx*W*t32+sigma_W*t25*Wx-sigma_U*Wz*t38)+(m23)*(m23*sigma_az+m23*sigma_W_dot+sigma_Wy*U*t29+sigma_Wx*V*t32+sigma_V*Wx*t35+sigma_U*Wy*t38);

	// 444 flops
	// **********************************************************************************

	
	// **********************************************************************************
	// Psi variance
	// Matrix Mxyz - Declarar esta matriz na estrutura AHRS_state para reduzir cálculos
	
	// Elementos da matriz M_psi
	mh11 = cos_the;
	mh12 = sin_the*sin_phi;
	mh13 = cos_phi*sin_the;
	mh21 = 0;
	mh22 = cos_phi;
	mh23 = -sin_phi;

	// Cálculo relativo à R[1][1]
//	H1 = (H1);
//	H2 = (H2);
	t42 = H1*H1;
	t43 = H2*H2;
	t44 = t42+t43;
	t45 = 1.0/t44;
	t46 = H1*H1;
	t47 = H2*H2;
	t48 = t46+t47;
	t49 = 1.0/t48;
	t50 = H1*mh21*t45;
	t51 = t50-H2*mh11*t45;
	t52 = H1*mh22*t45;
	t53 = t52-H2*mh12*t45;
	t54 = H1*mh23*t45;
	t55 = t54-H2*mh13*t45;
//	R[2][2] ->	t0 = -H2*t49*(sigma_Hx*t51*(mh11)+sigma_Hy*t53*(mh12)+sigma_Hz*t55*(mh13))+H1*t49*(sigma_Hx*t51*(mh21)+sigma_Hy*t53*(mh22)+sigma_Hz*t55*(mh23));


	// sigma_psi^2
	estimated_states->R.data[2][2] = -H2*t49*(sigma_Hx*t51*(mh11)+sigma_Hy*t53*(mh12)+sigma_Hz*t55*(mh13))+H1*t49*(sigma_Hx*t51*(mh21)+sigma_Hy*t53*(mh22)+sigma_Hz*t55*(mh23));

	// xxx flops
	// **********************************************************************************

	// y: measurement vector
	y.data[0][0] = phi_;
	y.data[1][0] = the_;
	y.data[2][0] = psi_;
	y.data[3][0] = 1.0;
	
	// h_meas: output equation measurement
	h_meas.data[0][0] = atan((q0*q1*2.0+q2*q3*2.0)/(q0*q0-q1*q1-q2*q2+q3*q3));
	h_meas.data[1][0] = asin(q0*q2*2.0-q1*q3*2.0);
	h_meas.data[2][0] = atan((q0*q3*2.0+q1*q2*2.0)/(q0*q0+q1*q1-q2*q2-q3*q3));
	h_meas.data[3][0] = q0*q0+q1*q1+q2*q2+q3*q3;

	// Computes linearized measurement equation
	H_Matrix(estimated_states, &H);

	// Computes Kalman gain and Process covariance serially

	// Initializes the sum vector
	mat_zero( &sum, sum.rows, sum.columns );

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
		mat_scalar_mult( 1.0/scalar, &PhT, &temp71 );

		// *** K*PhT' ***
		// PhT2 = PhT' = temp17&
		mat_transpose( &PhT, &temp17 );
		// K*PhT' = temp1*temp2 = temp4
		mat_mult( &temp71, &temp17, &temp77 );
		
		// *** -K*PhT' ***
		mat_scalar_mult( -1.0, &temp77, &temp77_ );

		// *** P = P_ - K*PhT' ***
		mat_add( &estimated_states->P, &temp77_, &estimated_states->P );

		// Updated error covariance matrix
		//mat_copy( &temp4, &estimated_states.P);

		// error(k) = y(k) - h_meas(k)
		mat_scalar_mult( -1.0, &h_meas, &h_meas );
		mat_add( &y, &h_meas, &error );
		// K = temp1
		// K*error(k) = K*( y(k) - h_meas(k) )
		temp11.data[0][0] = error.data[k][0];
		// temp3 = error(k)
		mat_mult( &temp71, &temp11, &temp71 );
		// temp1 = K*error
		mat_add( &sum, &temp71, &sum );
		// sum = s&m + K*( y(k) - h&meas(k) )

	}

//	printf("res = %d f_mount\n", sum.data[0][0]);
	estimated_states->qib.a = estimated_states->qib.a + sum.data[0][0];
	estimated_states->qib.b = estimated_states->qib.b + sum.data[1][0];
	estimated_states->qib.c = estimated_states->qib.c + sum.data[2][0];
	estimated_states->qib.d = estimated_states->qib.d + sum.data[3][0];
	estimated_states->bias_p = sum.data[4][0];
	estimated_states->bias_q = sum.data[5][0];
	estimated_states->bias_r = sum.data[6][0];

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
