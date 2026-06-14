/* ------------------------------------------------------------------------------
  File: DSP_HMC.h
  Author: Adapted from CH Robotics
  Version: 1.0
  
  Description: Preprocessor definitions and function declarations for chr6dm_HMC.c
------------------------------------------------------------------------------ */ 

#ifndef	__DSP_HMC
#define __DSP_HMC

// HMC5843 function calls
int32_t initializeHMC( uint8_t* status_flag );
int32_t getHMCData( void );

#define		MAG_SLAVE_ADDRESS7	0x1E

#define 	HMC_REG0_FAILED 	1
#define 	HMC_REG1_FAILED		2
#define 	HMC_REG2_FAILED		3	

extern uint8_t gHMC_Initialized;

#endif
