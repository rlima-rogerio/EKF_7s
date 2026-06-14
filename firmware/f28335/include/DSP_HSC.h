/* ------------------------------------------------------------------------------
  File: DSP_HSC.h
  Author: Adapted from CH Robotics
  Version: 1.0
  
  Description: Code for interacting with the differential pressure on the HSC.
  Code: HSC-D-RR-N-010MD-2A3
		HSC: 	Serie
		D:		DIP (Dual Inline Pin)
		RR:		Dual radial barbed ports in the same side
		N:		Gases only, no special options
		010MD:	+/- 10 mbar
		2:		I2C, address 0x28
		A:		10% to 90% of 2^14 counts
		3:		3.3V supply voltage
------------------------------------------------------------------------------ */ 

#include "DSP_I2C.h"
#include "stdint.h"

#ifndef	__DSP_HSC_H
#define __DSP_HSC_H

// HSC function calls
int32_t initializeHSC( uint8_t* status_flag );
int32_t getHSCData();

// Register addresses for the HSC
#define HSC_SLAVE_ADDRESS7		0x28	// Differential pressure slave address HSC
#define OUTPUTmin				0x0666 	//    10% of 2^14 counts = 1638
#define OUTPUTmax				0x3999 	//    90% of 2^14 counts = 14745
#define PRESSUREmin				-10.0 	//    -10.0 mbar
#define PRESSUREmax				 10.0 	//     10.0 mbar

#endif

