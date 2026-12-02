/*
*   by dl8mcg Jan. 2025 to Nov. 2026
*/

#pragma once

#ifndef CONFIG_H
#define CONFIG_H

#include <stdbool.h>
#include <stdint.h>

#define FRAMES_PER_BUFFER 1024 
//#define SAMPLING_RATE 8000.0f 
//#define SAMPLING_RATE 38400.0f 
//#define SAMPLING_RATE 44100.0f 
#define SAMPLING_RATE 48000.0f 
//#define SAMPLING_RATE 57600.0f
//#define SAMPLING_RATE 76800.0f
//#define SAMPLING_RATE 96000.0f
//#define SAMPLING_RATE 115200.0f
//#define SAMPLING_RATE 134400.0f
//#define SAMPLING_RATE 153600.0f
//#define SAMPLING_RATE 172800.0f
//#define SAMPLING_RATE 192000.0f
//#define SAMPLING_RATE 384000.0f

#define demod_int false  // false = float-Version, true = integer-Version

#define DEBUG 1


#endif // CONFIG_H
