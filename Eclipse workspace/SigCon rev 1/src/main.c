/*Author(s): Spencer Renwick, Benjamin Amadi
 * Description: Implements a PWM controller on a stm32f0discovery board
 * Undergraduate lab project for ECE 355 @University of Victoria
 * */

//Including Header files
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "diag/Trace.h"
#include <string.h>
#include "cmsis/cmsis_device.h"

// Sample pragmas to cope with warnings. Please note the related line at
// the end of this function, used to pop the compiler diagnostics status.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wmissing-declarations"
#pragma GCC diagnostic ignored "-Wreturn-type"

//Clock boosting function
//Present in every file
void SystemClock48MHz( void )
{
//
// Disable the PLL
//

    RCC->CR &= ~(RCC_CR_PLLON);

//
// Wait for the PLL to unlock
//

    while (( RCC->CR & RCC_CR_PLLRDY ) != 0 );

//
// Configure the PLL for a 48MHz system clock
//

    RCC->CFGR = 0x00280000;

//
// Enable the PLL
//

    RCC->CR |= RCC_CR_PLLON;

//
// Wait for the PLL to lock
//

    while (( RCC->CR & RCC_CR_PLLRDY ) != RCC_CR_PLLRDY );

//
// Switch the processor to the PLL clock source
//

    RCC->CFGR = ( RCC->CFGR & (~RCC_CFGR_SW_Msk)) | RCC_CFGR_SW_PLL;

//
// Update the system with the new clock frequency
//

    SystemCoreClockUpdate();

}

//
//Definitions
//
#define POT_MAX_RES 5000.0f // measured with a multimeter, 680ohms across pot pins, about 1.6kohms when pot set to middle of the turning wheel?
#define POT_MAX_VOL 3.321f // measured with a multimeter, 3.321V across pot pins. Lower limit is 0V

// Clock prescaler for TIM2 timer: no prescaling
#define myTIM2_PRESCALER ((uint16_t)0x0000)

// Maximum possible setting for overflow
#define myTIM2_PERIOD ((uint32_t)0xFFFFFFFF)

//Signal Source bit definition
#define FUNCTION_GENERATOR 0
#define TIMER_555 1

int debounce = 50;
int lastState;

//SPI HAL setup
SPI_HandleTypeDef SPI_Handle;




// Character specifications for LED Display (1 row = 8 bytes = 1 ASCII character)
// Example: to display '4', retrieve 8 data bytes stored in Characters[52][X] row
//          (where X = 0, 1, ..., 7) and send them one by one to LED Display.
// Row number = character ASCII code (e.g., ASCII code of '4' is 0x34 = 52)
unsigned char Characters[][8] = {
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // SPACE
		{0b00000000, 0b00000000, 0b01011111, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // !
		{0b00000000, 0b00000111, 0b00000000, 0b00000111, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // "
		{0b00010100, 0b01111111, 0b00010100, 0b01111111, 0b00010100,0b00000000, 0b00000000, 0b00000000},  // #
		{0b00100100, 0b00101010, 0b01111111, 0b00101010, 0b00010010,0b00000000, 0b00000000, 0b00000000},  // $
		{0b00100011, 0b00010011, 0b00001000, 0b01100100, 0b01100010,0b00000000, 0b00000000, 0b00000000},  // %
		{0b00110110, 0b01001001, 0b01010101, 0b00100010, 0b01010000,0b00000000, 0b00000000, 0b00000000},  // &
		{0b00000000, 0b00000101, 0b00000011, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // '
		{0b00000000, 0b00011100, 0b00100010, 0b01000001, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // (
		{0b00000000, 0b01000001, 0b00100010, 0b00011100, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // )
		{0b00010100, 0b00001000, 0b00111110, 0b00001000, 0b00010100,0b00000000, 0b00000000, 0b00000000},  // *
		{0b00001000, 0b00001000, 0b00111110, 0b00001000, 0b00001000,0b00000000, 0b00000000, 0b00000000},  // +
		{0b00000000, 0b01010000, 0b00110000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // ,
		{0b00001000, 0b00001000, 0b00001000, 0b00001000, 0b00001000,0b00000000, 0b00000000, 0b00000000},  // -
		{0b00000000, 0b01100000, 0b01100000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // .
		{0b00100000, 0b00010000, 0b00001000, 0b00000100, 0b00000010,0b00000000, 0b00000000, 0b00000000},  // /
		{0b00111110, 0b01010001, 0b01001001, 0b01000101, 0b00111110,0b00000000, 0b00000000, 0b00000000},  // 0
		{0b00000000, 0b01000010, 0b01111111, 0b01000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // 1
		{0b01000010, 0b01100001, 0b01010001, 0b01001001, 0b01000110,0b00000000, 0b00000000, 0b00000000},  // 2
		{0b00100001, 0b01000001, 0b01000101, 0b01001011, 0b00110001,0b00000000, 0b00000000, 0b00000000},  // 3
		{0b00011000, 0b00010100, 0b00010010, 0b01111111, 0b00010000,0b00000000, 0b00000000, 0b00000000},  // 4
		{0b00100111, 0b01000101, 0b01000101, 0b01000101, 0b00111001,0b00000000, 0b00000000, 0b00000000},  // 5
		{0b00111100, 0b01001010, 0b01001001, 0b01001001, 0b00110000,0b00000000, 0b00000000, 0b00000000},  // 6
		{0b00000011, 0b00000001, 0b01110001, 0b00001001, 0b00000111,0b00000000, 0b00000000, 0b00000000},  // 7
		{0b00110110, 0b01001001, 0b01001001, 0b01001001, 0b00110110,0b00000000, 0b00000000, 0b00000000},  // 8
		{0b00000110, 0b01001001, 0b01001001, 0b00101001, 0b00011110,0b00000000, 0b00000000, 0b00000000},  // 9
		{0b00000000, 0b00110110, 0b00110110, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // :
		{0b00000000, 0b01010110, 0b00110110, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // ;
		{0b00001000, 0b00010100, 0b00100010, 0b01000001, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // <
		{0b00010100, 0b00010100, 0b00010100, 0b00010100, 0b00010100,0b00000000, 0b00000000, 0b00000000},  // =
		{0b00000000, 0b01000001, 0b00100010, 0b00010100, 0b00001000,0b00000000, 0b00000000, 0b00000000},  // >
		{0b00000010, 0b00000001, 0b01010001, 0b00001001, 0b00000110,0b00000000, 0b00000000, 0b00000000},  // ?
		{0b00110010, 0b01001001, 0b01111001, 0b01000001, 0b00111110,0b00000000, 0b00000000, 0b00000000},  // @
		{0b01111110, 0b00010001, 0b00010001, 0b00010001, 0b01111110,0b00000000, 0b00000000, 0b00000000},  // A
		{0b01111111, 0b01001001, 0b01001001, 0b01001001, 0b00110110,0b00000000, 0b00000000, 0b00000000},  // B
		{0b00111110, 0b01000001, 0b01000001, 0b01000001, 0b00100010,0b00000000, 0b00000000, 0b00000000},  // C
		{0b01111111, 0b01000001, 0b01000001, 0b00100010, 0b00011100,0b00000000, 0b00000000, 0b00000000},  // D
		{0b01111111, 0b01001001, 0b01001001, 0b01001001, 0b01000001,0b00000000, 0b00000000, 0b00000000},  // E
		{0b01111111, 0b00001001, 0b00001001, 0b00001001, 0b00000001,0b00000000, 0b00000000, 0b00000000},  // F
		{0b00111110, 0b01000001, 0b01001001, 0b01001001, 0b01111010,0b00000000, 0b00000000, 0b00000000},  // G
		{0b01111111, 0b00001000, 0b00001000, 0b00001000, 0b01111111,0b00000000, 0b00000000, 0b00000000},  // H
		{0b01000000, 0b01000001, 0b01111111, 0b01000001, 0b01000000,0b00000000, 0b00000000, 0b00000000},  // I
		{0b00100000, 0b01000000, 0b01000001, 0b00111111, 0b00000001,0b00000000, 0b00000000, 0b00000000},  // J
		{0b01111111, 0b00001000, 0b00010100, 0b00100010, 0b01000001,0b00000000, 0b00000000, 0b00000000},  // K
		{0b01111111, 0b01000000, 0b01000000, 0b01000000, 0b01000000,0b00000000, 0b00000000, 0b00000000},  // L
		{0b01111111, 0b00000010, 0b00001100, 0b00000010, 0b01111111,0b00000000, 0b00000000, 0b00000000},  // M
		{0b01111111, 0b00000100, 0b00001000, 0b00010000, 0b01111111,0b00000000, 0b00000000, 0b00000000},  // N
		{0b00111110, 0b01000001, 0b01000001, 0b01000001, 0b00111110,0b00000000, 0b00000000, 0b00000000},  // O
		{0b01111111, 0b00001001, 0b00001001, 0b00001001, 0b00000110,0b00000000, 0b00000000, 0b00000000},  // P
		{0b00111110, 0b01000001, 0b01010001, 0b00100001, 0b01011110,0b00000000, 0b00000000, 0b00000000},  // Q
		{0b01111111, 0b00001001, 0b00011001, 0b00101001, 0b01000110,0b00000000, 0b00000000, 0b00000000},  // R
		{0b01000110, 0b01001001, 0b01001001, 0b01001001, 0b00110001,0b00000000, 0b00000000, 0b00000000},  // S
		{0b00000001, 0b00000001, 0b01111111, 0b00000001, 0b00000001,0b00000000, 0b00000000, 0b00000000},  // T
		{0b00111111, 0b01000000, 0b01000000, 0b01000000, 0b00111111,0b00000000, 0b00000000, 0b00000000},  // U
		{0b00011111, 0b00100000, 0b01000000, 0b00100000, 0b00011111,0b00000000, 0b00000000, 0b00000000},  // V
		{0b00111111, 0b01000000, 0b00111000, 0b01000000, 0b00111111,0b00000000, 0b00000000, 0b00000000},  // W
		{0b01100011, 0b00010100, 0b00001000, 0b00010100, 0b01100011,0b00000000, 0b00000000, 0b00000000},  // X
		{0b00000111, 0b00001000, 0b01110000, 0b00001000, 0b00000111,0b00000000, 0b00000000, 0b00000000},  // Y
		{0b01100001, 0b01010001, 0b01001001, 0b01000101, 0b01000011,0b00000000, 0b00000000, 0b00000000},  // Z
		{0b01111111, 0b01000001, 0b00000000, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // [
		{0b00010101, 0b00010110, 0b01111100, 0b00010110, 0b00010101,0b00000000, 0b00000000, 0b00000000},  // back slash
		{0b00000000, 0b00000000, 0b00000000, 0b01000001, 0b01111111,0b00000000, 0b00000000, 0b00000000},  // ]
		{0b00000100, 0b00000010, 0b00000001, 0b00000010, 0b00000100,0b00000000, 0b00000000, 0b00000000},  // ^
		{0b01000000, 0b01000000, 0b01000000, 0b01000000, 0b01000000,0b00000000, 0b00000000, 0b00000000},  // _
		{0b00000000, 0b00000001, 0b00000010, 0b00000100, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // `
		{0b00100000, 0b01010100, 0b01010100, 0b01010100, 0b01111000,0b00000000, 0b00000000, 0b00000000},  // a
		{0b01111111, 0b01001000, 0b01000100, 0b01000100, 0b00111000,0b00000000, 0b00000000, 0b00000000},  // b
		{0b00111000, 0b01000100, 0b01000100, 0b01000100, 0b00100000,0b00000000, 0b00000000, 0b00000000},  // c
		{0b00111000, 0b01000100, 0b01000100, 0b01001000, 0b01111111,0b00000000, 0b00000000, 0b00000000},  // d
		{0b00111000, 0b01010100, 0b01010100, 0b01010100, 0b00011000,0b00000000, 0b00000000, 0b00000000},  // e
		{0b00001000, 0b01111110, 0b00001001, 0b00000001, 0b00000010,0b00000000, 0b00000000, 0b00000000},  // f
		{0b00001100, 0b01010010, 0b01010010, 0b01010010, 0b00111110,0b00000000, 0b00000000, 0b00000000},  // g
		{0b01111111, 0b00001000, 0b00000100, 0b00000100, 0b01111000,0b00000000, 0b00000000, 0b00000000},  // h
		{0b00000000, 0b01000100, 0b01111101, 0b01000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // i
		{0b00100000, 0b01000000, 0b01000100, 0b00111101, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // j
		{0b01111111, 0b00010000, 0b00101000, 0b01000100, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // k
		{0b00000000, 0b01000001, 0b01111111, 0b01000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // l
		{0b01111100, 0b00000100, 0b00011000, 0b00000100, 0b01111000,0b00000000, 0b00000000, 0b00000000},  // m
		{0b01111100, 0b00001000, 0b00000100, 0b00000100, 0b01111000,0b00000000, 0b00000000, 0b00000000},  // n
		{0b00111000, 0b01000100, 0b01000100, 0b01000100, 0b00111000,0b00000000, 0b00000000, 0b00000000},  // o
		{0b01111100, 0b00010100, 0b00010100, 0b00010100, 0b00001000,0b00000000, 0b00000000, 0b00000000},  // p
		{0b00001000, 0b00010100, 0b00010100, 0b00011000, 0b01111100,0b00000000, 0b00000000, 0b00000000},  // q
		{0b01111100, 0b00001000, 0b00000100, 0b00000100, 0b00001000,0b00000000, 0b00000000, 0b00000000},  // r
		{0b01001000, 0b01010100, 0b01010100, 0b01010100, 0b00100000,0b00000000, 0b00000000, 0b00000000},  // s
		{0b00000100, 0b00111111, 0b01000100, 0b01000000, 0b00100000,0b00000000, 0b00000000, 0b00000000},  // t
		{0b00111100, 0b01000000, 0b01000000, 0b00100000, 0b01111100,0b00000000, 0b00000000, 0b00000000},  // u
		{0b00011100, 0b00100000, 0b01000000, 0b00100000, 0b00011100,0b00000000, 0b00000000, 0b00000000},  // v
		{0b00111100, 0b01000000, 0b00111000, 0b01000000, 0b00111100,0b00000000, 0b00000000, 0b00000000},  // w
		{0b01000100, 0b00101000, 0b00010000, 0b00101000, 0b01000100,0b00000000, 0b00000000, 0b00000000},  // x
		{0b00001100, 0b01010000, 0b01010000, 0b01010000, 0b00111100,0b00000000, 0b00000000, 0b00000000},  // y
		{0b01000100, 0b01100100, 0b01010100, 0b01001100, 0b01000100,0b00000000, 0b00000000, 0b00000000},  // z
		{0b00000000, 0b00001000, 0b00110110, 0b01000001, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // {
		{0b00000000, 0b00000000, 0b01111111, 0b00000000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // |
		{0b00000000, 0b01000001, 0b00110110, 0b00001000, 0b00000000,0b00000000, 0b00000000, 0b00000000},  // }
		{0b00001000, 0b00001000, 0b00101010, 0b00011100, 0b00001000,0b00000000, 0b00000000, 0b00000000},  // ~
		{0b00001000, 0b00011100, 0b00101010, 0b00001000, 0b00001000,0b00000000, 0b00000000, 0b00000000}   // <-
	};
// LED Display initialization commands given by manufacturer
unsigned char oled_init_cmds[] =
{
    0xAE,
    0x20, 0x00,
    0x40,
    0xA0 | 0x01,
    0xA8, 0x40 - 1,
    0xC0 | 0x08,
    0xD3, 0x00,
    0xDA, 0x32,
    0xD5, 0x80,
    0xD9, 0x22,
    0xDB, 0x30,
    0x81, 0xFF,
    0xA4,
    0xA6,
    0xAD, 0x30,
    0x8D, 0x10,
    0xAE | 0x01,
    0xC0,
    0xA0
};

//
//Global variables
//
unsigned int Freq = 0; //Measured frequency value
unsigned int Res = 0; //Measured resistance value

float pot_voltage, pot_resistance; //Potentiometer Resistance
uint16_t ADC_value; // ADC() data register value

volatile uint32_t timerPulses = 0; //Number of clock pulses a timer elapses

//Indication if TIM2 has been started
volatile uint32_t timerTriggered = 0;

//Signal source set to function generator by default
volatile uint16_t signalSource = FUNCTION_GENERATOR; // FUNCTION_GENERATOR or TIMER_555


//
//Peripheral function declarations
//

//SPI OLED
void gpio_Init( void );
void spi_Init( void );
void TIM3_Init(void);
void led_Startup_Config(void);

void refresh_OLED( void );
void delay (int delay);

void oled_Write(unsigned char);
void oled_Write_Cmd(unsigned char);
void oled_Write_Data(unsigned char);
char Fn[] ="Fn Generator";
char timer[] ="555 Timer";




//ADC / DAC
void ADC_Init(void);
uint16_t ADC_Read(void);
void DAC_Init(void);
void DAC_Write(uint16_t);

//Signal select
void SelectExternalSource(void);

//Frequency Measurement
void IRQ_Config(void);
void TIM2_Config();



int
main(int argc, char* argv[])
{
	SystemClock48MHz();

	trace_printf("System clock: %uHz\n", SystemCoreClock);
	trace_printf("Standard Peripheral Library version %d.%d.%d\n",
	        __STM32F0_DEVICE_VERSION_MAIN,
	        __STM32F0_DEVICE_VERSION_SUB1,
	        __STM32F0_DEVICE_VERSION_SUB2 );
	//Startup Sequence
	TIM2_Config();
	TIM3_Init();
	gpio_Init();
	IRQ_Config();

	ADC_Init();
	DAC_Init();
	spi_Init();
	led_Startup_Config();

	//Application script
	while(1){

		//read adc potentiometer voltage through polling
		ADC_value = ADC_Read();

		//calculate digital value of pot voltage from ADC read
		pot_voltage = ((float)ADC_value / 4095.0f) * POT_MAX_VOL;

		//calculate digital value of pot resistance from ADC read
		pot_resistance = ((float)ADC_value / 4095.0f) * POT_MAX_RES;
		Res = pot_resistance;

		// for testing
		//trace_printf("ADC Voltage: %f V, ", pot_voltage);
		//trace_printf("ADC Resistance: %f Ohms\n", pot_resistance);

		//write DAC value to PA4 output
		DAC_Write(ADC_value); // oscilloscope reads from PA4 a max output of 2.95V

		refresh_OLED();

	}
}


//Author: Benjamin Amadi
//Purpose: Initialize GPIOB 8,9,11,13,15 for SPI MOSI
//Registers/ Peripherals accessed: RCC->AHBENR, GPIOB->MODER, GPIOB->AFRH

void gpio_Init(void){
	//enable clock for GPIOA peripheral
	RCC->AHBENR |= RCC_AHBENR_GPIOAEN;
	//Set port pin mode GPIOA
	GPIOA->MODER |= 0x3; //configure PA0 as analog input, user button
	GPIOA->MODER |= 0xC; //configure PA1 as analog input, potentiometer ADC IN
	GPIOA->MODER |= 0x300; //configure PA4 as analog output, DAC OUT
	//Enable clock. RCC->A...
	RCC->AHBENR |= RCC_AHBENR_GPIOBEN;
	//Set port pin mode. GPIO->MODER
	GPIOB->MODER |= (GPIO_MODER_MODER8_0 | GPIO_MODER_MODER9_0 | GPIO_MODER_MODER11_0 | 0x2UL << GPIO_MODER_MODER13_Pos | 0x2UL << GPIO_MODER_MODER15_Pos );
	//Set AF0 for PB13 and 15. AFH[1]->
	GPIOB->AFR[1] = 0x00000000;


}

//Author: Spencer Renwick
//Purpose: Initialize ADC peripheral
//Registers/ Peripherals accessed: RCC->APB2ENR, ADC
void ADC_Init() {
	RCC->APB2ENR |= RCC_APB2ENR_ADCEN;

	ADC1->CHSELR = ADC_CHSELR_CHSEL1;

	ADC1->CR = ADC_CR_ADEN;
	//wait for ADRDY = 1 before proceeding with the conversion
	while( !(ADC1->ISR &= ADC_ISR_ADRDY) );
	ADC1->SMPR = 1;
}

void DAC_Init() {
	//enable DAC peripheral clock
	RCC->APB1ENR |= RCC_APB1ENR_DACEN;
	//enable DAC
	DAC->CR = DAC_CR_EN1;
}

uint16_t ADC_Read() {
	//start polling
	ADC1->CR |= ADC_CR_ADSTART;
	//continue polling until end of conversion flag comes up
	while( !(ADC1->ISR & ADC_ISR_EOC) );

	return (uint16_t)ADC1->DR;
}

void DAC_Write(uint16_t ADC_value) {
	DAC->DHR12R1 = ADC_value;
}



//Author: Benjamin Amadi
//Purpose: Initialize the SPI connection through HAL
//Registers/Peripherals accessed: RCC->APB1ENR,SPI2
void spi_Init( void ){
	//Enable clock. RCC->APB1ENR
	RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;
	//Call SPI typedef code
    SPI_Handle.Instance = SPI2;

    SPI_Handle.Init.Direction = SPI_DIRECTION_1LINE;
    SPI_Handle.Init.Mode = SPI_MODE_MASTER;
    SPI_Handle.Init.DataSize = SPI_DATASIZE_8BIT;
    SPI_Handle.Init.CLKPolarity = SPI_POLARITY_LOW;
    SPI_Handle.Init.CLKPhase = SPI_PHASE_1EDGE;
    SPI_Handle.Init.NSS = SPI_NSS_SOFT;
    SPI_Handle.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
    SPI_Handle.Init.FirstBit = SPI_FIRSTBIT_MSB;
    SPI_Handle.Init.CRCPolynomial = 7;
	//Initialize SPI interface
    HAL_SPI_Init( &SPI_Handle );
	//Enable the SPI
    __HAL_SPI_ENABLE( &SPI_Handle );


}
//Author: Benjamin Amadi
//Purpose: Manufacturer recommended startup procedure for SSD1306 OLED
//Registers/Peripherals accessed: GPIOB11, SPI2
void led_Startup_Config(void){
	//Drive PB11 low. GPIOB->BSSR = 1
    GPIOB->BSRR |= GPIO_BSRR_BR_11;
	//Run a 40k for loop iteration or implement a 10ms timer
   for(int i = 0; i >=40000; i++){}
	//Drive PB11 high GPIOB->IDR11 = 1
    GPIOB->ODR = GPIO_ODR_11;
	//Run a 40k for loop iteration or implement a 10ms timer
    for(int i = 0; i >=40000; i++){}
	//Send initialization commands to LED Display
    for ( unsigned int i = 0; i < sizeof( oled_init_cmds ); i++ )
    {
        oled_Write_Cmd( oled_init_cmds[i] );
    }
    //Change d/c# to 1 for data (PB9)
    GPIOB->BSRR = GPIO_BSRR_BS_9;
	//Fill LED Display data memory (GDDRAM) with zeros:
   /* - for each PAGE = 0, 1, ..., 7
        set starting SEG = 0
        call oled_Write_Data( 0x00 ) 128 times
    */

   for(unsigned int PAGE = 0; PAGE <= 7; PAGE++){
	   oled_Write_Cmd(0xB0+PAGE);
	   oled_Write_Cmd(0x00);
        for(unsigned int SEG = 0; SEG <= 127; SEG++){
            oled_Write_Data(0x00);
        }
   }


}
//Author: Benjamin Amadi
//Purpose: Write to Oled
//Registers/Peripherals accessed: SPI2
void oled_Write( unsigned char Value )
{

    /* Wait until SPI2 is ready for writing (TXE = 1 in SPI2_SR) */
    //Check for flag using bitmask
    //int txeBitmask =
    while(!(SPI2->SR & SPI_SR_TXE)) {}


    /* Send one 8-bit character:
       - This function also sets BIDIOE = 1 in SPI2_CR1
    */
   SPI2->CR1 |= SPI_CR1_BIDIOE;
    HAL_SPI_Transmit( &SPI_Handle, &Value, 1, HAL_MAX_DELAY );


    /* Wait until transmission is complete (TXE = 1 in SPI2_SR) */
    while(!(SPI2->SR & SPI_SR_TXE)) {}

}
//Author: Benjamin Amadi
//Purpose: Send a COMMAND BITS
//Registers/Peripherals accessed: SPI2,GPIOB
void oled_Write_Cmd( unsigned char cmd )
{
    // make PB8 = CS# = 1
    GPIOB->BSRR |= GPIO_BSRR_BS_8;
     // make PB9 = D/C# = 0
    GPIOB->BSRR |= GPIO_BSRR_BR_9;
// make PB8 = CS# = 0
    GPIOB->BSRR |= GPIO_BSRR_BR_8;
    oled_Write( cmd );
     // make PB8 = CS# = 1
     GPIOB->BSRR |= GPIO_BSRR_BS_8;



}
//Author: Benjamin Amadi
//Purpose: Send a DATA BITS
//Registers/Peripherals accessed: SPI2,GPIOB
void oled_Write_Data( unsigned char data )
{
     // make PB8 = CS# = 1
    GPIOB->BSRR |= GPIO_BSRR_BS_8;
     // make PB9 = D/C# = 1
    GPIOB->BSRR |= GPIO_BSRR_BS_9;
     // make PB8 = CS# = 0
    GPIOB->BSRR |= GPIO_BSRR_BR_8;
    oled_Write( data );
     // make PB8 = CS# = 1
    GPIOB->BSRR |= GPIO_BSRR_BS_8;



}

//Author:	 Benjamin Amadi
//Purpose: pretty obvious
//Registers/Peripherals accessed: GPIOB, SPI2.
//Future: use tim3 for delay instead of 40k iteration for loop DONE
void refresh_OLED( void )
{
	//---------------------------------------------------------
	//Reset Display betwwn refreshes, NOT implemented, disruptive
	/*for(unsigned int PAGE = 0; PAGE <= 7; PAGE++){
		   oled_Write_Cmd(0xB0+PAGE);
		   oled_Write_Cmd(0x00);
	        for(unsigned int SEG = 0; SEG <= 127; SEG++){
	            oled_Write_Data(0x00);
	        }
	   }*/

	//--------------------------------------------------------
//COMMMENTED OUT
	// Buffer size = at most 16 characters per PAGE + terminating '\0'
		   char Buffer[17];

	    //snprintf( Buffer, sizeof( Buffer ), "R: %5u Ohms", Res );
	    /* Buffer now contains your character ASCII codes for LED Display
	       - select PAGE (LED Display line) and set starting SEG (column)
	       - for each c = ASCII code = Buffer[0], Buffer[1], ...,
	           send 8 bytes in Characters[c][0-7] to LED Display
	    */
	    //Select page



	    snprintf( Buffer, sizeof( Buffer ), "R: %5u Ohms", Res );

	    	oled_Write_Cmd(0xB2);
	    	oled_Write_Cmd(0x03);
	    	oled_Write_Cmd(0x10);

	            for(int i = 0; (Buffer[i] != '\0'); i++){
	                for( int j = 0; j <= 7; j++){
	                    oled_Write_Data( Characters [Buffer[i]] [j]);
	                }
	            }

	    snprintf( Buffer, sizeof( Buffer ), "F: %5u Hz", Freq );
	    /* Buffer now contains your character ASCII codes for LED Display
	       - select PAGE (LED Display line) and set starting SEG (column)
	       - for each c = ASCII code = Buffer[0], Buffer[1], ...,
	           send 8 bytes in Characters[c][0-7] to LED Display
	    */
	    oled_Write_Cmd(0xB4);
		oled_Write_Cmd(0x03);
		oled_Write_Cmd(0x10);

		//oled_Write_Cmd(0xB4);
	        for(int i = 0; (Buffer[i] != '\0'); i++){
	            for( int j = 0; j <= 7; j++){
	                oled_Write_Data( Characters [Buffer[i]] [j]);
	            }
	        }




	  if(signalSource){//555 timer
	snprintf( Buffer, sizeof( Buffer ), "%-15s",timer );

	  }
	  else{
		  snprintf( Buffer, sizeof( Buffer ), "%-15s",Fn );
	  }

	     oled_Write_Cmd(0xB0);
	  	oled_Write_Cmd(0x03);
	  	oled_Write_Cmd(0x10);

	  	//oled_Write_Cmd(0xB4);
	          for(int i = 0; (Buffer[i] != '\0'); i++){
	              for( int j = 0; j <= 7; j++){
	                  oled_Write_Data( Characters [Buffer[i]] [j]);
	              }
	          }




	          for(int i = 0; i >=40000; i++){}
          //while(!(TIM3->SR&TIM_SR_UIF)){}
        //  TIM3->SR&=~TIM_SR_UIF;
}


//Author:	Benjamin Amadi
//Purpose: External interrupt config
//Registers/Peripherals accessed: RCC, GPIOA,B,SYSCFG,EXTI
//Future: use tim3 for delay instead of 40k iteration for loop DONE
void IRQ_Config(void)
{
//
// Enable clocks for GPIOA, GPIOB and SYSCFG
//
    RCC->AHBENR |= RCC_AHBENR_GPIOBEN;
    RCC->AHBENR |= RCC_AHBENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGCOMPEN;

    GPIOA->MODER &= 0xFFFFFFFC;     // Set PA0 as an input with no pull-up/down
    GPIOA->PUPDR &= 0xFFFFFFFC;

    GPIOB->MODER &= 0xFFFFFFCF;     // Set PB2 as an input with no pull-up/down
    GPIOB->PUPDR &= 0xFFFFFFCF;

    GPIOB->MODER &= 0xFFFFFF6F;		// Set PB3 as an input with no pull-up/down
    GPIOB->PUPDR &= 0xFFFFFF6F;

    // Select PA0, PB2, PB3 as the interrupt source
    SYSCFG->EXTICR[0] = 0x00001100;

    EXTI->IMR |= ((uint32_t)0x00000001);    // user button Interrupt enabled
    EXTI->RTSR |= ((uint32_t)0x00000001);   // Rising-edge trigger

    SelectExternalSource();
}

void SelectExternalSource()
{


// Disable both frequency measurement inputs

    EXTI->IMR &= ~((uint32_t)0x0000000C);
    EXTI->RTSR &= ~((uint32_t)0x0000000C);

// Set NVIC Priorities

    NVIC_SetPriority(EXTI0_1_IRQn, 1);
    NVIC_SetPriority(EXTI2_3_IRQn, 2);

// Enable IRQ Channel for EXTI2(IRQ6)

    NVIC_EnableIRQ(EXTI0_1_IRQn);
    NVIC_EnableIRQ(EXTI2_3_IRQn);


// Configure EXTI2 line for function generator signal

    if( signalSource == FUNCTION_GENERATOR ) {
    	EXTI->IMR |= ((uint32_t)0x00000004);    // function gen EXTI2 Interrupt enabled
    	EXTI->RTSR |= ((uint32_t)0x00000004);   // Rising-edge trigger

    } else { // TIMER_555
    	EXTI->IMR |= ((uint32_t)0x00000008);    // 555 timer EXTI3 Interrupt enabled
    	EXTI->RTSR |= ((uint32_t)0x00000008);   // Rising-edge trigger


    }

}

//USER button interrupt handler
void EXTI0_1_IRQHandler() {
	lastState = TIM3->CNT;

	//if ((TIM3->CNT - lastState) > debounce){

	if( (EXTI->PR & EXTI_PR_PR0) != 0 ) {
		EXTI->PR = EXTI_PR_PR0;

		signalSource ^= 1;

		trace_printf("USER Button Pressed\n");

		SelectExternalSource();
	}
	//lastState = TIM3->CNT;
	//}


}

//Author(s):
//Purpose:
//Registers/Peripherals Accessed:

void TIM2_Config()
{
//
// Enable clock for TIM2 peripheral
//
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

//
// Configure TIM2: buffer auto-reload, count up, stop on overflow,
// enable update events, interrupt on overflow only
//
    TIM2->CR1 = ((uint16_t)0x008C);

//
// Set clock prescaler value
//
    TIM2->PSC = myTIM2_PRESCALER;

//
// Set auto-reloaded delay
//
    TIM2->ARR = myTIM2_PERIOD;

//
// Update timer registers
//
    TIM2->EGR = ((uint16_t)0x0001);

//
// Assign TIM2 interrupt priority = 0 in NVIC
//
    NVIC_SetPriority(TIM2_IRQn, 0);

//
// Same as: NVIC->IP[3] = ((uint32_t)0x00FFFFFF);
//
// Enable TIM2 interrupts in NVIC
//
    NVIC_EnableIRQ(TIM2_IRQn);

//
// Same as: NVIC->ISER[0] = ((uint32_t)0x00000800)
//

//
// Enable update interrupt generation
//
    TIM2->DIER |= TIM_DIER_UIE;
}






//Author(s):
//Purpose:
//Registers/Peripherals Accessed:

//
//  Interrupt handler for function generator or 555 timer
//

void EXTI2_3_IRQHandler()
{
    double
        sigFrequency = 0;

    unsigned int
        int_mask;

//
// Check if EXTI2 interrupt pending flag is indeed set
//
    if ((EXTI->PR &  EXTI_PR_PR2 ) != 0)
    {

//
// Stop timer
//
        TIM2->CR1 &= ~(TIM_CR1_CEN);

//
// First edge reset the count and start the timer
//
        if (timerTriggered == 0)
        {
            timerPulses = 0;
            timerTriggered = 1;

            TIM2->CNT = 0x00000000;             // Clear count register
            TIM2->CR1 |= TIM_CR1_CEN;           // Start timer
        }

//
// Second edge stop the counter and compute the period and frequency
//
        else
        {
            timerPulses = TIM2->CNT;
            int_mask = EXTI->IMR &  EXTI_IMR_MR2;
            EXTI->IMR &= ~EXTI_IMR_MR2;              // Mask EXTI2 interrupts


            timerTriggered = 0;
            sigFrequency = ((double)SystemCoreClock)/ ((double)timerPulses);
            Freq = (unsigned int)(round(sigFrequency));


            trace_printf( "%10d %8.1f\r", timerPulses, sigFrequency );

//
// Unmask EXTI2 interrupts
//
            EXTI->IMR |= ( EXTI->IMR & ~EXTI_IMR_MR2 ) | int_mask;
        }

//
// Clear pending interrupt flag
//
        EXTI->PR = EXTI_PR_PR2;

    }
    else if((EXTI->PR &  EXTI_PR_PR3 ) != 0) { // 555TIMER interrupt was triggered instead

    	//
    	// Stop timer
    	//
    	        TIM2->CR1 &= ~(TIM_CR1_CEN);

    	//
    	// First edge reset the count and start the timer
    	//
    	        if (timerTriggered == 0)
    	        {
    	            timerPulses = 0;
    	            timerTriggered = 1;

    	            TIM2->CNT = 0x00000000;             // Clear count register
    	            TIM2->CR1 |= TIM_CR1_CEN;           // Start timer
    	        }

    	//
    	// Second edge stop the counter and compute the period and frequency
    	//
    	        else
    	        {
    	            timerPulses = TIM2->CNT;
    	            int_mask = EXTI->IMR &  EXTI_IMR_MR3;
    	            EXTI->IMR &= ~EXTI_IMR_MR3;              // Mask EXTI3 interrupts


    	            timerTriggered = 0;
    	            sigFrequency = ((double)SystemCoreClock)/ ((double)timerPulses);
    	            Freq = (unsigned int)(round(sigFrequency));


    	            trace_printf( "%10d %8.1f\r", timerPulses, sigFrequency );

    	//
    	// Unmask EXTI3 interrupts
    	//
    	            EXTI->IMR |= ( EXTI->IMR & ~EXTI_IMR_MR3 ) | int_mask;
    	        }

    	//
    	// Clear pending interrupt flag
    	//
    	        EXTI->PR = EXTI_PR_PR3;

    }
}


//Author(s):
//Purpose:
//Registers/Peripherals Accessed:
//
// This handler is declared in system/src/cmsis/vectors_stm32f0xx.c
//
void TIM2_IRQHandler()
{
//
// Check if update interrupt flag is indeed set
//
    if ((TIM2->SR & TIM_SR_UIF) != 0)
    {
        trace_printf("\n*** Overflow! ***\n");

        TIM2->SR &= ~(TIM_SR_UIF);              // Clear update interrupt flag
        TIM2->CNT = 0;
        TIM2->CR1 |= TIM_CR1_CEN;               // Restart stopped timer
    }
}


//Author: Benjamin Amadi
//Purpose: Init TIM3
//Registers/Peripherals accessed: RCC,TIM3
//https://blog.embeddedexpert.io/working-with-stm32-and-timers-delay-using-timer/

void TIM3_Init(void){
	RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
	TIM3->PSC=47999;
	TIM3->ARR = 0XFFFFFFFFF;

    TIM3->EGR = ((uint16_t)0x0001);

//
// Assign TIM2 interrupt priority = 0 in NVIC
//
    NVIC_SetPriority(TIM3_IRQn, 0);

//
// Same as: NVIC->IP[3] = ((uint32_t)0x00FFFFFF);
//
// Enable TIM2 interrupts in NVIC
//
    NVIC_EnableIRQ(TIM3_IRQn);

//
// Same as: NVIC->ISER[0] = ((uint32_t)0x00000800)
//

//
// Enable update interrupt generation
//
    TIM3->DIER |= TIM_DIER_UIE;
//TIM3->CR1 |= TIM_CR1_CEN;

}
void TIM3_IRQHandler()
{
//
// Check if update interrupt flag is indeed set
//
    if ((TIM3->SR & TIM_SR_UIF) != 0)
    {
        trace_printf("\n*** Overflow! ***\n");

        TIM3->SR &= ~(TIM_SR_UIF);              // Clear update interrupt flag
        TIM3->CNT = 0;
        TIM3->CR1 |= TIM_CR1_CEN;               // Restart stopped timer
    }
}

void delay (int delay){
	TIM3->ARR=delay;

}


#pragma GCC diagnostic pop
