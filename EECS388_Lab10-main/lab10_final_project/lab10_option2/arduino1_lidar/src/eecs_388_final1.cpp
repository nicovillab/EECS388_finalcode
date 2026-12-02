/******************************************************************************
 *   Header Includes
 *******************************************************************************/
#include <Arduino.h>
#include <stdint.h>
#include <stdio.h>

#include "eecs_388_lib.h"

/* Set to 1 to print the distance to the serial monitor (unplug Arduino2 first),
   0 to send the distance bytes to Arduino2 */
#define DEBUG_PRINT     (0)

#define FRAME_SIZE      (9)       /* TFmini sends 9 bytes per measurement */

/******************************************************************************
 *   Global variables (shared with the ISR, so they are volatile)
 *******************************************************************************/
volatile uint8_t byte_count = 0;        /* which byte of the frame we are on */
volatile uint8_t dist_low = 0;          /* distance low byte */
volatile uint8_t dist_high = 0;         /* distance high byte */
volatile uint8_t new_dist = 0;          /* 1 when a full frame was received */

/******************************************************************************
 *  Bonus 3: INTERRUPT SERVICE ROUTINE. The ATmega328P jumps here every time
 *  one byte from the LiDAR lands in UDR0.
 *      Frame: 'Y' 'Y' Dist_L Dist_H Strength_L Strength_H Reserved Quality Checksum
 *      Same steps as Lab 4, just one byte per interrupt instead of a loop.
 *******************************************************************************/
ISR(USART_RX_vect)
{
// The byte is already in UDR0, so ser_read() returns right away
char data = ser_read();

// Bytes 0 and 1: wait for the two 'Y' header bytes
if( byte_count < 2 )
    {
    if( data == 'Y' )
        {
        byte_count++;
        }
    else
        {
        byte_count = 0;             // not a header, start over
        }
    return;
    }

// Bytes 2 and 3: the distance
if( byte_count == 2 )
    {
    dist_low = (uint8_t)data;
    }
else if( byte_count == 3 )
    {
    dist_high = (uint8_t)data;
    }

// Bytes 4-8: strength, reserved, quality, checksum are skipped like in Lab 4
byte_count++;

if( byte_count == FRAME_SIZE )
    {
    new_dist = 1;                   // tell loop() a new distance is ready
    byte_count = 0;
    }
}

/******************************************************************************
 *   Function: setup() - Initializes the Arduino System
 *      Pre condition:
 *          Hardware must be properly connected (sensors, LEDS, etc.)
 *      Post condition:
 *          Runs initialization calls one time on power up
 *          UART is set to 115200 baud with the receive interrupt on
 *******************************************************************************/
void setup()
{
// Task 1: uart_init() is set to 115200 baud to match the TFmini
uart_init();

// Bonus 3: read the LiDAR with the UART receive interrupt
enable_uart_interrupt();
enable_interrupt();

return;
}

/******************************************************************************
 *   Function: loop() - Main execution loop
 *      Pre condition:
 *          setup() has been executed and system is initialized
 *      Post condition:
 *          Performs a single iteration of the system's function
 *          Repeates indefinetely unless the board is reset or powered off
 *******************************************************************************/
void loop()
{
uint16_t dist = 0;              /* LIDAR distance data is 16 bits. */

#if DEBUG_PRINT
ser_printline("Setup completed.");
ser_write( '\n' );
#endif

while( 1 )
    {
    if( new_dist )
        {
        // Copy both bytes with interrupts off so the ISR can't
        // change one of them while we are combining them
        disable_interrupt();
        dist = (uint16_t)dist_low | ((uint16_t)dist_high << 8);
        new_dist = 0;
        enable_interrupt();

#if DEBUG_PRINT
        // Task 1: print the measured value to the console (i.e. the serial monitor)
        ser_printf("Distance: %u cm", dist);
#else
        // Task 3: Send the distance to Arduino2 the same way the LiDAR does:
        // two 'Y' header bytes, then the low byte and the high byte
        ser_write('Y');
        ser_write('Y');
        ser_write((char)(dist & 0xFF));
        ser_write((char)(dist >> 8));
#endif
        }
    }

return;
}
