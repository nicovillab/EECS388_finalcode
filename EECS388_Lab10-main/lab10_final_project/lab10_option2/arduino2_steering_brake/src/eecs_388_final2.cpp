/******************************************************************************
 *   Header Includes
 *******************************************************************************/
#include <Arduino.h>
#include <stdint.h>
#include <stdio.h>

#include "eecs_388_lib.h"

/******************************************************************************
 *   Constant definitions
 *******************************************************************************/

/*ServoMotor constants*/
#define SERVO_PULSE_MAX (2400)    /* 2400 us */
#define SERVO_PULSE_MIN (544)     /* 544 us */
#define SERVO_PERIOD    (20000)   /* 20000 us (20ms) */
#define MIN_ANGLE       (0)       /* degrees */
#define MAX_ANGLE       (180)     /* degrees */
#define US_PER_TICK     (4)       /* Timer1 with /64 prescaler = 4us per tick (Lab 9) */

/* Pins */
#define RED_LED         (GPIO_13)
#define GREEN_LED       (GPIO_12)
#define BLUE_LED        (GPIO_11)
#define SERVO_PIN       (GPIO_6)
#define BUTTON_PIN      (GPIO_2)  /* other side of the button goes to GND */

/* Brake states (Task 2) */
#define SAFE_STATE      (0)       /* > 200 cm:   Green */
#define BRAKE_LIGHTLY   (1)       /* 100-200 cm: Yellow (Red + Green) */
#define BRAKE_HARD      (2)       /* 60-100 cm:  Red */
#define UNSAFE_STATE    (3)       /* <= 60 cm:   Flashing Red */

/* Timing, counted in 20ms servo periods */
#define LED_PERIODS     (5)       /* 5 x 20ms = 100ms LED update */
#define ANGLE_PERIODS   (50)      /* 50 x 20ms = 1s per steering angle (same as Lab 5) */

#define NUM_ANGLES      (11)

/******************************************************************************
 *   Global variables
 *******************************************************************************/

/* Task 3: distance received from Arduino1. Starts at 0 so the car shows
   "stop" until the first real reading arrives */
uint16_t distance = 0;

/* Bonus 4: filled in by the UART receive ISR */
volatile uint8_t rx_count = 0;          /* which byte of the message is next */
volatile uint8_t rx_low = 0;            /* distance low byte */
volatile uint8_t rx_high = 0;           /* distance high byte */
volatile uint8_t new_dist = 0;          /* 1 when a full message was received */

/* Task 2 / Bonus 1: brake LED state (set in loop, used in the ISR) */
volatile uint8_t led_state = UNSAFE_STATE;
volatile uint8_t flash_on = 0;

/* Task 4 / Bonus 2: servo PWM */
volatile uint16_t servo_pulse = 1500;   /* high time in us */
volatile uint8_t pwm_high = 0;          /* 1 while the PWM pin is high */
volatile uint8_t period_count = 0;      /* 20ms periods since last LED update */
volatile uint8_t angle_count = 0;       /* 20ms periods since last angle change */

/* Task 5: on/off button */
volatile uint8_t system_on = 1;         /* 1 = running, 0 = off */
volatile uint8_t last_button = ON;      /* pull-up means not pressed reads ON */

/* Task 4: steering angles from the lab sheet */
int angle_values[NUM_ANGLES] = {10, 25, 75, 45, 100, 40, 125, 15, 150, 50, 170};
volatile uint8_t angle_index = 0;

/******************************************************************************
 *   Local function prototypes
 *******************************************************************************/
static void auto_brake();
static void steering(int pos);
static void update_leds();
static void check_button();

/******************************************************************************
 *  Bonus 4: INTERRUPT SERVICE ROUTINE. The ATmega328P jumps here every time
 *  one byte from Arduino1 lands in UDR0.
 *      Message: 'Y' 'Y' dist_low dist_high
 *******************************************************************************/
ISR(USART_RX_vect)
{
// The byte is already in UDR0, so ser_read() returns right away
char data = ser_read();

// Bytes 0 and 1: wait for the two 'Y' header bytes
if( rx_count < 2 )
    {
    if( data == 'Y' )
        {
        rx_count++;
        }
    else
        {
        rx_count = 0;               // not a header, start over
        }
    return;
    }

// Bytes 2 and 3: the distance
if( rx_count == 2 )
    {
    rx_low = (uint8_t)data;
    rx_count++;
    }
else
    {
    rx_high = (uint8_t)data;
    new_dist = 1;                   // tell loop() a new distance is ready
    rx_count = 0;
    }
}

/******************************************************************************
 *  Bonus 2: INTERRUPT SERVICE ROUTINE. The ATmega328P jumps here when TCNT1 == OCR1A
 *      Timer based PWM for the servo (no delay()). Each time it runs we flip
 *      the servo pin and use set_cycles() to load how long until the next flip:
 *          - HIGH for servo_pulse us
 *          - LOW for the rest of the 20ms period
 *      Every 20ms period is also counted to time the LEDs (Bonus 1),
 *      the steering angles and the button.
 *******************************************************************************/
ISR(TIMER1_COMPA_vect)
{
if( pwm_high )
    {
    // End of the pulse, stay LOW for the rest of the period
    gpio_write(SERVO_PIN, OFF);
    set_cycles((SERVO_PERIOD - servo_pulse) / US_PER_TICK - 1);
    pwm_high = 0;
    return;
    }

// Start of a new 20ms period
check_button();

// Only send the pulse when the system is on, otherwise the servo goes limp
if( system_on )
    {
    gpio_write(SERVO_PIN, ON);
    }
set_cycles(servo_pulse / US_PER_TICK - 1);
pwm_high = 1;

// Bonus 1: update the LEDs every 100ms
period_count++;
if( period_count >= LED_PERIODS )
    {
    period_count = 0;
    update_leds();
    }

// Task 4: move to the next angle every 1s (only while the system is on)
if( system_on )
    {
    angle_count++;
    if( angle_count >= ANGLE_PERIODS )
        {
        angle_count = 0;
        angle_index++;
        if( angle_index >= NUM_ANGLES )
            {
            angle_index = 0;        // repeat back at the beginning
            }
        steering(angle_values[angle_index]);
        }
    }
}

/******************************************************************************
 *   Function: check_button() - Task 5: On/Off Button
 *      Pre condition:
 *          BUTTON_PIN is configured as INPUT_PULLUP
 *          Called every 20ms from the Timer1 ISR
 *      Post condition:
 *          Flips system_on once per press. Only reading every 20ms
 *          debounces the button
 *******************************************************************************/
static void check_button()
{
uint8_t button = gpio_read(BUTTON_PIN);

// Pull-up: not pressed = ON (HIGH), pressed = OFF (LOW)
// Only count the moment it goes from not pressed to pressed
if( button == OFF && last_button == ON )
    {
    system_on = !system_on;
    }

last_button = button;
}

/******************************************************************************
 *   Function: update_leds() - Bonus 1: LED update
 *      Pre condition:
 *          LED pins are configured for output
 *          Called every 100ms from the Timer1 ISR
 *      Post condition:
 *          LEDs show led_state, or all off when the system is off
 *******************************************************************************/
static void update_leds()
{
gpio_write(RED_LED, OFF);
gpio_write(GREEN_LED, OFF);
gpio_write(BLUE_LED, OFF);

if( !system_on )
    {
    return;                         // everything stays off
    }

if( led_state == SAFE_STATE )
    {
    gpio_write(GREEN_LED, ON);
    }
else if( led_state == BRAKE_LIGHTLY )
    {
    gpio_write(RED_LED, ON);        // red + green = yellow
    gpio_write(GREEN_LED, ON);
    }
else if( led_state == BRAKE_HARD )
    {
    gpio_write(RED_LED, ON);
    }
else
    {
    // UNSAFE_STATE: flip red every 100ms so it flashes
    flash_on = !flash_on;
    if( flash_on )
        {
        gpio_write(RED_LED, ON);
        }
    }
}

/******************************************************************************
 *   Function: auto_brake() - Auto Brake
 *      Pre condition:
 *          None
 *      Post condition:
 *          Checks the LiDAR distance and sets led_state. The Timer1 ISR
 *          changes the LEDs (Bonus 1)
 *******************************************************************************/
static void auto_brake()
{
if( distance > 200 )
    {
    led_state = SAFE_STATE;
    }
else if( distance > 100 )
    {
    led_state = BRAKE_LIGHTLY;
    }
else if( distance > 60 )
    {
    led_state = BRAKE_HARD;
    }
else
    {
    led_state = UNSAFE_STATE;
    }
}

/******************************************************************************
 *   Function: steering() - Steering
 *      Pre condition:
 *          Called from setup() or the Timer1 ISR (interrupts are off)
 *      Post condition:
 *          Sets the pulse width that the Timer1 ISR sends on GPIO_6
 *******************************************************************************/
static void steering(int pos)
{
/* keep the angle in the valid range so the pulse never exceeds the servo limits */
if (pos < MIN_ANGLE) pos = MIN_ANGLE;
if (pos > MAX_ANGLE) pos = MAX_ANGLE;

/* linear map: angle 0..180 -> pulse 544..2400 us (uint32_t avoids 16-bit int overflow) */
servo_pulse = SERVO_PULSE_MIN +
    ((uint32_t)(SERVO_PULSE_MAX - SERVO_PULSE_MIN) * (uint32_t)pos) / MAX_ANGLE;
}

/******************************************************************************
 *   Function: setup() - Initializes the Arduino System
 *      Pre condition:
 *          Hardware must be properly connected (LEDs, servo, button, RX from arduino1)
 *      Post condition:
 *          Runs initialization calls one time on power up
 *          UART is initialized with the receive interrupt (Bonus 4)
 *          Timer1 interrupt is running the servo PWM
 *******************************************************************************/
void setup()
{
uart_init();     // Initialize UART (115200 baud)

//Setup Auto-break LEDs for Distance
gpio_mode(RED_LED, GPIO_OUTPUT);
gpio_mode(GREEN_LED, GPIO_OUTPUT);
gpio_mode(BLUE_LED, GPIO_OUTPUT);
gpio_write(RED_LED, OFF);
gpio_write(GREEN_LED, OFF);
gpio_write(BLUE_LED, OFF);

//Setup GPIO_6 for PWM output
gpio_mode(SERVO_PIN, GPIO_OUTPUT);
gpio_write(SERVO_PIN, OFF);

//Task 5: on/off button with the internal pull-up resistor
gpio_mode(BUTTON_PIN, INPUT_PULLUP);

//Task 4: start at the first angle
steering(angle_values[0]);

//Bonus 4: receive the distance from Arduino1 with the UART interrupt
enable_uart_interrupt();

//Bonus 2: Timer1 drives the servo, first interrupt after 20ms
//20000us / 4us = 5000 ticks, CTC counts 0..OCR1A so subtract 1
enable_timer_interrupt();
set_cycles(SERVO_PERIOD / US_PER_TICK - 1);

enable_interrupt();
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
// Task-3 / Bonus 4:
// The UART ISR receives the distance in the background,
// here we only check if a new one is ready
if( new_dist )
    {
    // Copy both bytes with interrupts off so the ISR can't
    // change one of them while we are combining them
    disable_interrupt();
    distance = (uint16_t)rx_low | ((uint16_t)rx_high << 8);
    new_dist = 0;
    enable_interrupt();

    // Task-1&2:
    // Use the distance to pick the brake state
    auto_brake();
    }
}
