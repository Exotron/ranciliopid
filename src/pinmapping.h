/**
 * @file pinmapping.h
 *
 * @brief Rancilio Silvia GPIOs recovered from the installed 4.0.0 firmware (a28f681)
 *
 */

#pragma once

/**
 * Input Pins
 */

// GPIO 34–39 are input-only and require external bias on the classic ESP32.
#define PIN_POWERSWITCH 36
#define PIN_BREWSWITCH 39
#define PIN_STEAMSWITCH 35
#define PIN_WATERSWITCH 34

#define PIN_ROTARY_DT 3         // Rotary encoder data pin
#define PIN_ROTARY_CLK 4        // Rotary encoder clock pin
#define PIN_ROTARY_SW 5         // Rotary encoder switch

// Sensors
#define PIN_TEMPSENSOR 27
#define PIN_WATERSENSOR 23
#define PIN_FLOWSENSOR 1


/**
 * Output pins
 */

// Relays
#define PIN_VALVE 32
#define PIN_PUMP 33
#define PIN_HEATER 25
#define PIN_MAIN 26

// LEDs
#define PIN_STATUSLED 14

// Periphery
#define PIN_ZC 18               // Dimmer circuit Zero Crossing
#define PIN_PSM 19              // Dimmer circuit PSM


/**
 * Bidirectional Pins
 */
#define PIN_I2CSCL 22
#define PIN_I2CSDA 21
