/**************************************************************
 *
*
* Class:: CSC-615-01 Spring 2024
* Name:: Rakshitha Babu, Carlos Michael Rodriguez-Malak, Kaitlyn Ashby, Jia Yang
* Student ID:: 922684305, 923786536, 922684305, 920328744
* Github-Name:: rakshithab06, kashby2004, codeMalak, theboredkb
* Project:: Assignment 6 - Autonomous Car
* File:: ColorSensor.h
*
* Description: prints: Header file for ColorSensor.c The
* classification returns a ColorName and a confidence float.
*
*
*
**************************************************************/

#ifndef COLOR_SENSOR_H_
#define COLOR_SENSOR_H_

#include <stdint.h>
#include <stdbool.h>
#include <time.h>

// Define public types and constants

/* Named colors produced by the classifier.
 * Keep these stable since motor may switch on them.
 */
typedef enum {
    COLOR_UNKNOWN = 0,
    COLOR_BLACK,
    COLOR_WHITE,
    COLOR_GRAY,
    COLOR_RED,
    COLOR_ORANGE,
    COLOR_YELLOW,
    COLOR_BROWN,   // dark orange also was flagged as brown even w/the light
    COLOR_GREEN,
    COLOR_CYAN,
    COLOR_BLUE,
    COLOR_PURPLE,
    COLOR_MAGENTA,
    COLOR_COUNT
} ColorName;

// RGB 0xRRGGBB
typedef struct {
    uint32_t rgb24;      // packed 0xRRGGBB (0..0xFFFFFF)
    uint8_t  r, g, b;    // 0..255 channels
    float    hue_deg;    // 0..360
    float    sat;        // 0..1
    float    val;        // 0..1
    float    confidence; // 0..1
    ColorName name;      // one of ColorName
    struct timespec ts;  // timestamp when the sample was taken
} ColorReading;

/* Callback prototype for notifications.
 * Called from the sensor thread whenever a new sample is available.
 * callback runs inside the sensor thread
 */
typedef void (*ColorSensor_Callback)(const ColorReading *reading, void *userdata);

// Initialization

/**
 * ColorSensor_Init
 *  - Initialize everything.
 *  - Must be called before any other API function.
 * Returns:
 *  - 0 on success
 *  - non-zero on failure (init failed or sensor not found)
 */
int ColorSensor_Init(void);

/**
 * ColorSensor_Shutdown
 *  - Uninitialize everything. Call after stopping sensor thread.
 *  - Frees resources allocated by Init.
 */
void ColorSensor_Shutdown(void);

/**
 * ColorSensor_Start
 *  - Starts the sensor sampling thread. Returns immediately.
 *  - The thread will sample at the configured rate and run classification.
 * Returns:
 *  - 0 on success (thread started)
 *  - non-zero on failure
 */
int ColorSensor_Start(void);

/**
 * ColorSensor_Stop
 *  - Signals the sensor sampling thread to stop and waits for it to exit.
 *  - After Stop returns, it's safe to call Shutdown or Start again.
 */
void ColorSensor_Stop(void);

// Query

/**
 * ColorSensor_GetLatest
 *  - Thread-safe snapshot of the last sample.
 *  - Fills out the supplied ColorReading struct (if non-NULL).
 *  - Returns true if there is a valid sample available, false if not yet available.
 */
bool ColorSensor_GetLatest(ColorReading *out_reading);

/**
 * ColorSensor_WaitForColor
 *  - Block up to timeout_ms milliseconds until the classifier reports a sample
 *    whose ColorName equals target. Returns immediately if already matched.
 *  - Use for motor threads that must wait for an event (stop on red tape).
 * Arguments:
 *  - target: ColorName to wait for (COLOR_RED)
 *  - timeout_ms: max wait in milliseconds (0 => check once and return immediately)
 *  - out_reading: if non-NULL, filled with the matching reading
 * Returns:
 *  - true if a matching color was observed within timeout
 *  - false on timeout or if module not started
 *
 *
 */
bool ColorSensor_WaitForColor(ColorName target, unsigned int timeout_ms, ColorReading *out_reading);

/**
 * ColorSensor_RegisterCallback
 *  - Register a fast callback to be invoked on every new sample.
 *  - Only one callback can be registered at a time. Passing NULL unregisters.
 *  - The callback runs in the sensor thread; do not perform blocking work there.
 */
void ColorSensor_RegisterCallback(ColorSensor_Callback cb, void *userdata);

// Helpers

/**
 * ColorSensor_SetSampleRateHz
 *  - Set the desired sample rate (Hz). Minimum/maximum limits are enforced.
 *  - Should be called before Start(), can be called at runtime.
 */
void ColorSensor_SetSampleRateHz(float hz);

/**
 * ColorSensor_SetHueBiasDeg
 *  - Global hue bias (degrees added to computed hue) used to compensate
 *    for warm/cool ambient light. Default is small positive bias.
 */
void ColorSensor_SetHueBiasDeg(float deg);

/**
 * ColorSensor_SetLightLevel
 *  - Set sensor LED brightness 0..100.
 *  - This forwards to TCS34725_SetLight(value).
 */
void ColorSensor_SetLightLevel(unsigned int pct);

/**
 * ColorSensor_SetIntegrationAndGain
 *  - Set sensor integration time and gain to adjust sensitivity.
 *  - These values map to the TCS34725 enums in TCS34725.h.
 */
void ColorSensor_SetIntegrationAndGain(int integration_time_enum, int gain_enum);

// Conversion

/**
 * ColorSensor_Rgb24ToHexString
 *  - Convert packed 0xRRGGBB into a 7-char string "#RRGGBB".
 *  - The caller supplies a 8-byte buffer (including trailing '\0').
 */
void ColorSensor_Rgb24ToHexString(uint32_t rgb24, char out_hex[8]);

// Event helpers

// Default behavior helpers used by the car

/**
 * ColorSensor_WaitForRedStop
 *  - blocks until red is observed (or timeout).
 *  - Motor thread can call this to stop on red tape.
 */
static inline bool ColorSensor_WaitForRedStop(unsigned int timeout_ms, ColorReading *r) {
    return ColorSensor_WaitForColor(COLOR_RED, timeout_ms, r);
}

/**
 * ColorSensor_IsBlackForLineFollow
 *  - Checks to see if reading is black
 *    (use for following black tape).
 *  - Returns true if the latest reading classifies as COLOR_BLACK.
 */
static inline bool ColorSensor_IsBlackForLineFollow(void) {
    ColorReading rd;
    if (!ColorSensor_GetLatest(&rd)) return false;
    return (rd.name == COLOR_BLACK);
}


#endif // ColorSensor.h