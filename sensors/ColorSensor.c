/**************************************************************
*
* Class:: CSC-615-01 Spring 2024
* Name:: Rakshitha Babu, Carlos Michael Rodriguez-Malak, Kaitlyn Ashby, Jia Yang
* Student ID:: 922684305, 923786536, 922684305, 920328744
* Github-Name:: rakshithab06, kashby2004, codeMalak, theboredkb
* Project:: Assignment 6 - Autonomous Car
* File:: ColorSensor.c
*
* Description: prints: Reads the color via RGB.
*
*
*
**************************************************************/

#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif
#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif

#include "ColorSensor.h"
#include "DEV_Config.h"
#include "TCS34725.h"
#include "../config.h"

#include <pthread.h>
#include <time.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <errno.h>
#include <unistd.h>

// globals/variables

static pthread_t        g_sensor_thread;
static pthread_mutex_t  g_state_mtx       = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t   g_state_cv        = PTHREAD_COND_INITIALIZER;
static ColorReading     g_latest_snapshot;
static bool             g_has_snapshot    = false;
static bool             g_sensor_running  = false;  // controlled by Start/Stop
static bool             g_module_inited   = false;

static ColorSensor_Callback g_cb           = NULL;
static void*                g_cb_userdata  = NULL;

static float g_sample_rate_hz = COLORSENSOR_SAMPLE_RATE_HZ;
static float g_hue_bias_deg = COLORSENSOR_HUE_BIAS_DEG;
static int g_integration_enum = COLORSENSOR_INTEGRATION_TIME;
static int g_gain_enum = COLORSENSOR_GAIN;

// Helper stop flag used inside thread (protected by g_state_mtx)
static bool g_stop_requested = false;

// Tunable classifier thresholds
static const float BLACK_LUMA_T = COLOR_BLACK_LUMA_THRESHOLD;
static const float WHITE_LUMA_T = COLOR_WHITE_LUMA_THRESHOLD;
static const float GRAY_S_T = COLOR_GRAY_SAT_THRESHOLD;
static const float CF_WHITE_T = COLOR_WHITE_CF_THRESHOLD;
static const float CF_GRAY_T = COLOR_GRAY_CF_THRESHOLD;

// Utility functions

// Convert packed rgb24 0xRRGGBB into r,g,b bytes
static inline void unpack_rgb24(uint32_t rgb24, int *R, int *G, int *B)
{
    *R = (rgb24 >> 16) & 0xFF;
    *G = (rgb24 >> 8) & 0xFF;
    *B = rgb24 & 0xFF;
}

// Convert 0..255 RGB to HSV (H 0..360, S 0..1, V 0..1)
static void rgb_to_hsv_from_u8(int R, int G, int B, float *outH, float *outS, float *outV)
{
    float r = R / 255.0f, g = G / 255.0f, b = B / 255.0f;
    float mx = fmaxf(r, fmaxf(g, b));
    float mn = fminf(r, fminf(g, b));
    float c  = mx - mn;

    float h;
    if (c < 1e-6f) {
        h = 0.0f;
    } else if (mx == r) {
        h = fmodf(((g - b) / c), 6.0f);
        if (h < 0.0f) h += 6.0f;
        h *= 60.0f;
    } else if (mx == g) {
        h = ((b - r) / c + 2.0f) * 60.0f;
    } else {
        h = ((r - g) / c + 4.0f) * 60.0f;
    }

    float s = (mx <= 1e-6f) ? 0.0f : (c / mx);
    float v = mx;

    if (outH) *outH = h;
    if (outS) *outS = s;
    if (outV) *outV = v;
}

// perceptual luma for 0..255 channels
static inline float luma_u8(int R, int G, int B)
{
    return 0.2126f * R + 0.7152f * G + 0.0722f * B;
}

// colorfulness normalized by brightness
static inline float colorfulness_norm_u8(int R, int G, int B)
{
    int dRG = abs(R - G), dGB = abs(G - B), dRB = abs(R - B);
    int sum = R + G + B;
    if (sum <= 0) return 0.0f;
    return (float)(dRG + dGB + dRB) / (float)sum;
}

// Map hue to name (same ranges as assignment5)
static const char* hue_to_name(float h)
{
    if (h < 0.0f) h += 360.0f;
    if (h >= 360.0f) h -= 360.0f;
    if (h >= 345.0f || h < 15.0f) return "Red";
    if (h < 45.0f)  return "Orange";
    if (h < 75.0f)  return "Yellow";
    if (h < 165.0f) return "Green";
    if (h < 195.0f) return "Cyan";
    if (h < 255.0f) return "Blue";
    if (h < 285.0f) return "Purple";
    return "Magenta";
}

// Map hue string to ColorName enum (used after classification)
static ColorName hue_name_to_enum(const char *name)
{
    if (name == NULL) return COLOR_UNKNOWN;
    if (strcmp(name, "Red") == 0)     return COLOR_RED;
    if (strcmp(name, "Orange") == 0)  return COLOR_ORANGE;
    if (strcmp(name, "Yellow") == 0)  return COLOR_YELLOW;
    if (strcmp(name, "Green") == 0)   return COLOR_GREEN;
    if (strcmp(name, "Cyan") == 0)    return COLOR_CYAN;
    if (strcmp(name, "Blue") == 0)    return COLOR_BLUE;
    if (strcmp(name, "Purple") == 0)  return COLOR_PURPLE;
    if (strcmp(name, "Magenta") == 0) return COLOR_MAGENTA;
    return COLOR_UNKNOWN;
}

// Convert rgb24 to "#RRGGBB" string; out_hex must be >=8 bytes
void ColorSensor_Rgb24ToHexString(uint32_t rgb24, char out_hex[8])
{
    unsigned int r = (rgb24 >> 16) & 0xFF;
    unsigned int g = (rgb24 >> 8) & 0xFF;
    unsigned int b = rgb24 & 0xFF;
    snprintf(out_hex, 8, "#%02X%02X%02X", r, g, b);
}

/* sleep-until helper
 *
 * cs_sleep_until(abs_ts):
 *   - Sleeps until the absolute monotonic time 'abs_ts'.
 *   - Uses a relative nanosleep loop derived from CLOCK_MONOTONIC to avoid
 *     referencing clock_nanosleep() or TIMER_ABSTIME.
 *   - Handles EINTR by continuing until the full interval elapses.
 *   - Returns 0 on success, -1 on error (errno set).
 *
 */
static int cs_sleep_until(const struct timespec *abs_ts)
{
    if (!abs_ts) {
        errno = EINVAL;
        return -1;
    }

    struct timespec now;
    if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
        // propagate errno
        return -1;
    }

    long sec = (long)(abs_ts->tv_sec - now.tv_sec);
    long nsec = (long)(abs_ts->tv_nsec - now.tv_nsec);

    if (nsec < 0) {
        nsec += 1000000000L;
        sec -= 1;
    }

    if (sec < 0) {
        // already past
        return 0;
    }

    struct timespec rem;
    rem.tv_sec = sec;
    rem.tv_nsec = nsec;

    while (nanosleep(&rem, &rem) == -1) {
        if (errno == EINTR) {
            // rem updated with remaining time, try again
            continue;
        }
        // other error
        return -1;
    }
    return 0;
}

// Classification

/* classify one RGB triple into ColorReading fields name and confidence.
 * r,g,b are 0..255 values (normalized). Returns ColorName and sets confidence.
 *
 */
static ColorName classify_rgb_and_fill(int R, int G, int B, float hue_deg, float sat, float val, float *out_conf)
{
    float L = luma_u8(R, G, B);
    float CF = colorfulness_norm_u8(R, G, B);

    // 1) Black gate
    if (L <= BLACK_LUMA_T) {
        if (out_conf) *out_conf = 0.95f;
        return COLOR_BLACK;
    }

    // 2) White gate #1: bright + neutral
    if (L >= WHITE_LUMA_T && CF <= CF_WHITE_T) {
        if (out_conf) *out_conf = 0.94f;
        return COLOR_WHITE;
    }

    // 3) White/Gray gate #2: low saturation or somewhat neutral
    if (sat < GRAY_S_T || CF <= CF_GRAY_T) {
        if (L >= WHITE_LUMA_T) {
            if (out_conf) *out_conf = 0.90f;
            return COLOR_WHITE;
        }
        if (out_conf) *out_conf = 0.80f;
        return COLOR_GRAY;
    }

    // 4) Hue-based mapping with brown special-case
    const char *base = hue_to_name(hue_deg);

    // brown: dark orange (15 < H < 45 and V < 0.60)
    if (val < 0.60f && hue_deg > 15.0f && hue_deg < 45.0f) {
        if (out_conf) *out_conf = 0.60f + 0.30f * fminf(1.0f, sat);
        return COLOR_BROWN;
    }

    // compute confidence from sat & val
    float conf = 0.55f + 0.35f * fminf(1.0f, sat) + 0.10f * fminf(1.0f, fmaxf(0.0f, (val - 0.3f) / 0.7f));
    if (conf > 0.98f) conf = 0.98f;
    if (out_conf) *out_conf = conf;

    // map base name to enum
    ColorName cn = hue_name_to_enum(base);
    if (cn == COLOR_UNKNOWN) {
        // fallback
        return COLOR_UNKNOWN;
    }
    return cn;
}

// Sensor thread

static void timespec_add_ms(struct timespec *t, double ms)
{
    if (!t) return;
    long sec = (long)(ms / 1000.0);
    long nsec = (long)((ms - (sec * 1000.0)) * 1000000.0);
    t->tv_sec += sec;
    t->tv_nsec += nsec;
    if (t->tv_nsec >= 1000000000L) {
        t->tv_sec += 1;
        t->tv_nsec -= 1000000000L;
    }
}

// sensor thread main loop
static void* sensor_thread_fn(void *arg)
{
    (void)arg;
    // Use CLOCK_MONOTONIC for period timing
    struct timespec next_wakeup;
    clock_gettime(CLOCK_MONOTONIC, &next_wakeup);

    // check stop flag
    while (1) {
        // compute next wakeup time based on sample_rate_hz
        float local_rate_hz;
        pthread_mutex_lock(&g_state_mtx);
        local_rate_hz = g_sample_rate_hz;
        if (g_stop_requested) {
            pthread_mutex_unlock(&g_state_mtx);
            break;
        }
        pthread_mutex_unlock(&g_state_mtx);

        if (local_rate_hz < 0.1f) local_rate_hz = 0.1f;
        double period_ms = 1000.0 / (double)local_rate_hz;

        // STEP 1 Read raw RGBC via TCS34725 driver
        RGB raw = TCS34725_Get_RGBData(); // this will respect integration delays inside driver
       // STEP 1 Normalize to 24-bit RGB using the driver helper
        UDOUBLE packed = TCS34725_GetRGB888(raw); // 0xRRGGBB

        // STEP 3 Unpack and compute HSV and heuristics
        int R, G, B;
        unpack_rgb24((uint32_t)packed, &R, &G, &B);

        float H, S, V;
        rgb_to_hsv_from_u8(R, G, B, &H, &S, &V);
        // apply global hue bias
        H += g_hue_bias_deg;
        if (H >= 360.0f) H -= 360.0f;
        if (H < 0.0f) H += 360.0f;

        // STEP 4 classify
        float confidence = 0.0f;
        ColorName cname = classify_rgb_and_fill(R, G, B, H, S, V, &confidence);

        // STEP 5 build snapshot
        ColorReading snap;
        memset(&snap, 0, sizeof(snap));
        snap.rgb24 = (uint32_t)packed;
        snap.r = (uint8_t)R;
        snap.g = (uint8_t)G;
        snap.b = (uint8_t)B;
        snap.hue_deg = H;
        snap.sat = S;
        snap.val = V;
        snap.confidence = confidence;
        snap.name = cname;
        clock_gettime(CLOCK_REALTIME, &snap.ts);

        // STEP 6 publish snapshot and capture callback under mutex
        ColorSensor_Callback local_cb = NULL;
        void *local_cb_userdata = NULL;

        pthread_mutex_lock(&g_state_mtx);
        g_latest_snapshot = snap; // struct copy
        g_has_snapshot = true;
        local_cb = g_cb;
        local_cb_userdata = g_cb_userdata;
        // wake waiters
        pthread_cond_broadcast(&g_state_cv);
        pthread_mutex_unlock(&g_state_mtx);

        /* STEP 7 call callback outside the mutex. Copy to stack-local
         * so callback cannot race with later snapshot changes.
         */
        if (local_cb) {
            // callback must be fast & non-blocking;
            ColorReading cb_reading = snap; // copy
            local_cb(&cb_reading, local_cb_userdata);
        }

        // STEP 8 sleep until next sample time
        timespec_add_ms(&next_wakeup, period_ms);
        // use absolute sleep to avoid drift
        cs_sleep_until(&next_wakeup);

    }

    return NULL;
}

// Public API

int ColorSensor_Init(void)
{
    pthread_mutex_lock(&g_state_mtx);
    if (g_module_inited) {
        pthread_mutex_unlock(&g_state_mtx);
        return 0;
    }
    pthread_mutex_unlock(&g_state_mtx);

    // Initialize low-level hardware
    if (DEV_ModuleInit() != 0) {
        return -1;
    }

    // set TCS34725 i2c address done inside Init routine
    if (TCS34725_Init() != 0) {
        DEV_ModuleExit();
        return -2;
    }

    // Configure defaults
    ColorSensor_SetIntegrationAndGain(COLORSENSOR_INTEGRATION_TIME, COLORSENSOR_GAIN);
ColorSensor_SetLightLevel(COLORSENSOR_LED_LEVEL);

    pthread_mutex_lock(&g_state_mtx);
    g_sample_rate_hz = COLORSENSOR_SAMPLE_RATE_HZ;
    g_hue_bias_deg = COLORSENSOR_HUE_BIAS_DEG;
    g_stop_requested = false;
    g_has_snapshot = false;
    g_cb = NULL;
    g_cb_userdata = NULL;
    g_module_inited = true;
    pthread_mutex_unlock(&g_state_mtx);

    return 0;
}

void ColorSensor_Shutdown(void)
{
    // Ensure thread is stopped
    ColorSensor_Stop();

    // Deinitialize low-level hardware
    DEV_ModuleExit();

    pthread_mutex_lock(&g_state_mtx);
    g_module_inited = false;
    pthread_mutex_unlock(&g_state_mtx);
}

int ColorSensor_Start(void)
{
    pthread_mutex_lock(&g_state_mtx);
    if (!g_module_inited) {
        pthread_mutex_unlock(&g_state_mtx);
        return -1;
    }
    if (g_sensor_running) {
        pthread_mutex_unlock(&g_state_mtx);
        return 0; // already running
    }
    g_stop_requested = false;
    g_sensor_running = true;
    pthread_mutex_unlock(&g_state_mtx);

    int rc = pthread_create(&g_sensor_thread, NULL, sensor_thread_fn, NULL);
    if (rc != 0) {
        pthread_mutex_lock(&g_state_mtx);
        g_sensor_running = false;
        pthread_mutex_unlock(&g_state_mtx);
        return -2;
    }
    return 0;
}

void ColorSensor_Stop(void)
{
    pthread_mutex_lock(&g_state_mtx);
    if (!g_sensor_running) {
        pthread_mutex_unlock(&g_state_mtx);
        return;
    }
    g_stop_requested = true;
    pthread_mutex_unlock(&g_state_mtx);

    // wake sensor thread if it's sleeping by signaling cond
    pthread_cond_broadcast(&g_state_cv);

    // join thread
    pthread_join(g_sensor_thread, NULL);

    pthread_mutex_lock(&g_state_mtx);
    g_sensor_running = false;
    pthread_mutex_unlock(&g_state_mtx);
}

bool ColorSensor_GetLatest(ColorReading *out_reading)
{
    pthread_mutex_lock(&g_state_mtx);
    if (!g_has_snapshot) {
        pthread_mutex_unlock(&g_state_mtx);
        return false;
    }
    if (out_reading) {
        *out_reading = g_latest_snapshot;
    }
    pthread_mutex_unlock(&g_state_mtx);
    return true;
}

bool ColorSensor_WaitForColor(ColorName target, unsigned int timeout_ms, ColorReading *out_reading)
{
    // Quick non-blocking check when timeout_ms == 0
    if (timeout_ms == 0) {
        pthread_mutex_lock(&g_state_mtx);
        bool ok = (g_has_snapshot && g_latest_snapshot.name == target);
        if (ok && out_reading) *out_reading = g_latest_snapshot;
        pthread_mutex_unlock(&g_state_mtx);
        return ok;
    }

    struct timespec now, abstime;
    clock_gettime(CLOCK_REALTIME, &now);

    // compute absolute timeout in timespec
    abstime = now;
    long add_sec = timeout_ms / 1000;
    long add_ms  = timeout_ms % 1000;
    abstime.tv_sec += add_sec;
    abstime.tv_nsec += add_ms * 1000000L;
    if (abstime.tv_nsec >= 1000000000L) {
        abstime.tv_sec += 1;
        abstime.tv_nsec -= 1000000000L;
    }

    pthread_mutex_lock(&g_state_mtx);
    while (1) {
        if (g_has_snapshot && g_latest_snapshot.name == target) {
            if (out_reading) *out_reading = g_latest_snapshot;
            pthread_mutex_unlock(&g_state_mtx);
            return true;
        }

        int rc = pthread_cond_timedwait(&g_state_cv, &g_state_mtx, &abstime);
        if (rc == ETIMEDOUT) {
            pthread_mutex_unlock(&g_state_mtx);
            return false;
        }
        // if awakened due to signal or new snapshot, loop and re-check
    }
}

void ColorSensor_RegisterCallback(ColorSensor_Callback cb, void *userdata)
{
    pthread_mutex_lock(&g_state_mtx);
    g_cb = cb;
    g_cb_userdata = userdata;
    pthread_mutex_unlock(&g_state_mtx);
}

void ColorSensor_SetSampleRateHz(float hz)
{
    if (hz <= 0.0f) return;
    pthread_mutex_lock(&g_state_mtx);
    g_sample_rate_hz = hz;
    pthread_mutex_unlock(&g_state_mtx);
}

void ColorSensor_SetHueBiasDeg(float deg)
{
    pthread_mutex_lock(&g_state_mtx);
    g_hue_bias_deg = deg;
    pthread_mutex_unlock(&g_state_mtx);
}

void ColorSensor_SetLightLevel(unsigned int pct)
{
    if (pct > 100) pct = 100;
    // TCS34725_SetLight expects 0..100 that it internally maps to PWM
    TCS34725_SetLight((UWORD)pct);
}

void ColorSensor_SetIntegrationAndGain(int integration_time_enum, int gain_enum)
{
    // map integers to TCS34725 enums (caller is expected to pass valid enums)
    TCS34725_Set_Integration_Time((TCS34725IntegrationTime_t)integration_time_enum);
    TCS34725_Set_Gain((TCS34725Gain_t)gain_enum);

    pthread_mutex_lock(&g_state_mtx);
    g_integration_enum = integration_time_enum;
    g_gain_enum = gain_enum;
    pthread_mutex_unlock(&g_state_mtx);
}

// EOF