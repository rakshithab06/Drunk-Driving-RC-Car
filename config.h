#ifndef CONFIG
#define CONFIG

// Line Sensor Configuration
// Line Sensor Pins (BCM numbering)
#define LINESENSOR1 17
#define LINESENSOR2 27
#define LINESENSOR3 22

// pin definitions (currently defaults in LineSensor.c)
#define LINESENSOR_DEFAULT_PIN0 23
#define LINESENSOR_DEFAULT_PIN1 24
#define LINESENSOR_DEFAULT_PIN2 25

// Line Sensor Sampling Rate
#define LINESENSOR_SAMPLE_RATE_HZ 40.0f


// Color Sensor Configuration
// Color Sensor Sampling Rate
#define COLORSENSOR_SAMPLE_RATE_HZ 10.0f

// Hue bias compensation for ambient light (degrees)
#define COLORSENSOR_HUE_BIAS_DEG 4.0f

// TCS34725 Sensor Settings
#define COLORSENSOR_INTEGRATION_TIME TCS34725_INTEGRATIONTIME_50MS
#define COLORSENSOR_GAIN TCS34725_GAIN_4X
#define COLORSENSOR_LED_LEVEL 0 // 0-100 percent

// Color Classification Thresholds
#define COLOR_BLACK_LUMA_THRESHOLD 18.0f
#define COLOR_WHITE_LUMA_THRESHOLD 160.0f
#define COLOR_GRAY_SAT_THRESHOLD 0.22f
#define COLOR_WHITE_CF_THRESHOLD 0.22f
#define COLOR_GRAY_CF_THRESHOLD 0.30f

// Timing Configuration
#define RED_STOP_IN_SECONDS 5 // Duration to stop when red is detected

#endif