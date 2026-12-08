

#include "encoder.h"




/* ---------------- ENCODER PINS ------------------- */
#define ENC_A_PIN 22
#define ENC_B_PIN 23
#define SPI_CH0   0
#define SPI_CH1   1             // references second counting chip
#define SPI_SPEED 1000000
#define MILSEC    1e6
// LS7366R commands https://github.com/fbolanos/LS7366R/blob/master/LS7366R.py
#define CLR_CNTR 0x20
#define CLR_STR  0x30
#define RD_CNTR  0x60
#define WR_MDR0  0x88
#define WR_MDR1  0x90

#define CLEAR_COUNTER = 0x20
#define CLEAR_STATUS  = 0x30
#define READ_COUNTER  = 0x60
#define READ_STATUS   = 0x70
#define WRITE_DTR     = 0x98
#define LOAD_COUNTER  = 0xE0
#define LOAD_OTR      = 0xE4
#define WRITE_MODE0   = 0x88
#define WRITE_MODE1   = 0x90


/* ---------------- SPI CHANNELS (CE0 CE1) ------------------- */
#define SPI_CH0	0
#define SPI_CH1 1
#define SPI_SPEED_HZ 1e6	// 1 MHz


/* ---------------- CPR FOR MOTORS ------------------- */

#define N20_MOTOR_CPR 280 	// N20 MOtor if we want to switch
//#define N20_MOTOR_CPR   480
#define TS_MOTOR_CPR    480


// Encoder channel state
static int spiHandle0 = -1;
static int spiHandle1 = -1;

// Last count and times for RPM use (0 if for motor 1 - 1 is for motor 2)
static int32_t lastCount0 = 0;
static int32_t lastCount1 = 0;
static int32_t lastTime0 = 0;
static int32_t lastTime1 = 0;


// RPM values
static double savedRPM0 = 0.0;
static double savedRPM1 = 0.0;


/*
// Write raw bytes to spi handler
static int spiWriteHandle(int handle, const uint8_t *buf, int len) {
    return spiWrite(handle, (char*)buf, len);
}

// why is this helper function needed?
static int spiXferHandle(int handle, char* tx, char* rx, int len)
{
    return spiXfer(handle, tx, rx, len);
}
*/

volatile uint32_t rawA = 0;
volatile uint32_t rawB = 0;
uint8_t spiHandle_0;
uint8_t spiHandle_1;

/* ---------------- MOTOR PINS ------------------- */
#define PWMB   5
#define BIN1   3
#define BIN2   4

#define AIN1   1
#define AIN2   2
#define PWMA   0
/* ---------------- ENCODER CALLBACK ------------------- */
void gpioAlert(int gpio, int level, uint32_t tick) {
    if (level == PI_TIMEOUT) return;
    if (gpio == ENC_A_PIN) rawA++;
    else if (gpio == ENC_B_PIN) rawB++;
}

/* ---------------- ENCODER FUNCTIONS ------------------- */
int Encoder_Init() {
    // open SPI devices 
    spiHandle0 = spiOpen(SPI_CH0, SPI_SPEED_HZ, 0);
    if(spiHandle0 < 0)
    {
	printf("Encoder_Init: spiOpen CE0 failed %d\n", spiHandle0);
	return -1;
    }
    spiHandle1 = spiOpen(SPI_CH1, SPI_SPEED_HZ, 0);
    if(spiHandle1 < 0)
    {
	printf("Encoder_Init: spiOpen CE1 failed %d\n", spiHandle1);
	spiClose(spiHandle0);
	spiHandle0 = -1;
	return -2;
    }

    // Send config to chips
    uint8_t buf[2];

    // clear status
    buf[0] = CLR_STR;
    spiWrite(spiHandle0, (char *)buf, 1);
    spiWrite(spiHandle1, (char *)buf, 1);

    // clear counters
    buf[0] = CLR_CNTR;
    spiWrite(spiHandle0, (char *)buf, 1);
    spiWrite(spiHandle1, (char *)buf, 1);

    // MDR0 0x03 4x quad counting all edges
    buf[0] = WR_MDR0; buf[1] = 0x03;
    spiWrite(spiHandle0, (char *)buf, 2);
    spiWrite(spiHandle1, (char *)buf, 2);

    // MDR1 0x00 4 byte counter
    buf[0] = WR_MDR1; buf[1] = 0x00;
    spiWrite(spiHandle0, (char *)buf, 2);
    spiWrite(spiHandle1, (char *)buf, 2);

    // clear counter
    buf[0] = CLR_CNTR;
    spiWrite(spiHandle0, (char *)buf, 1);
    spiWrite(spiHandle1, (char *)buf, 1);

    // Init timestamps and counters
    lastTime0 = gpioTick();
    lastTime1 = lastTime0;
    lastCount0 = 0;
    lastCount1 = 0;
    savedRPM0 = 0.0;
    savedRPM1 = 0.0;

    return 0;
}

int32_t Encoder_ReadCount_1() {
    if(spiHandle1 < 0)
    {
	return INT32_MIN;
    }

    // SPI request reading 32 bit 4 dummy bytes
    char tx[5] = { RD_CNTR, 0, 0, 0, 0 };

    // Buffer to reveive 5 bytes back from encoder
    char rx[5] = { 0 };

    // SPI transfer tx to rx return INT32_MIN as error code
    int r = spiXfer(spiHandle1, tx, rx, 5);
    if (r < 0) return INT32_MIN;

    // Reassemble the 4 counter bytes into a single 32 bit value
    int32_t val = ((uint8_t)rx[1] << 24) | ((uint8_t)rx[2] << 16) | ((uint8_t)rx[3] << 8) | (uint8_t)rx[4];

    return val;
}

int32_t Encoder_ReadCount_0() {
    if(spiHandle0 < 0)
    {
	return INT32_MIN;
    }

    // SPI request reading 32 bit 4 dummy bytes
    char tx[5] = { RD_CNTR, 0, 0, 0, 0 };
    // Buffer to reveive 5 bytes back from encoder
    char rx[5] = { 0 };

    // SPI transfer tx to rx return INT32_MIN as error code
    int r = spiXfer(spiHandle0, tx, rx, 5);
    if (r < 0) return INT32_MIN;

    // Reassemble the 4 counter bytes into a single 32 bit value
    int32_t val = ((uint8_t)rx[1] << 24) | ((uint8_t)rx[2] << 16) | ((uint8_t)rx[3] << 8) | (uint8_t)rx[4];

    return val;
}

void Encoder_Update()
{
    // Channel 0
    int32_t c0 = Encoder_ReadCount_0();
    int32_t t0 = gpioTick();

    if(c0 != INT32_MIN)
    {
	// First call protection
	if(lastTime0 == 0)
	{
	    lastTime0 = t0;
	    lastCount0 = c0;
	    savedRPM0 = 0.0;
	} else{
	    double dt = (t0 - lastTime0) / MILSEC; // in seconds
	    // timer preventing calls being to fast
	    if(dt > 0.001)
	    {
	        int32_t dc = c0 - lastCount0;
		double countsPerSecond = dc / dt;
		savedRPM0 = (countsPerSecond / TS_MOTOR_CPR) * 60;
		lastTime0 = t0;
		lastCount0 = c0;
	    }
	}
    }

    // Channel 1
    int32_t c1 = Encoder_ReadCount_1();
    int32_t t1 = gpioTick();
    if(c1 != INT32_MIN) {
	if(lastTime1 == 0){
	    lastTime1 = t1;
	    lastCount1 = c1;
	    savedRPM1 = 0.0;
	}else{
	    double dt = (t1-lastTime1)/MILSEC;
	    if(dt > 0.001){
		int32_t dc = c1 - lastCount1;
		double countsPerSecond = dc / dt;
		savedRPM1 = (countsPerSecond / TS_MOTOR_CPR) * 60;
		lastTime1 = t1;
		lastCount1 = c1;
	    }
	}
    }
}

// Get RPM Motor 0
double Encoder_GetRPM_0()
{
    return savedRPM0;
}


// Get RPM Motor 1
double Encoder_GetRPM_1()
{
    return savedRPM1;
}

void Encoder_Close()
{
    if(spiHandle0 >= 0)
    {
	spiClose(spiHandle0);
	spiHandle0 = -1;
    }
    if(spiHandle1 >= 0)
    {
	spiClose(spiHandle1);
	spiHandle1 = -1;
    }
}
