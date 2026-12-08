/**************************************************************
 *
 * Class:: CSC-615-01 Spring 2024
 * Name:: Rakshitha Babu, Carlos Michael Rodriguez-Malak, Kaitlyn Ashby, Jia Yang
 * Student ID:: 922684305, 923786536, 922684305, 920328744
 * Github-Name:: rakshithab06, kashby2004, codeMalak, theboredkb
 * Project:: Assignment 6 - Autonomous Car
 * File:: LineSensor.c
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

#include "LineSensor.h"
#include "DEV_Config.h" 
#include "../config.h"

#include <pthread.h>
#include <time.h>
#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <stdlib.h>
#include <unistd.h> 

// Module-level state 
static pthread_t g_thread;
static pthread_mutex_t g_state_mtx = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_state_cv = PTHREAD_COND_INITIALIZER;

static LineSensorSnapshot g_latest_snapshot;
static bool g_has_snapshot = false;

static bool g_running = false;
static bool g_stop_requested = false;

// callback 
static LineSensor_Callback g_cb = NULL;
static void *g_cb_userdata = NULL;

// sampling params and pins
static float g_sample_rate_hz = LINESENSOR_SAMPLE_RATE_HZ;
static int g_pin0 = LINESENSOR_DEFAULT_PIN0;
static int g_pin1 = LINESENSOR_DEFAULT_PIN1;
static int g_pin2 = LINESENSOR_DEFAULT_PIN2;

// Utility: sleep until absolute monotonic time using nanosleep fallback 
static int cs_sleep_until(const struct timespec *abs_ts)
{
	if (!abs_ts)
	{
		errno = EINVAL;
		return -1;
	}

	struct timespec now;
	if (clock_gettime(CLOCK_MONOTONIC, &now) != 0)
		return -1;

	long sec = (long)(abs_ts->tv_sec - now.tv_sec);
	long nsec = (long)(abs_ts->tv_nsec - now.tv_nsec);
	if (nsec < 0)
	{
		nsec += 1000000000L;
		sec -= 1;
	}
	if (sec < 0)
		return 0; /* already past */

	struct timespec rem = {sec, nsec};
	while (nanosleep(&rem, &rem) == -1)
	{
		if (errno == EINTR)
			continue;
		return -1;
	}
	return 0;
}

// Helper: read the three pins via DEV_Digital_Read macro (returns 0/1) 
static void read_three_pins(int out_states[3])
{
	// DEV_Digital_Read returns 0/1 based on the underlying bcm2835 call 
	out_states[0] = DEV_Digital_Read(g_pin0);
	out_states[1] = DEV_Digital_Read(g_pin1);
	out_states[2] = DEV_Digital_Read(g_pin2);
}

// Sampling thread 
static void *sampling_thread_fn(void *arg)
{
	(void)arg;
	struct timespec next;
	clock_gettime(CLOCK_MONOTONIC, &next);

	// compute period ms from sample_rate_hz
	while (1)
	{
		// read local copy of rate
		float local_hz;
		pthread_mutex_lock(&g_state_mtx);
		local_hz = g_sample_rate_hz;
		if (g_stop_requested)
		{
			pthread_mutex_unlock(&g_state_mtx);
			break;
		}
		pthread_mutex_unlock(&g_state_mtx);

		if (local_hz < 1.0f)
			local_hz = 1.0f;
		double period_ms = 1000.0 / (double)local_hz;

		// perform a sensor read
		LineSensorSnapshot snap;
		memset(&snap, 0, sizeof(snap));
		read_three_pins(snap.states);
		clock_gettime(CLOCK_REALTIME, &snap.ts);

		// publish under mutex and capture callback
		LineSensor_Callback local_cb = NULL;
		void *local_userdata = NULL;

		pthread_mutex_lock(&g_state_mtx);
		g_latest_snapshot = snap; // struct copy
		g_has_snapshot = true;
		local_cb = g_cb;
		local_userdata = g_cb_userdata;
		pthread_cond_broadcast(&g_state_cv);
		pthread_mutex_unlock(&g_state_mtx);

		// call callback outside mutex
		if (local_cb)
		{
			local_cb(&snap, local_userdata);
		}

		// compute next absolute wakeup and sleep (monotonic base)
		next.tv_sec += (time_t)(period_ms / 1000.0);
		next.tv_nsec += (long)((period_ms - ((long)(period_ms / 1000.0) * 1000.0)) * 1000000.0);
		if (next.tv_nsec >= 1000000000L)
		{
			next.tv_sec += 1;
			next.tv_nsec -= 1000000000L;
		}

		cs_sleep_until(&next);
	}

	return NULL;
}

// Public API implementations 

int LineSensor_Init(void)
{
	pthread_mutex_lock(&g_state_mtx);
	if (g_running)
	{
		pthread_mutex_unlock(&g_state_mtx);
		return 0; // already running/initialized
	}
	pthread_mutex_unlock(&g_state_mtx);

	// No hw-specific init required here; we rely on DEV_ModuleInit
	 * initialize twice. For now, assume the project Init already handled bcm2835.
	 */

	// Reset snapshot 
	pthread_mutex_lock(&g_state_mtx);
	memset(&g_latest_snapshot, 0, sizeof(g_latest_snapshot));
	g_has_snapshot = false;
	g_cb = NULL;
	g_cb_userdata = NULL;
	g_stop_requested = false;
	pthread_mutex_unlock(&g_state_mtx);

	return 0;
}

void LineSensor_Shutdown(void)
{
	// Ensure stopped
	LineSensor_Stop();

	/* No explicit hardware teardown here - DEV_ModuleExit should be handled
	 * by the top-level code that initialized the device layer.
	 */
}

int LineSensor_Start(void)
{
	pthread_mutex_lock(&g_state_mtx);
	if (g_running)
	{
		pthread_mutex_unlock(&g_state_mtx);
		return 0;
	}
	g_stop_requested = false;
	g_running = true;
	pthread_mutex_unlock(&g_state_mtx);

	int rc = pthread_create(&g_thread, NULL, sampling_thread_fn, NULL);
	if (rc != 0)
	{
		pthread_mutex_lock(&g_state_mtx);
		g_running = false;
		pthread_mutex_unlock(&g_state_mtx);
		return -1;
	}
	return 0;
}

int LineSensor_Stop(void)
{
	pthread_mutex_lock(&g_state_mtx);
	if (!g_running)
	{
		pthread_mutex_unlock(&g_state_mtx);
		return 0;
	}
	g_stop_requested = true;
	pthread_mutex_unlock(&g_state_mtx);

	/* wake up thread in case it's sleeping */
	pthread_cond_broadcast(&g_state_cv);

	pthread_join(g_thread, NULL);

	pthread_mutex_lock(&g_state_mtx);
	g_running = false;
	pthread_mutex_unlock(&g_state_mtx);
	return 0;
}

bool LineSensor_GetLatest(LineSensorSnapshot *out_snap)
{
	pthread_mutex_lock(&g_state_mtx);
	if (!g_has_snapshot)
	{
		pthread_mutex_unlock(&g_state_mtx);
		return false;
	}
	if (out_snap)
		*out_snap = g_latest_snapshot;
	pthread_mutex_unlock(&g_state_mtx);
	return true;
}

/* Wait until any sensor becomes active (or timeout).
 * For convenience this waits until ANY of the three states differ from zero
 * - caller can interpret values as needed. Uses CLOCK_REALTIME for timedwait.
 */
bool LineSensor_WaitForAnyActive(unsigned int timeout_ms, LineSensorSnapshot *out_snap)
{
	if (timeout_ms == 0)
	{
		pthread_mutex_lock(&g_state_mtx);
		bool ok = g_has_snapshot &&
				  (g_latest_snapshot.states[0] || g_latest_snapshot.states[1] || g_latest_snapshot.states[2]);
		if (ok && out_snap)
			*out_snap = g_latest_snapshot;
		pthread_mutex_unlock(&g_state_mtx);
		return ok;
	}

	struct timespec now, abs;
	clock_gettime(CLOCK_REALTIME, &now);
	abs = now;
	long add_sec = timeout_ms / 1000;
	long add_ms = timeout_ms % 1000;
	abs.tv_sec += add_sec;
	abs.tv_nsec += add_ms * 1000000L;
	if (abs.tv_nsec >= 1000000000L)
	{
		abs.tv_sec += 1;
		abs.tv_nsec -= 1000000000L;
	}

	pthread_mutex_lock(&g_state_mtx);
	while (1)
	{
		if (g_has_snapshot &&
			(g_latest_snapshot.states[0] || g_latest_snapshot.states[1] || g_latest_snapshot.states[2]))
		{
			if (out_snap)
				*out_snap = g_latest_snapshot;
			pthread_mutex_unlock(&g_state_mtx);
			return true;
		}
		int rc = pthread_cond_timedwait(&g_state_cv, &g_state_mtx, &abs);
		if (rc == ETIMEDOUT)
		{
			pthread_mutex_unlock(&g_state_mtx);
			return false;
		}
	}
}

/* Register/unregister a callback. Callback will be invoked in sampling thread
 * context on each new sample. .
 */
void LineSensor_RegisterCallback(LineSensor_Callback cb, void *userdata)
{
	pthread_mutex_lock(&g_state_mtx);
	g_cb = cb;
	g_cb_userdata = userdata;
	pthread_mutex_unlock(&g_state_mtx);
}

/* Configuration */
void LineSensor_SetSampleRateHz(float hz)
{
	if (hz <= 0.0f)
		return;
	pthread_mutex_lock(&g_state_mtx);
	g_sample_rate_hz = hz;
	pthread_mutex_unlock(&g_state_mtx);
}

void LineSensor_SetPins(int pin0, int pin1, int pin2)
{
	pthread_mutex_lock(&g_state_mtx);
	g_pin0 = pin0;
	g_pin1 = pin1;
	g_pin2 = pin2;
	pthread_mutex_unlock(&g_state_mtx);
}

/* EOF */