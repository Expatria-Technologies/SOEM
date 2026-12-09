/*
 * This software is dual-licensed under GPLv3 and a commercial
 * license. See the file LICENSE.md distributed with this software for
 * full license information.
 */

/* OSAL for bare-metal Raspberry Pi RP2350 (Pico SDK).
 *
 * Time base is the 1 MHz system TIMER (time_us_64), which is shared by both
 * cores and never wraps in practice. SOEM only uses osal time for timeouts
 * and for the initial DC system time, so 1 us resolution is enough here; the
 * cyclic task uses its own sysclk-resolution timer (see ports/uflexicat).
 */

#include <osal.h>
#include <stdlib.h>

#include "pico/time.h"
#include "pico/mutex.h"
#include "pico/multicore.h"

/* Seconds from 1970-01-01 to 2000-01-01. osal_current_time() returns
 * this plus uptime, so ecx_configdc() starts DC system time at uptime. */
#define OSAL_PICO_EPOCH_2000 946684800LL

void osal_get_monotonic_time(ec_timet *ts)
{
   uint64_t usec = time_us_64();
   ts->tv_sec = (time_t)(usec / 1000000u);
   ts->tv_nsec = (long)((usec % 1000000u) * 1000u);
}

ec_timet osal_current_time(void)
{
   ec_timet ts;
   osal_get_monotonic_time(&ts);
   ts.tv_sec += OSAL_PICO_EPOCH_2000;
   return ts;
}

void osal_time_diff(ec_timet *start, ec_timet *end, ec_timet *diff)
{
   osal_timespecsub(end, start, diff);
}

void osal_timer_start(osal_timert *self, uint32 timeout_usec)
{
   ec_timet start_time;
   ec_timet timeout;

   osal_get_monotonic_time(&start_time);
   osal_timespec_from_usec(timeout_usec, &timeout);
   osal_timespecadd(&start_time, &timeout, &self->stop_time);
}

boolean osal_timer_is_expired(osal_timert *self)
{
   ec_timet current_time;
   int is_not_yet_expired;

   osal_get_monotonic_time(&current_time);
   is_not_yet_expired = osal_timespeccmp(&current_time, &self->stop_time, <);

   return is_not_yet_expired == FALSE;
}

int osal_usleep(uint32 usec)
{
   sleep_us(usec);
   return 0;
}

int osal_monotonic_sleep(ec_timet *ts)
{
   uint64_t target = (uint64_t)ts->tv_sec * 1000000u + (uint64_t)ts->tv_nsec / 1000u;
   uint64_t now = time_us_64();
   if (target > now)
   {
      sleep_us(target - now);
   }
   return 0;
}

void *osal_malloc(size_t size)
{
   return malloc(size);
}

void osal_free(void *ptr)
{
   free(ptr);
}

/* Bare metal: the only extra "thread" available is core 1. */
static void (*core1_func)(void *);
static void *core1_param;
static volatile bool core1_used;

static void core1_trampoline(void)
{
   core1_func(core1_param);
   for (;;)
   {
      __wfe();
   }
}

int osal_thread_create(void *thandle, int stacksize, void *func, void *param)
{
   (void)stacksize;
   if (core1_used || func == NULL)
   {
      return 0;
   }
   core1_used = true;
   core1_func = (void (*)(void *))func;
   core1_param = param;
   multicore_launch_core1(core1_trampoline);
   if (thandle)
   {
      *(void **)thandle = (void *)core1_trampoline;
   }
   return 1;
}

int osal_thread_create_rt(void *thandle, int stacksize, void *func, void *param)
{
   return osal_thread_create(thandle, stacksize, func, param);
}

void *osal_mutex_create(void)
{
   mutex_t *m = (mutex_t *)malloc(sizeof(mutex_t));
   if (m)
   {
      mutex_init(m);
   }
   return m;
}

void osal_mutex_destroy(void *mutex)
{
   free(mutex);
}

void osal_mutex_lock(void *mutex)
{
   mutex_enter_blocking((mutex_t *)mutex);
}

void osal_mutex_unlock(void *mutex)
{
   mutex_exit((mutex_t *)mutex);
}
