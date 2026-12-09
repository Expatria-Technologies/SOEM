/*
 * This software is dual-licensed under GPLv3 and a commercial
 * license. See the file LICENSE.md distributed with this software for
 * full license information.
 */

/* OSAL definitions for bare-metal Raspberry Pi RP2350 (Pico SDK). */

#ifndef _osal_defs_
#define _osal_defs_

#ifdef __cplusplus
extern "C" {
#endif

#include <time.h>

// define if debug printf is needed
#ifdef EC_DEBUG
#include <stdio.h>
#define EC_PRINT printf
#else
#define EC_PRINT(...) \
   do                 \
   {                  \
   } while (0)
#endif

#ifndef OSAL_PACKED
#define OSAL_PACKED_BEGIN
#define OSAL_PACKED __attribute__((__packed__))
#define OSAL_PACKED_END
#endif

#define ec_timet            struct timespec

/* No RTOS: a "thread" is core 1 (see osal_thread_create in osal.c). */
#define OSAL_THREAD_HANDLE  void *
#define OSAL_THREAD_FUNC    void
#define OSAL_THREAD_FUNC_RT void

/* Opaque here so SOEM core sources do not need Pico SDK headers.
 * The implementation is a Pico SDK mutex_t (safe across both cores). */
#define osal_mutext         void

#ifdef __cplusplus
}
#endif

#endif
