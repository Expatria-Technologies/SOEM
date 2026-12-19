/*
 * This software is dual-licensed under GPLv3 and a commercial
 * license. See the file LICENSE.md distributed with this software for
 * full license information.
 */

#include "oshw.h"
#include <stdlib.h>

#include "PicoRawRMII_Driver.h"

/* RP2350 is little endian; the Ethernet header is big endian. */
uint16 oshw_htons(const uint16 host)
{
   return __builtin_bswap16(host);
}

uint16 oshw_ntohs(const uint16 network)
{
   return __builtin_bswap16(network);
}

ec_adaptert *oshw_find_adapters(void)
{
   return NULL;
}

void oshw_free_adapters(ec_adaptert *adapter)
{
   (void)adapter;
}

int oshw_mac_init(const uint8_t *mac_address)
{
   /* rmii-link has no MAC filter: every frame on the wire is received, and
    * SOEM writes its own source MAC into each frame. Nothing to do. */
   (void)mac_address;
   return 0;
}

int oshw_mac_send(const void *payload, size_t tot_len)
{
   if (tot_len > RMII_MAX_FRAME_NOFCS)
   {
      return -1;
   }
   return rmii_send_frame((const uint8_t *)payload, (uint16_t)tot_len) ? (int)tot_len : -1;
}

int oshw_mac_recv(void *buffer, size_t buffer_length)
{
   uint16_t maxlen = buffer_length > 0xFFFF ? 0xFFFF : (uint16_t)buffer_length;
   return (int)rmii_recv_frame((uint8_t *)buffer, maxlen);
}
