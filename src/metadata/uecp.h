#ifndef NICAM_UECP_H
#define NICAM_UECP_H
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum { UECP_WIRE_MAX = 2 + 2 * (255 + 6) };
typedef struct {
    int ps_present, rt_present;
    char ps[9], rt[65];
} UecpFields;

/* Global-address UECP 5.1 PS and replacement RT. Only complete, valid
 * packets are published. Empty RT is represented by a carriage return. */
int uecp_read(const uint8_t *wire, size_t size, UecpFields *fields);
size_t uecp_write_rt(const char *text, uint8_t wire[UECP_WIRE_MAX]);

typedef struct {
    uint8_t packet[UECP_WIRE_MAX];
    size_t used;
    char text[65];
} NicamRtDecoder;

/* Zero-initialize one decoder per stream. Feed one descrambled 11-bit AD
 * word per good NICAM frame (AD0 = bit 0). Reset on retune or loss of lock.
 * A nonzero return is the validated replacement RT packet length in packet.
 * Consume it before the next call. text is NUL-terminated (empty = clear).
 * Repeats are returned so the caller can implement its own output policy. */
size_t nicam_rt_feed(NicamRtDecoder *decoder, uint16_t ad);

#ifdef __cplusplus
}
#endif
#endif
