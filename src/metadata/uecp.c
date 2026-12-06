#include "uecp.h"
#include <string.h>

static uint16_t checksum(const uint8_t *bytes, size_t n) {
    uint16_t crc = 0xffff;
    while (n--) {
        crc ^= *bytes++ << 8;
        for (int k = 0; k < 8; ++k)
            crc = (crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0);
    }
    return (uint16_t)~crc;
}

int uecp_read(const uint8_t *wire, size_t size, UecpFields *fields) {
    uint8_t raw[261];
    size_t n = 0;
    if (size < 2 || wire[0] != 0xfe || wire[size-1] != 0xff) return 0;
    for (size_t i = 1; i < size-1; ++i) {
        uint8_t b = wire[i];
        if (b == 0xfd) {
            if (++i >= size-1 || wire[i] > 2) return 0;
            b += wire[i];
        } else if (b > 0xfd) return 0;
        if (n == sizeof(raw)) return 0;
        raw[n++] = b;
    }
    if (n < 6 || raw[0] || raw[1] || n != 6u + raw[3] ||
        checksum(raw, n-2) != (raw[n-2] << 8 | raw[n-1])) return 0;
    UecpFields result = {0};
    size_t end = n-2, i = 4;
    while (i < end) {
        if (end-i < 3) return 0;
        uint8_t mec = raw[i++], dataset = raw[i++], service = raw[i++];
        if ((dataset > 1 && dataset != 255) || service > 1) return 0;
        size_t length;
        char *dest;
        if (mec == 2) {
            length = 8;
            dest = result.ps;
            result.ps_present = 1;
        } else if (mec == 10) {
            if (end-i < 2) return 0;
            unsigned mel = raw[i++], control = raw[i++];
            if (mel < 2 || mel > 65 || (control & 0xe1) != 1) return 0;
            length = mel-1;
            dest = result.rt;
            result.rt_present = 1;
        } else return 0;
        if (length > end-i) return 0;
        memcpy(dest, raw+i, length);
        i += length;
        if (mec == 10 && dest[length-1] == '\r') --length;
        dest[length] = 0;
        for (size_t k = 0; k < length; ++k)
            if ((unsigned char)dest[k] < 32 || (unsigned char)dest[k] > 126) return 0;
    }
    *fields = result;
    return result.rt_present || result.ps_present;
}

size_t uecp_write_rt(const char *text, uint8_t wire[UECP_WIRE_MAX]) {
    size_t len = strlen(text);
    if (!len) { text = "\r"; len = 1; }
    if (len > 64) return 0;
    uint8_t raw[75] = {0, 0, 0, 5+len, 10, 0, 0, 1+len, 1};
    memcpy(raw+9, text, len);
    uint16_t crc = checksum(raw, 9+len);
    raw[9+len] = crc >> 8;
    raw[10+len] = crc;
    size_t n = 0;
    wire[n++] = 0xfe;
    for (size_t i = 0; i < 11+len; ++i) {
        uint8_t b = raw[i];
        if (b >= 0xfd) { wire[n++] = 0xfd; b -= 0xfd; }
        wire[n++] = b;
    }
    wire[n++] = 0xff;
    return n;
}

size_t nicam_rt_feed(NicamRtDecoder *d, uint16_t ad) {
    if ((ad >> 8) != 4) return 0;
    uint8_t byte = (uint8_t)ad;
    if (byte == 0xfe) d->used = 0;
    else if (!d->used) return 0;
    if (d->used == sizeof(d->packet)) { d->used = 0; return 0; }
    d->packet[d->used++] = byte;
    if (byte != 0xff) return 0;
    UecpFields fields;
    int valid = uecp_read(d->packet, d->used, &fields);
    d->used = 0;
    if (!valid || !fields.rt_present || fields.ps_present) return 0;
    strcpy(d->text, fields.rt);
    return uecp_write_rt(d->text, d->packet);
}
