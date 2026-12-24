#include "usb_protocol.h"
#include <string.h>
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static int16_t signed16(const uint8_t *p)
{
    uint16_t v = get16(p);
    return (int16_t)((v < 32768U) ? (int32_t)v : (int32_t)v - 65536);
}
uint16_t Nav_CRC16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xffffU;
    size_t i;
    for (i = 0; i < len; ++i) {
        unsigned bit;
        crc ^= (uint16_t)data[i] << 8;
        for (bit = 0; bit < 8; ++bit)
            crc = (uint16_t)((crc & 0x8000U) ? (crc << 1) ^ 0x1021U : crc << 1);
    }
    return crc;
}
int Nav_SeqNewer(uint16_t next, uint16_t previous)
{
    uint16_t delta = (uint16_t)(next - previous);
    return delta != 0U && delta <= 32767U;
}
void Nav_ParserReset(NavParser *parser) { memset(parser, 0, sizeof(*parser)); }
int Nav_ParseByte(NavParser *p, uint8_t byte, NavCommand *c)
{
    p->data[p->used++] = byte;
    /* A sliding window retains a trailing A5 and recovers after any damaged frame. */
    while (p->used && (p->data[0] != 0xa5U || (p->used >= 2U && p->data[1] != 0x5aU))) {
        --p->used;
        memmove(p->data, p->data + 1, p->used);
    }
    if (p->used < NAV_FRAME_SIZE) return 0;
    if (p->data[2] != 0x01U || get16(p->data + 14) != Nav_CRC16(p->data, 14)) {
        ++p->bad_frames;
        memmove(p->data, p->data + 1, --p->used);
        return 0;
    }
    c->enable = p->data[3]; c->seq = get16(p->data + 4); c->grant = get16(p->data + 6);
    c->vx = signed16(p->data + 8); c->vy = signed16(p->data + 10); c->wz = signed16(p->data + 12);
    p->used = 0;
    return 1;
}
void Nav_EncodeStatus(const NavStatus *s, uint8_t f[NAV_FRAME_SIZE])
{
    f[0] = 0xa5; f[1] = 0x5a; f[2] = 0x81; f[3] = s->mode;
    put16(f + 4, s->seq); put16(f + 6, s->grant);
    f[8] = s->flags & 0x03U; f[9] = s->motors & 0x0fU;
    put16(f + 10, s->fault & 0x1fU); put16(f + 12, s->ack);
    put16(f + 14, Nav_CRC16(f, 14));
}
