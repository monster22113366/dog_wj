#include "sbus.h"

#include <string.h>

bool sbus_decode(const uint8_t f[SBUS_FRAME_LEN], sbus_frame_t *out)
{
    if (f[0] != 0x0f || f[24] != 0x00 || (f[23] & 0xf0)) return false;
    /* Same 16 little-endian 11-bit slots as dog_test's parser. */
    for (unsigned i=0; i<SBUS_CHANNELS; ++i) {
        uint16_t value=0;
        for (unsigned b=0; b<11; ++b) {
            unsigned bit=11*i+b;
            value |= ((f[1+bit/8] >> (bit%8)) & 1U) << b;
        }
        out->ch[i]=value;
    }
    out->ch17=(f[23]&1U)!=0;
    out->ch18=(f[23]&2U)!=0;
    out->lost=(f[23]&4U)!=0;
    out->failsafe=(f[23]&8U)!=0;
    return true;
}

bool sbus_feed(sbus_parser_t *p, uint8_t byte, sbus_frame_t *out)
{
    if (p->used == 0 && byte != 0x0f) return false;
    p->bytes[p->used++]=byte;
    if (p->used != SBUS_FRAME_LEN) return false;
    if (sbus_decode(p->bytes, out)) {
        p->used=0;
        return true;
    }
    ++p->bad;
    uint8_t first=1;
    while (first<SBUS_FRAME_LEN && p->bytes[first]!=0x0f) ++first;
    p->used=SBUS_FRAME_LEN-first;
    memmove(p->bytes,p->bytes+first,p->used);
    return false;
}
