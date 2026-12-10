/* M16f: checks the inline MAC product formula (q = m >> 23 with half-even rounding) against the
 * M16c sequence it replaced, on edge values, exact halves and random pairs. Build: cl /O2 macproof.c */
#include <stdio.h>
#include <stdint.h>
static uint64_t rs = 88172645463325252ull;
static uint64_t xr(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return rs; }
/* M16c/M16e inline: p = (x*y) << 1; f = p >>> 24; RT round; f &= 2^40-1; r = sext40(f) unless x==y==0x80000000 */
static int64_t oldf(int32_t x, int32_t y, int rt) {
    uint64_t p = (uint64_t)((int64_t)x * (int64_t)y) << 1;
    uint64_t f = p >> 24;
    if (rt) { uint64_t rem = p & 0xffffff; f += (rem > 0x800000) || (rem == 0x800000 && (f & 1)); }
    f &= (1ull << 40) - 1;
    int64_t r = (int64_t)(f << 24) >> 24;
    if ((uint32_t)x == 0x80000000u && (uint32_t)y == 0x80000000u) r = (int64_t)f;
    return r;
}
static int64_t newf(int32_t x, int32_t y, int rt) {
    int64_t m = (int64_t)x * (int64_t)y;
    if (rt) m = m + (int64_t)((m >> 23) & 1) + 0x3FFFFF;
    return m >> 23;
}
int main(void) {
    static const uint32_t e[] = {0, 1, 2, 3, 0xffffffff, 0xfffffffe, 0x80000000, 0x80000001, 0x7fffffff, 0x7ffffffe,
        0x400000, 0x800000, 0xC00000, 0x40000000, 0xC0000000, 0x00010000, 0xffff0000, 0x00008000, 0xffff8000, 0x00000800};
    unsigned long long bad = 0, n = 0;
    for (int rt = 0; rt < 2; rt++) {
        for (int i = 0; i < 20; i++) for (int j = 0; j < 20; j++) for (int di = -3; di <= 3; di++) for (int dj = -3; dj <= 3; dj++) {
            int32_t x = (int32_t)(e[i] + di), y = (int32_t)(e[j] + dj); n++;
            if (oldf(x, y, rt) != newf(x, y, rt)) { if (bad++ < 10) printf("DIFF rt%d x %08x y %08x old %llx new %llx\n", rt, x, y, (long long)oldf(x,y,rt), (long long)newf(x,y,rt)); }
        }
        for (long k = 0; k < 100000000; k++) {
            uint64_t r = xr(); int32_t x = (int32_t)r, y = (int32_t)(r >> 32);
            if (k & 1) { y = (int32_t)((uint32_t)y & 0xff7fffffu); }   /* vary */
            n++;
            if (oldf(x, y, rt) != newf(x, y, rt)) { if (bad++ < 10) printf("DIFF rt%d x %08x y %08x\n", rt, x, y); }
        }
        /* exact half cases: m low 23 bits == 0x400000 */
        for (long k = 0; k < 20000000; k++) {
            int32_t x = (int32_t)xr(); if (!(x & 1)) x |= 1;
            /* pick y so that x*y has bit pattern ...: try y = 0x400000 * odd/ x not integer; use y = (1<<22) */
            int32_t y = (int32_t)(((uint32_t)xr() & ~0x7fffffu) | 0x400000u);
            n++;
            if (oldf(x, y, rt) != newf(x, y, rt)) { if (bad++ < 10) printf("DIFF half rt%d x %08x y %08x\n", rt, x, y); }
            n++;
            if (oldf(1, y, rt) != newf(1, y, rt)) { if (bad++ < 10) printf("DIFF half1 rt%d y %08x\n", rt, y); }
        }
    }
    printf("checked %llu pairs, diffs %llu\n", n, bad);
    return bad != 0;
}
