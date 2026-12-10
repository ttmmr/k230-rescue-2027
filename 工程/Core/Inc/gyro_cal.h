#ifndef RESCUE_GYRO_CAL_H
#define RESCUE_GYRO_CAL_H
#include <stdint.h>

/* 100 Hz Z gyro, raw sensor counts. All wheels must remain at the
   reference throughout a new uninterrupted three-second window. */
#define GYRO_CAL_N 300
typedef struct {
    uint16_t n, settle, ref[4];
    int16_t lo, hi;
    int32_t sum, sum2;
} GyroCal;

static void GyroCal_Reset(GyroCal *s)
{
    s->n = 0; s->settle = 30; s->sum = 0; s->sum2 = 0;
}

static int GyroCal_Add(GyroCal *s, int16_t raw, const uint16_t enc[4], short *bias)
{
    unsigned i;
    if (s->settle) { --s->settle; return 0; }
    if (raw < -600 || raw > 600) { GyroCal_Reset(s); return 0; }
    if (!s->n) {
        for (i = 0; i < 4; ++i) s->ref[i] = enc[i];
        s->lo = raw; s->hi = raw;
    } else {
        for (i = 0; i < 4; ++i) {
            int16_t d = (int16_t)(enc[i] - s->ref[i]);
            if (d > 3 || d < -3) { GyroCal_Reset(s); return 0; }
        }
        if (raw < s->lo) s->lo = raw;
        if (raw > s->hi) s->hi = raw;
        if (s->hi - s->lo > 64) { GyroCal_Reset(s); return 0; }
    }
    s->sum += raw; s->sum2 += (int32_t)raw * raw;
    if (++s->n < GYRO_CAL_N) return 0;
    if ((int64_t)s->n * s->sum2 - (int64_t)s->sum * s->sum >
        (int64_t)s->n * s->n * 12 * 12) { GyroCal_Reset(s); return 0; }
    *bias = (short)((s->sum + (s->sum >= 0 ? s->n / 2 : -(s->n / 2))) / s->n);
    return 1;
}
static short GyroCorrect(short raw, short bias)
{
    int32_t rate = (int32_t)raw - bias;
    return (short)(rate > 32767 ? 32767 : rate < -32768 ? -32768 : rate);
}
/* Carry the signed half-LSB.ms across trapezoids, including sign changes. */
static int32_t GyroStep(short a, short b, uint32_t dt, int32_t *rem)
{
    int32_t twice = ((int32_t)a + b) * (int32_t)dt + *rem;
    int32_t step = twice / 2;
    *rem = twice - 2 * step;
    return step;
}
#endif
