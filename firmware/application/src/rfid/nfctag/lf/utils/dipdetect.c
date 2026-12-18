#include "dipdetect.h"

#include <string.h>

#define AT(d, pos) ((d)->ring[(pos) % DIPDETECT_WINDOW])

void dipdetect_init(dipdetect *d, uint8_t prominence, uint8_t scale) {
    memset(d, 0, sizeof(*d));
    d->prominence = prominence;
    d->scale = scale;
}

uint8_t dipdetect_feed(dipdetect *d, uint8_t sample) {
    AT(d, d->n) = sample;
    d->n++;
    // The candidate needs two samples before it and three after it.
    if (d->n < 6) {
        return 0;
    }
    uint32_t c = d->n - 4;
    uint8_t v = AT(d, c);

    for (uint32_t i = c - 2; i <= c + 2; i++) {
        if (AT(d, i) < v) {
            return 0;
        }
    }
    uint8_t rise = 0;
    for (uint32_t i = c + 1; i <= c + 3; i++) {
        if (AT(d, i) > rise) {
            rise = AT(d, i);
        }
    }
    if (rise < v || rise - v < d->prominence) {
        return 0;
    }

    if (d->state == 0) {
        d->pending = c;
        d->pending_val = v;
        d->state = 1;
        return 0;
    }
    if (c - d->pending < 3) {
        // Same dip: keep the lowest sample.
        if (v < d->pending_val) {
            d->pending = c;
            d->pending_val = v;
        }
        return 0;
    }

    uint8_t interval = 0;
    if (d->state == 2) {
        uint32_t cycles = (d->pending - d->last) * d->scale;
        interval = cycles > 255 ? 255 : (uint8_t)cycles;
    }
    d->last = d->pending;
    d->state = 2;
    d->pending = c;
    d->pending_val = v;
    return interval;
}

void jumpdetect_init(jumpdetect *d, uint8_t min_jump, uint8_t scale) {
    memset(d, 0, sizeof(*d));
    d->min_jump = min_jump;
    d->scale = scale;
}

uint8_t jumpdetect_feed(jumpdetect *d, uint8_t sample) {
    uint32_t i = d->n++;
    uint8_t prev = d->prev;
    d->prev = sample;
    if (i == 0 || sample < prev || sample - prev < d->min_jump) {
        return 0;
    }
    uint8_t jump = sample - prev;

    if (d->state == 0) {
        d->pending = i;
        d->pending_jump = jump;
        d->state = 1;
        return 0;
    }
    if (i - d->pending < 3) {
        // Same rise: keep the steepest step.
        if (jump > d->pending_jump) {
            d->pending = i;
            d->pending_jump = jump;
        }
        return 0;
    }

    uint8_t interval = 0;
    if (d->state == 2) {
        uint32_t cycles = (d->pending - d->last) * d->scale;
        interval = cycles > 255 ? 255 : (uint8_t)cycles;
    }
    d->last = d->pending;
    d->state = 2;
    d->pending = i;
    d->pending_jump = jump;
    return interval;
}
