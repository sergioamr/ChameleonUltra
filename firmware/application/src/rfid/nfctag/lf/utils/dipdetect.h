#pragma once

#include <stdint.h>

/*
 * Transition detector for ADC samples of the LF antenna.
 *
 * On the Ultra each rising step of the tag's modulation shows in the ADC as a
 * short dip followed by a sharp rise (the falling steps are hidden where the
 * ADC clips). A dip is a sample that is the lowest of the five around it and
 * is followed, within three samples, by a rise of at least `prominence`. Dips
 * closer than three samples are one dip, at the lowest sample.
 *
 * The intervals between dips, in carrier cycles, are what the comparator would
 * give for the rising edges, so they can feed the same edge decoders.
 */

#define DIPDETECT_WINDOW (8)

typedef struct {
    uint8_t ring[DIPDETECT_WINDOW];
    uint32_t n;          // samples fed so far
    uint8_t prominence;  // minimum rise after a dip
    uint8_t scale;       // carrier cycles per sample
    uint32_t pending;    // position of the dip not yet reported
    uint8_t pending_val;
    uint32_t last;       // position of the last reported dip
    uint8_t state;       // 0: no dip yet, 1: pending only, 2: pending and last
} dipdetect;

void dipdetect_init(dipdetect *d, uint8_t prominence, uint8_t scale);

/*
 * Feed one sample. Returns the interval in carrier cycles (capped at 255)
 * between the last two dips when one is complete, otherwise 0.
 */
uint8_t dipdetect_feed(dipdetect *d, uint8_t sample);

/*
 * The same intervals from the rising steps themselves: the largest one-sample
 * rise of at least `min_jump`, rises closer than three samples being one. The
 * dip before a rise drifts with the length of the bit before it, the rise does
 * not, so on a steady strong signal this gives cleaner intervals; on a weak
 * one the dips are easier to see. Readers run both.
 */
typedef struct {
    uint8_t prev;
    uint32_t n;
    uint8_t min_jump;
    uint8_t scale;
    uint32_t pending;
    uint8_t pending_jump;
    uint32_t last;
    uint8_t state;
} jumpdetect;

void jumpdetect_init(jumpdetect *d, uint8_t min_jump, uint8_t scale);
uint8_t jumpdetect_feed(jumpdetect *d, uint8_t sample);
