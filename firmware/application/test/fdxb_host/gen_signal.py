#!/usr/bin/env python3
"""
Make a synthetic FDX-B antenna signal as the Ultra's FDX-B reader sees it:
one ADC sample per carrier cycle, min of every 4 (as fdxb_saadc_cb does).

    gen_signal.py <out.bin> <26 hex frame bytes | noise> [--noise N] [--jitter] [--seed S]

The envelope model follows captures of real chips on the Ultra: a high level
clipped at 255 that starts with a sharp rise, then decays to a plateau around
140-160 while the modulation is low.
"""
import argparse
import random


def diphase_levels(frame):
    """128-bit FDX-B frame -> levels per half bit (inverted diphase: 0 has a mid-bit change)."""
    bits = [0] * 10 + [1]
    for byte in frame:
        bits += [(byte >> (7 - i)) & 1 for i in range(8)] + [1]
    level, out = 1, []
    for b in bits:
        level ^= 1                  # change at every bit boundary
        out.append(level)
        if b == 0:
            level ^= 1              # and in the middle of a 0
        out.append(level)
    return out


def envelope(levels, frames, noise, jitter, rng):
    samples, prev = [], 0
    for _ in range(frames):
        for lv in levels:
            n = 16 + (rng.choice((-1, 0, 0, 1)) if jitter else 0)
            for k in range(n):
                if lv:
                    v = 255
                else:
                    v = 150 + 105 * (0.6 ** k)  # decay after the high level
                samples.append(v + rng.uniform(-noise, noise))
            prev = lv
    clip = [max(0, min(255, int(v))) for v in samples]
    return bytes(min(clip[i:i + 4]) for i in range(0, len(clip) - 3, 4))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('frame')
    ap.add_argument('--noise', type=float, default=0)
    ap.add_argument('--jitter', action='store_true')
    ap.add_argument('--frames', type=int, default=6)
    ap.add_argument('--seed', type=int, default=1)
    a = ap.parse_args()
    rng = random.Random(a.seed)
    if a.frame == 'noise':
        data = bytes(max(0, min(255, int(190 + rng.gauss(0, 15)))) for _ in range(a.frames * 1024))
    else:
        data = envelope(diphase_levels(bytes.fromhex(a.frame)), a.frames, a.noise, a.jitter, rng)
    open(a.out, 'wb').write(data)


if __name__ == '__main__':
    main()
