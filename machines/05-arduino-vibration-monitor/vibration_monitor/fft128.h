// 128-point radix-2 fixed-point FFT for AVR (Q15 twiddles, scaled by 1/2 per stage).
// Output is X[k]/128, so a sine of amplitude A gives |X| = A/2 at its bin.
#pragma once
#include <stdint.h>
#include <math.h>
#ifdef __AVR__
#include <avr/pgmspace.h>
#else
#define PROGMEM
#define pgm_read_word(p) (*(p))
#endif

const uint8_t FFT_LOG2 = 7;
const uint8_t FFT_N = 128;

// sin(2*pi*k/128) for k = 0..32, the rest follows from symmetry
static const int16_t QSIN[33] PROGMEM = {
  0, 1608, 3212, 4808, 6393, 7962, 9512, 11039, 12539, 14010, 15446, 16846, 18204, 19519, 20787, 22005, 23170,
  24279, 25329, 26319, 27245, 28105, 28898, 29621, 30273, 30852, 31356, 31785, 32137, 32412, 32609, 32728, 32767};

static inline int16_t sin128(uint8_t k) {   // k in 0..63
  return k <= 32 ? (int16_t)pgm_read_word(&QSIN[k]) : (int16_t)pgm_read_word(&QSIN[64 - k]);
}
static inline int16_t cos128(uint8_t k) {
  return k <= 32 ? (int16_t)pgm_read_word(&QSIN[32 - k]) : -(int16_t)pgm_read_word(&QSIN[k - 32]);
}
static inline int16_t mulQ15(int16_t a, int16_t b) { return (int16_t)(((int32_t)a * b + 16384) >> 15); }

static void fft128(int16_t *re, int16_t *im) {
  for (uint8_t i = 0, j = 0; i < FFT_N; ++i) {            // bit reversal
    if (j > i) { int16_t t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
    uint8_t m = FFT_N >> 1;
    while (m && (j & m)) { j ^= m; m >>= 1; }
    j |= m;
  }
  for (uint8_t s = 0; s < FFT_LOG2; ++s) {
    const uint8_t half = 1 << s, step = 64 >> s;
    for (uint8_t k = 0; k < half; ++k) {
      const int16_t c = cos128(k * step), w = -sin128(k * step);
      for (uint16_t a = k; a < FFT_N; a += 2 * half) {
        const uint8_t b = a + half;
        const int16_t tr = mulQ15(re[b] >> 1, c) - mulQ15(im[b] >> 1, w);
        const int16_t ti = mulQ15(re[b] >> 1, w) + mulQ15(im[b] >> 1, c);
        const int16_t ur = re[a] >> 1, ui = im[a] >> 1;
        re[a] = ur + tr; im[a] = ui + ti; re[b] = ur - tr; im[b] = ui - ti;
      }
    }
  }
}

// Hann window: 0.5*(1 - cos(2*pi*n/128))
static void hann128(int16_t *x) {
  for (uint8_t n = 0; n < FFT_N; ++n) {
    const int16_t c = n < 64 ? cos128(n) : -cos128(n - 64);
    x[n] = mulQ15(x[n], (int16_t)((32767L - c) >> 1));
  }
}
