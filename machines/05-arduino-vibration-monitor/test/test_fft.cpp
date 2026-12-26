// Compares the fixed-point FFT with a double precision DFT.
#include "../vibration_monitor/fft128.h"
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
int main() {
  double worst = 0; srand(1);
  for (int trial = 0; trial < 50; ++trial) {
    int16_t re[128], im[128] = {0}; double x[128];
    for (int n = 0; n < 128; ++n) {
      x[n] = trial < 25 ? 12000 * std::sin(2 * M_PI * (trial + 1.3) * n / 128) : rand() % 30000 - 15000;
      re[n] = (int16_t)x[n]; x[n] = re[n];
    }
    fft128(re, im);
    for (int k = 0; k < 128; ++k) {
      std::complex<double> s = 0;
      for (int n = 0; n < 128; ++n) s += x[n] * std::polar(1.0, -2 * M_PI * k * n / 128);
      worst = std::fmax(worst, std::abs(s / 128.0 - std::complex<double>(re[k], im[k])));
    }
  }
  std::printf("largest FFT error: %.2f LSB of 32768\n", worst);
  std::puts(worst < 8 ? "FFT test passed" : "FFT TEST FAILED");
  return worst >= 8;
}
