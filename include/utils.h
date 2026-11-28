#ifndef UTILS_H
#define UTILS_H

#include <string.h>

#include "config.h"

namespace utils {

// clamp value between min and max inlined for performance
// flaot version
inline float __attribute__((always_inline)) clamp(float value, float min_val, float max_val) {
  return fminf(fmaxf(value, min_val), max_val);
}
// int version
inline int __attribute__((always_inline)) clamp(int value, int min_val, int max_val) {
  if (value < min_val) return min_val;
  if (value > max_val) return max_val;
  return value;
}

// quake III fast inverse square root algorithm
// inlined for performance
// the bit twiddling goes through memcpy rather than a pointer cast: casting a
// float* to an int* breaks strict aliasing and -O3 is free to miscompile it.
// it has to be __builtin_memcpy because the esp32 framework builds with
// -fno-builtin-memcpy, which turns a plain memcpy into two real library calls
// inside the hottest loop of the separation pass
inline float __attribute__((always_inline)) fastInvSqrt(float number) {
  const float threehalfs = 1.5F;
  float half_number = number * 0.5F;
  int32_t bits;
  float result;

  __builtin_memcpy(&bits, &number, sizeof(bits));  // reinterpret the float bits as an integer
  bits = 0x5f3759df - (bits >> 1);                 // generate initial approximation using the magic number constant
  __builtin_memcpy(&result, &bits, sizeof(result));

  result = result * (threehalfs - (half_number * result * result));  // one newton iteration to improve precision

  return result;
}

// qmi8658 sensor functions
bool initQMI8658();
// returns false when the i2c read comes up short, leaving the outputs untouched
bool readQMI8658Accel(float* x, float* y, float* z);
void writeRegister(uint8_t reg, uint8_t value);
uint8_t readRegister(uint8_t reg);

}  // namespace utils

#endif
