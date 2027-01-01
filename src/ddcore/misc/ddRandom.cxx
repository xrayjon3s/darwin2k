#include <ddRandom.h>

#include <math.h>
#include <stdint.h>

// the linear congruential generator that POSIX specifies for lrand48()
static thread_local uint64_t state = 0;

static uint64_t next(void) {
  state = (state * 0x5DEECE66DULL + 0xB) & ((uint64_t(1) << 48) - 1);
  return state;
}

void seedRandom(long seed) {
  state = (uint64_t(uint32_t(seed)) << 16) + 0x330E;
}

long randomInteger(void) { return long(next() >> 17); }

double randomDouble(void) { return ldexp(double(next()), -48); }
