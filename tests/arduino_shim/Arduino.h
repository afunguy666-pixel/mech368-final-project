// Minimal host stand-in for <Arduino.h>, enough to compile firmware/revd/CarMain/line.cpp
// on a PC for the line-direction replay test. Not used by any firmware build.
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <algorithm>

using std::max;
using std::min;

template <typename T, typename L, typename H>
T constrain(T x, L lo, H hi) { return x < lo ? T(lo) : (x > H(hi) ? T(hi) : x); }

#define A0 14
#define A1 15
#define A2 16
#define A3 17
#define A4 18
#define A5 19
#define A6 20
#define A7 21

class Stream {
 public:
  void print(const char* s) { fputs(s, stdout); }
  void print(char c) { fputc(c, stdout); }
  void print(unsigned v) { printf("%u", v); }
  void print(int v) { printf("%d", v); }
  void println() { fputc('\n', stdout); }
};
