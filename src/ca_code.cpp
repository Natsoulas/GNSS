#include "homesim/ca_code.hpp"

namespace homesim {

namespace {

// G2 output taps (1-based register stages) per PRN, IS-GPS-200 Table 3-Ia.
constexpr int kG2Taps[32][2] = {
    {2, 6},  {3, 7},  {4, 8},  {5, 9},  {1, 9},  {2, 10}, {1, 8},  {2, 9},
    {3, 10}, {2, 3},  {3, 4},  {5, 6},  {6, 7},  {7, 8},  {8, 9},  {9, 10},
    {1, 4},  {2, 5},  {3, 6},  {4, 7},  {5, 8},  {6, 9},  {1, 3},  {4, 6},
    {5, 7},  {6, 8},  {7, 9},  {8, 10}, {1, 6},  {2, 7},  {3, 8},  {4, 9},
};

}  // namespace

bool generate_ca_code(int prn, CaCode* out) {
  if (prn < 1 || prn > 32) return false;
  // Registers hold stages 1..10 at indices 0..9, all initialized to ones.
  uint8_t g1[10], g2[10];
  for (int i = 0; i < 10; ++i) g1[i] = g2[i] = 1;
  const int t1 = kG2Taps[prn - 1][0] - 1;
  const int t2 = kG2Taps[prn - 1][1] - 1;

  for (int chip = 0; chip < 1023; ++chip) {
    const uint8_t g2i = g2[t1] ^ g2[t2];
    (*out)[chip] = g1[9] ^ g2i;
    // G1 = 1 + x^3 + x^10, G2 = 1 + x^2 + x^3 + x^6 + x^8 + x^9 + x^10
    const uint8_t fb1 = g1[2] ^ g1[9];
    const uint8_t fb2 = g2[1] ^ g2[2] ^ g2[5] ^ g2[7] ^ g2[8] ^ g2[9];
    for (int i = 9; i > 0; --i) {
      g1[i] = g1[i - 1];
      g2[i] = g2[i - 1];
    }
    g1[0] = fb1;
    g2[0] = fb2;
  }
  return true;
}

}  // namespace homesim
