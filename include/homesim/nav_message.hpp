#pragma once

#include <array>
#include <cstdint>

#include "homesim/ephemeris.hpp"

namespace homesim {

// One LNAV subframe: ten 30-bit words as transmitted (parity applied, data bits
// complemented where D30* = 1). Bit 1 of each word is the MSB of the low 30 bits.
using Subframe = std::array<uint32_t, 10>;

// Builds the 24 source data bits of each word (bits 1..24, MSB first, before parity).
// `subframe_start_sow` is the GPS time at the start of the subframe (multiple of 6 s).
struct SubframeData {
  std::array<uint32_t, 10> words{};
};

class NavMessageEncoder {
 public:
  NavMessageEncoder(const Ephemeris& eph, const IonoUtc& iono_utc);

  // Returns the subframe that starts at `start` (sow must be a multiple of 6 s).
  // The subframe ID is derived from the time (ID = (sow/6 mod 5) + 1).
  Subframe subframe_at(const GpsTime& start) const;

  // Source data (pre-parity) for subframe `id` (1..5) starting at `start`.
  SubframeData subframe_data(int id, const GpsTime& start) const;

 private:
  Ephemeris eph_;
  IonoUtc iono_utc_;
};

// Encodes 24 data bits with the IS-GPS-200 (32,26) Hamming parity given the last two
// bits (D29*, D30*) of the previous word. Returns a 30-bit transmitted word.
uint32_t encode_word(uint32_t data24, int d29_prev, int d30_prev);

// Encodes a word whose bits 23-24 are free, choosing them so that D29 = D30 = 0.
uint32_t encode_word_zero_tail(uint32_t data22_shifted, int d29_prev, int d30_prev);

// Checks parity of a transmitted word and recovers its 24 source data bits.
bool decode_word(uint32_t word30, int d29_prev, int d30_prev, uint32_t* data24);

// Encodes all ten words of a subframe with parity chaining (subframe starts with D29*=D30*=0).
Subframe encode_subframe(const SubframeData& data);

// Fields decoded from subframes 1-3 (used for round-trip tests and debugging).
struct DecodedEphemeris {
  int week_mod1024 = 0, iodc = 0, iode2 = 0, iode3 = 0, health = 0, ura = 0;
  double tgd = 0, toc = 0, af0 = 0, af1 = 0, af2 = 0;
  double crs = 0, delta_n = 0, m0 = 0, cuc = 0, ecc = 0, cus = 0, sqrt_a = 0, toe = 0;
  double cic = 0, omega0 = 0, cis = 0, i0 = 0, crc = 0, omega = 0, omega_dot = 0, idot = 0;
};
bool decode_ephemeris(const Subframe& sf1, const Subframe& sf2, const Subframe& sf3,
                      DecodedEphemeris* out);

// Reads TOW count (bits 1..17 of HOW) and subframe ID from a transmitted subframe.
bool decode_how(const Subframe& sf, int* tow_count, int* subframe_id);

}  // namespace homesim
