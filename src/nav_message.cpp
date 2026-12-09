#include "homesim/nav_message.hpp"

#include <cmath>
#include <vector>

#include "homesim/constants.hpp"

namespace homesim {

namespace {

constexpr uint32_t kPreamble = 0x8B;

// Bit i (1-based, MSB first) of a 24-bit data word.
inline int dbit(uint32_t d24, int i) { return (d24 >> (24 - i)) & 1; }

// Parity equations, IS-GPS-200 Table 20-XIV. Returns 6 parity bits D25..D30.
uint32_t parity_bits(uint32_t d, int d29p, int d30p) {
  auto x = [&](std::initializer_list<int> idx) {
    int v = 0;
    for (int i : idx) v ^= dbit(d, i);
    return v;
  };
  const int d25 = d29p ^ x({1, 2, 3, 5, 6, 10, 11, 12, 13, 14, 17, 18, 20, 23});
  const int d26 = d30p ^ x({2, 3, 4, 6, 7, 11, 12, 13, 14, 15, 18, 19, 21, 24});
  const int d27 = d29p ^ x({1, 3, 4, 5, 7, 8, 12, 13, 14, 15, 16, 19, 20, 22});
  const int d28 = d30p ^ x({2, 4, 5, 6, 8, 9, 13, 14, 15, 16, 17, 20, 21, 23});
  const int d29 = d30p ^ x({1, 3, 5, 6, 7, 9, 10, 14, 15, 16, 17, 18, 21, 22, 24});
  const int d30 = d29p ^ x({3, 5, 6, 8, 9, 10, 11, 13, 15, 19, 22, 23, 24});
  return (d25 << 5) | (d26 << 4) | (d27 << 3) | (d28 << 2) | (d29 << 1) | d30;
}

// Two's-complement field from a scaled value.
uint32_t scaled(double value, double scale, int bits) {
  const long long q = std::llround(value / scale);
  return static_cast<uint32_t>(q) & ((bits == 32) ? 0xFFFFFFFFu : ((1u << bits) - 1u));
}

// Packs sequential fields into 24-bit data words 3..10.
class Packer {
 public:
  void put(uint32_t value, int bits) {
    for (int i = bits - 1; i >= 0; --i) bits_.push_back((value >> i) & 1);
  }
  void put_scaled(double value, double scale, int bits) { put(scaled(value, scale, bits), bits); }
  void pad_to(size_t n) {
    while (bits_.size() < n) bits_.push_back(0);
  }
  // Fills words[2..9] (0-based) with the packed bits (192 bits).
  void store(std::array<uint32_t, 10>* words) {
    pad_to(192);
    for (int w = 0; w < 8; ++w) {
      uint32_t v = 0;
      for (int b = 0; b < 24; ++b) v = (v << 1) | bits_[w * 24 + b];
      (*words)[w + 2] = v;
    }
  }

 private:
  std::vector<uint8_t> bits_;
};

constexpr double P2(int n) { return n >= 0 ? static_cast<double>(1ull << n) : 1.0 / static_cast<double>(1ull << (-n)); }

// Sign-extends an n-bit field.
long long sext(uint64_t v, int bits) {
  const uint64_t sign = 1ull << (bits - 1);
  return static_cast<long long>((v ^ sign)) - static_cast<long long>(sign);
}

// Reads sequential fields back out of data words 3..10.
class Unpacker {
 public:
  explicit Unpacker(const std::array<uint32_t, 10>& data) {
    for (int w = 2; w < 10; ++w)
      for (int b = 23; b >= 0; --b) bits_.push_back((data[w] >> b) & 1);
  }
  uint64_t u(int bits) {
    uint64_t v = 0;
    for (int i = 0; i < bits; ++i) v = (v << 1) | bits_[pos_++];
    return v;
  }
  long long s(int bits) { return sext(u(bits), bits); }
  void skip(int bits) { pos_ += bits; }

 private:
  std::vector<uint8_t> bits_;
  size_t pos_ = 0;
};

}  // namespace

uint32_t encode_word(uint32_t data24, int d29_prev, int d30_prev) {
  data24 &= 0xFFFFFF;
  const uint32_t parity = parity_bits(data24, d29_prev, d30_prev);
  const uint32_t tx = d30_prev ? (~data24 & 0xFFFFFF) : data24;
  return (tx << 6) | parity;
}

uint32_t encode_word_zero_tail(uint32_t data24, int d29_prev, int d30_prev) {
  data24 &= 0xFFFFFC;
  for (uint32_t t = 0; t < 4; ++t) {
    const uint32_t w = encode_word(data24 | t, d29_prev, d30_prev);
    if ((w & 3u) == 0) return w;
  }
  return encode_word(data24, d29_prev, d30_prev);  // unreachable: a solution always exists
}

bool decode_word(uint32_t word30, int d29_prev, int d30_prev, uint32_t* data24) {
  uint32_t d = (word30 >> 6) & 0xFFFFFF;
  if (d30_prev) d = ~d & 0xFFFFFF;
  if (parity_bits(d, d29_prev, d30_prev) != (word30 & 0x3F)) return false;
  *data24 = d;
  return true;
}

Subframe encode_subframe(const SubframeData& data) {
  Subframe sf{};
  int d29 = 0, d30 = 0;
  for (int w = 0; w < 10; ++w) {
    const bool zero_tail = (w == 1 || w == 9);
    sf[w] = zero_tail ? encode_word_zero_tail(data.words[w], d29, d30)
                      : encode_word(data.words[w], d29, d30);
    d29 = (sf[w] >> 1) & 1;
    d30 = sf[w] & 1;
  }
  return sf;
}

NavMessageEncoder::NavMessageEncoder(const Ephemeris& eph, const IonoUtc& iono_utc)
    : eph_(eph), iono_utc_(iono_utc) {}

SubframeData NavMessageEncoder::subframe_data(int id, const GpsTime& start) const {
  SubframeData out;
  const GpsTime s = start.normalized();
  // TLM: preamble, 14-bit TLM message (0), integrity flag (0), reserved (0).
  out.words[0] = kPreamble << 16;
  // HOW: TOW count of the *next* subframe start, alert 0, anti-spoof 0, subframe ID.
  const int tow = static_cast<int>(std::lround(s.sow / 6.0) + 1) % 100800;
  out.words[1] = (static_cast<uint32_t>(tow) << 7) | (static_cast<uint32_t>(id) << 2);

  constexpr double sc = 1.0 / kGpsPi;  // radians -> semicircles
  Packer p;
  switch (id) {
    case 1: {
      const int iodc = static_cast<int>(eph_.iodc) & 0x3FF;
      p.put(static_cast<uint32_t>(s.week) & 0x3FF, 10);
      p.put(static_cast<uint32_t>(eph_.codes_on_l2) & 3, 2);
      p.put(0, 4);  // URA index (best accuracy); RINEX gives meters, not the index
      p.put(static_cast<uint32_t>(eph_.health) & 0x3F, 6);
      p.put(iodc >> 8, 2);
      p.put(static_cast<uint32_t>(eph_.l2p_flag) & 1, 1);
      p.pad_to(24 + 24 + 24 + 24 + 16);  // reserved bits through word 7, bits 1-16
      p.put_scaled(eph_.tgd, P2(-31), 8);
      p.put(iodc & 0xFF, 8);
      p.put_scaled(eph_.toc.sow, P2(4), 16);
      p.put_scaled(eph_.af2, P2(-55), 8);
      p.put_scaled(eph_.af1, P2(-43), 16);
      p.put_scaled(eph_.af0, P2(-31), 22);
      break;
    }
    case 2: {
      p.put(static_cast<uint32_t>(eph_.iode) & 0xFF, 8);
      p.put_scaled(eph_.crs, P2(-5), 16);
      p.put_scaled(eph_.delta_n * sc, P2(-43), 16);
      p.put_scaled(eph_.m0 * sc, P2(-31), 32);
      p.put_scaled(eph_.cuc, P2(-29), 16);
      p.put_scaled(eph_.ecc, P2(-33), 32);
      p.put_scaled(eph_.cus, P2(-29), 16);
      p.put_scaled(eph_.sqrt_a, P2(-19), 32);
      p.put_scaled(eph_.toe.sow, P2(4), 16);
      p.put(eph_.fit_interval > 4.0 ? 1 : 0, 1);
      p.put(0, 5);  // AODO
      break;
    }
    case 3: {
      p.put_scaled(eph_.cic, P2(-29), 16);
      p.put_scaled(eph_.omega0 * sc, P2(-31), 32);
      p.put_scaled(eph_.cis, P2(-29), 16);
      p.put_scaled(eph_.i0 * sc, P2(-31), 32);
      p.put_scaled(eph_.crc, P2(-5), 16);
      p.put_scaled(eph_.omega * sc, P2(-31), 32);
      p.put_scaled(eph_.omega_dot * sc, P2(-43), 24);
      p.put(static_cast<uint32_t>(eph_.iode) & 0xFF, 8);
      p.put_scaled(eph_.idot * sc, P2(-43), 14);
      break;
    }
    case 4: {
      // Page 18: ionospheric and UTC parameters.
      p.put(1, 2);   // data ID
      p.put(56, 6);  // SV ID 56 = page 18
      p.put_scaled(iono_utc_.alpha[0], P2(-30), 8);
      p.put_scaled(iono_utc_.alpha[1], P2(-27), 8);
      p.put_scaled(iono_utc_.alpha[2], P2(-24), 8);
      p.put_scaled(iono_utc_.alpha[3], P2(-24), 8);
      p.put_scaled(iono_utc_.beta[0], P2(11), 8);
      p.put_scaled(iono_utc_.beta[1], P2(14), 8);
      p.put_scaled(iono_utc_.beta[2], P2(16), 8);
      p.put_scaled(iono_utc_.beta[3], P2(16), 8);
      p.put_scaled(iono_utc_.a1, P2(-50), 24);
      p.put_scaled(iono_utc_.a0, P2(-30), 32);
      const int tot = iono_utc_.valid_utc ? iono_utc_.tot : 0;
      const int wnt = iono_utc_.valid_utc ? iono_utc_.wnt : s.week;
      p.put_scaled(tot, P2(12), 8);
      p.put(static_cast<uint32_t>(wnt) & 0xFF, 8);
      p.put(static_cast<uint32_t>(iono_utc_.leap_seconds) & 0xFF, 8);  // delta t_LS
      p.put(static_cast<uint32_t>(wnt) & 0xFF, 8);                     // WN_LSF
      p.put(1, 8);                                                       // DN
      p.put(static_cast<uint32_t>(iono_utc_.leap_seconds) & 0xFF, 8);  // delta t_LSF
      break;
    }
    case 5: {
      // Page 25: almanac reference time and health of SV 1-24 (all reported healthy).
      p.put(1, 2);
      p.put(51, 6);
      p.put(static_cast<uint32_t>(std::lround(s.sow / 4096.0)) & 0xFF, 8);  // t_oa
      p.put(static_cast<uint32_t>(s.week) & 0xFF, 8);                        // WN_a
      break;
    }
    default:
      break;
  }
  p.store(&out.words);
  return out;
}

Subframe NavMessageEncoder::subframe_at(const GpsTime& start) const {
  const GpsTime s = start.normalized();
  const int id = static_cast<int>(std::lround(s.sow / 6.0)) % 5 + 1;
  return encode_subframe(subframe_data(id, s));
}

namespace {

bool decode_all(const Subframe& sf, std::array<uint32_t, 10>* data) {
  int d29 = 0, d30 = 0;
  for (int w = 0; w < 10; ++w) {
    if (!decode_word(sf[w], d29, d30, &(*data)[w])) return false;
    d29 = (sf[w] >> 1) & 1;
    d30 = sf[w] & 1;
  }
  return ((*data)[0] >> 16) == kPreamble;
}

}  // namespace

bool decode_how(const Subframe& sf, int* tow_count, int* subframe_id) {
  std::array<uint32_t, 10> d{};
  if (!decode_all(sf, &d)) return false;
  *tow_count = static_cast<int>(d[1] >> 7);
  *subframe_id = static_cast<int>((d[1] >> 2) & 7);
  return true;
}

bool decode_ephemeris(const Subframe& sf1, const Subframe& sf2, const Subframe& sf3,
                      DecodedEphemeris* e) {
  std::array<uint32_t, 10> d1{}, d2{}, d3{};
  if (!decode_all(sf1, &d1) || !decode_all(sf2, &d2) || !decode_all(sf3, &d3)) return false;
  constexpr double pi = kGpsPi;
  {
    Unpacker u(d1);
    e->week_mod1024 = static_cast<int>(u.u(10));
    u.skip(2);
    e->ura = static_cast<int>(u.u(4));
    e->health = static_cast<int>(u.u(6));
    const int iodc_msb = static_cast<int>(u.u(2));
    u.skip(1 + 23 + 24 + 24 + 16);
    e->tgd = u.s(8) * P2(-31);
    e->iodc = (iodc_msb << 8) | static_cast<int>(u.u(8));
    e->toc = u.u(16) * P2(4);
    e->af2 = u.s(8) * P2(-55);
    e->af1 = u.s(16) * P2(-43);
    e->af0 = u.s(22) * P2(-31);
  }
  {
    Unpacker u(d2);
    e->iode2 = static_cast<int>(u.u(8));
    e->crs = u.s(16) * P2(-5);
    e->delta_n = u.s(16) * P2(-43) * pi;
    e->m0 = u.s(32) * P2(-31) * pi;
    e->cuc = u.s(16) * P2(-29);
    e->ecc = u.u(32) * P2(-33);
    e->cus = u.s(16) * P2(-29);
    e->sqrt_a = u.u(32) * P2(-19);
    e->toe = u.u(16) * P2(4);
  }
  {
    Unpacker u(d3);
    e->cic = u.s(16) * P2(-29);
    e->omega0 = u.s(32) * P2(-31) * pi;
    e->cis = u.s(16) * P2(-29);
    e->i0 = u.s(32) * P2(-31) * pi;
    e->crc = u.s(16) * P2(-5);
    e->omega = u.s(32) * P2(-31) * pi;
    e->omega_dot = u.s(24) * P2(-43) * pi;
    e->iode3 = static_cast<int>(u.u(8));
    e->idot = u.s(14) * P2(-43) * pi;
  }
  return true;
}

}  // namespace homesim
