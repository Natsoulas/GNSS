#pragma once

#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

namespace homesim {

// Destination for complex baseband samples (interleaved I,Q floats in "simulator units").
class SampleSink {
 public:
  virtual ~SampleSink() = default;
  // Writes n complex samples. Returns false on a fatal error.
  virtual bool write(const float* iq, size_t n) = 0;
  // True if write() blocks at the hardware sample rate (no extra pacing needed).
  virtual bool paced() const { return false; }
  virtual void finish() {}
  // Number of I or Q values that hit the converter's limits.
  uint64_t clipped() const { return clipped_; }
  virtual std::string describe() const = 0;

 protected:
  uint64_t clipped_ = 0;
};

enum class SampleFormat { kSc8, kSc16, kFc32 };
bool parse_sample_format(const std::string& s, SampleFormat* out);

// Quantizes `iq` (2n values) to integers: round(v * scale), clamped to +/-limit.
void quantize_sc8(const float* iq, size_t n, float scale, int8_t* out, uint64_t* clipped);
void quantize_sc16(const float* iq, size_t n, float scale, int16_t limit, int16_t* out,
                   uint64_t* clipped);

// Writes to a file, or to stdout when path is "-".
class FileSink : public SampleSink {
 public:
  FileSink(const std::string& path, SampleFormat fmt, float scale);
  ~FileSink() override;
  bool ok() const { return fp_ != nullptr; }
  bool write(const float* iq, size_t n) override;
  void finish() override;
  std::string describe() const override;

 private:
  std::string path_;
  SampleFormat fmt_;
  float scale_;
  FILE* fp_ = nullptr;
  bool owns_ = false;
  std::vector<int8_t> b8_;
  std::vector<int16_t> b16_;
};

// ADALM-Pluto transmitter over libiio. Only available when built with HOMESIM_WITH_IIO.
struct PlutoConfig {
  std::string uri = "ip:192.168.2.1";
  double lo_hz = 1575.42e6;
  double sample_rate = 2.6e6;
  double rf_bandwidth = 2.0e6;
  double attenuation_db = 89.75;  // TX attenuation, 0..89.75 dB (89.75 = minimum power)
  long long xo_correction_hz = 0; // 0 = leave the Pluto's setting unchanged
  size_t buffer_samples = 1 << 16;
  float scale = 1.0f;             // simulator units -> DAC counts (12-bit, +/-2047)
};

bool pluto_supported();
std::unique_ptr<SampleSink> make_pluto_sink(const PlutoConfig& cfg, std::string* error);

}  // namespace homesim
