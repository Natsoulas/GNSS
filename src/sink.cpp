#include "homesim/sink.hpp"

#include <cmath>

namespace homesim {

bool parse_sample_format(const std::string& s, SampleFormat* out) {
  if (s == "sc8") *out = SampleFormat::kSc8;
  else if (s == "sc16") *out = SampleFormat::kSc16;
  else if (s == "fc32") *out = SampleFormat::kFc32;
  else return false;
  return true;
}

void quantize_sc8(const float* iq, size_t n, float scale, int8_t* out, uint64_t* clipped) {
  for (size_t i = 0; i < 2 * n; ++i) {
    float v = std::nearbyint(iq[i] * scale);
    if (v > 127.f) { v = 127.f; ++*clipped; }
    if (v < -127.f) { v = -127.f; ++*clipped; }
    out[i] = static_cast<int8_t>(v);
  }
}

void quantize_sc16(const float* iq, size_t n, float scale, int16_t limit, int16_t* out,
                   uint64_t* clipped) {
  const float lim = static_cast<float>(limit);
  for (size_t i = 0; i < 2 * n; ++i) {
    float v = std::nearbyint(iq[i] * scale);
    if (v > lim) { v = lim; ++*clipped; }
    if (v < -lim) { v = -lim; ++*clipped; }
    out[i] = static_cast<int16_t>(v);
  }
}

FileSink::FileSink(const std::string& path, SampleFormat fmt, float scale)
    : path_(path), fmt_(fmt), scale_(scale) {
  if (path == "-") {
    fp_ = stdout;
  } else {
    fp_ = std::fopen(path.c_str(), "wb");
    owns_ = true;
  }
}

FileSink::~FileSink() { finish(); }

void FileSink::finish() {
  if (fp_ && owns_) std::fclose(fp_);
  else if (fp_) std::fflush(fp_);
  fp_ = nullptr;
}

bool FileSink::write(const float* iq, size_t n) {
  if (!fp_) return false;
  size_t w = 0;
  switch (fmt_) {
    case SampleFormat::kFc32:
      if (scale_ == 1.0f) {
        w = std::fwrite(iq, sizeof(float), 2 * n, fp_);
      } else {
        std::vector<float> tmp(iq, iq + 2 * n);
        for (auto& v : tmp) v *= scale_;
        w = std::fwrite(tmp.data(), sizeof(float), 2 * n, fp_);
      }
      break;
    case SampleFormat::kSc8:
      b8_.resize(2 * n);
      quantize_sc8(iq, n, scale_, b8_.data(), &clipped_);
      w = std::fwrite(b8_.data(), 1, 2 * n, fp_);
      break;
    case SampleFormat::kSc16:
      b16_.resize(2 * n);
      quantize_sc16(iq, n, scale_, 32767, b16_.data(), &clipped_);
      w = std::fwrite(b16_.data(), sizeof(int16_t), 2 * n, fp_);
      break;
  }
  return w == 2 * n;
}

std::string FileSink::describe() const {
  const char* f = fmt_ == SampleFormat::kSc8 ? "sc8" : fmt_ == SampleFormat::kSc16 ? "sc16" : "fc32";
  return (path_ == "-" ? std::string("stdout") : path_) + " (" + f + ")";
}

}  // namespace homesim
