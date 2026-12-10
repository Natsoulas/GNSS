// ADALM-Pluto TX sink. Compiled with libiio when HOMESIM_WITH_IIO is defined, otherwise a stub.

#include "homesim/sink.hpp"

#ifdef HOMESIM_WITH_IIO
#include <iio.h>

#include <algorithm>

#include <cstring>
#endif

namespace homesim {

#ifndef HOMESIM_WITH_IIO

bool pluto_supported() { return false; }

std::unique_ptr<SampleSink> make_pluto_sink(const PlutoConfig&, std::string* error) {
  if (error) *error = "this build has no ADALM-Pluto support (rebuild with libiio installed)";
  return nullptr;
}

#else

namespace {

class PlutoSink : public SampleSink {
 public:
  explicit PlutoSink(const PlutoConfig& cfg) : cfg_(cfg) {}

  ~PlutoSink() override { finish(); }

  bool open(std::string* error) {
    auto fail = [&](const std::string& msg) {
      if (error) *error = msg;
      return false;
    };
    ctx_ = iio_create_context_from_uri(cfg_.uri.c_str());
    if (!ctx_) return fail("cannot open Pluto at " + cfg_.uri);
    iio_device* phy = iio_context_find_device(ctx_, "ad9361-phy");
    dev_ = iio_context_find_device(ctx_, "cf-ad9361-dds-core-lpc");
    if (!phy || !dev_) return fail("Pluto devices not found (is this an ADALM-Pluto?)");

    if (cfg_.xo_correction_hz != 0 &&
        iio_device_attr_write_longlong(phy, "xo_correction", cfg_.xo_correction_hz) < 0)
      return fail("cannot set xo_correction");

    iio_channel* lo = iio_device_find_channel(phy, "altvoltage1", true);  // TX LO
    iio_channel* txc = iio_device_find_channel(phy, "voltage0", true);
    if (!lo || !txc) return fail("Pluto TX channels not found");
    // Set the attenuation first so nothing strong goes out while reconfiguring.
    if (iio_channel_attr_write_double(txc, "hardwaregain", -cfg_.attenuation_db) < 0)
      return fail("cannot set TX attenuation");
    if (iio_channel_attr_write_longlong(txc, "sampling_frequency",
                                        static_cast<long long>(cfg_.sample_rate)) < 0)
      return fail("cannot set sample rate (Pluto needs >= 2.084 Msps without custom FIR)");
    if (iio_channel_attr_write_longlong(txc, "rf_bandwidth",
                                        static_cast<long long>(cfg_.rf_bandwidth)) < 0)
      return fail("cannot set RF bandwidth");
    if (iio_channel_attr_write_longlong(lo, "frequency", static_cast<long long>(cfg_.lo_hz)) < 0)
      return fail("cannot set TX LO frequency");

    ch_i_ = iio_device_find_channel(dev_, "voltage0", true);
    ch_q_ = iio_device_find_channel(dev_, "voltage1", true);
    if (!ch_i_ || !ch_q_) return fail("Pluto DMA channels not found");
    iio_channel_enable(ch_i_);
    iio_channel_enable(ch_q_);
    buf_ = iio_device_create_buffer(dev_, cfg_.buffer_samples, false);
    if (!buf_) return fail("cannot create TX buffer");
    return true;
  }

  bool write(const float* iq, size_t n) override {
    // Accumulate into the hardware buffer and push whenever it is full.
    size_t done = 0;
    while (done < n) {
      const size_t take = std::min(n - done, cfg_.buffer_samples - fill_);
      int16_t* p = static_cast<int16_t*>(iio_buffer_first(buf_, ch_i_)) + 2 * fill_;
      // 12-bit DAC, data left-aligned in 16 bits.
      quantize_sc16(iq + 2 * done, take, cfg_.scale, 2047, p, &clipped_);
      for (size_t i = 0; i < 2 * take; ++i) p[i] = static_cast<int16_t>(p[i] * 16);
      fill_ += take;
      done += take;
      if (fill_ == cfg_.buffer_samples) {
        if (iio_buffer_push(buf_) < 0) return false;
        fill_ = 0;
      }
    }
    return true;
  }

  bool paced() const override { return true; }

  void finish() override {
    if (buf_) {
      if (fill_ > 0) {
        int16_t* p = static_cast<int16_t*>(iio_buffer_first(buf_, ch_i_)) + 2 * fill_;
        std::memset(p, 0, (cfg_.buffer_samples - fill_) * 2 * sizeof(int16_t));
        iio_buffer_push(buf_);
        fill_ = 0;
      }
      iio_buffer_destroy(buf_);
      buf_ = nullptr;
    }
    if (ctx_) {
      // Leave the transmitter at maximum attenuation.
      if (iio_device* phy = iio_context_find_device(ctx_, "ad9361-phy")) {
        if (iio_channel* txc = iio_device_find_channel(phy, "voltage0", true))
          iio_channel_attr_write_double(txc, "hardwaregain", -89.75);
      }
      iio_context_destroy(ctx_);
      ctx_ = nullptr;
    }
  }

  std::string describe() const override {
    return "ADALM-Pluto " + cfg_.uri + ", TX attenuation " + std::to_string(cfg_.attenuation_db) + " dB";
  }

 private:
  PlutoConfig cfg_;
  iio_context* ctx_ = nullptr;
  iio_device* dev_ = nullptr;
  iio_channel* ch_i_ = nullptr;
  iio_channel* ch_q_ = nullptr;
  iio_buffer* buf_ = nullptr;
  size_t fill_ = 0;
};

}  // namespace

bool pluto_supported() { return true; }

std::unique_ptr<SampleSink> make_pluto_sink(const PlutoConfig& cfg, std::string* error) {
  auto sink = std::make_unique<PlutoSink>(cfg);
  if (!sink->open(error)) return nullptr;
  return sink;
}

#endif

}  // namespace homesim
