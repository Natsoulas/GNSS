#pragma once

#include <array>
#include <cstdint>

namespace homesim {

// GPS L1 C/A Gold code for one PRN, as chip values 0/1 (IS-GPS-200 Table 3-Ia).
using CaCode = std::array<uint8_t, 1023>;

// Generates the 1023-chip C/A code for PRN 1..32. Returns false for an invalid PRN.
bool generate_ca_code(int prn, CaCode* out);

}  // namespace homesim
