#pragma once

#include <string>

namespace homesim {

// GPS system time as (continuous week number, seconds of week).
// Weeks are counted from 1980-01-06 without the 1024-week rollover.
struct GpsTime {
  int week = 0;
  double sow = 0.0;

  // Returns a normalized copy with 0 <= sow < 604800.
  GpsTime normalized() const;
  GpsTime operator+(double seconds) const;
  // Difference in seconds (this - other).
  double operator-(const GpsTime& other) const;

  std::string to_string() const;
};

// Calendar date/time interpreted directly as GPS time (no leap-second handling).
GpsTime gps_time_from_calendar(int year, int month, int day, int hour, int minute,
                               double second);

// Parses "YYYY/MM/DD,hh:mm:ss" (or with a space or 'T' as separator).
bool parse_gps_time(const std::string& text, GpsTime* out);

// Wraps a time difference into [-302400, 302400) as IS-GPS-200 requires for tk.
double wrap_half_week(double dt);

}  // namespace homesim
