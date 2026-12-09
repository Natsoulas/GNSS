#include "homesim/gps_time.hpp"

#include <cmath>
#include <cstdio>

#include "homesim/constants.hpp"

namespace homesim {

namespace {

// Days from 1970-01-01 to the given civil date (proleptic Gregorian).
long long days_from_civil(int y, int m, int d) {
  y -= m <= 2 ? 1 : 0;
  const long long era = (y >= 0 ? y : y - 399) / 400;
  const unsigned yoe = static_cast<unsigned>(y - era * 400);
  const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + static_cast<long long>(doe) - 719468;
}

}  // namespace

GpsTime GpsTime::normalized() const {
  GpsTime t = *this;
  const double weeks = std::floor(t.sow / kSecondsPerWeek);
  t.week += static_cast<int>(weeks);
  t.sow -= weeks * kSecondsPerWeek;
  return t;
}

GpsTime GpsTime::operator+(double seconds) const {
  GpsTime t = *this;
  t.sow += seconds;
  return t.normalized();
}

double GpsTime::operator-(const GpsTime& other) const {
  return (week - other.week) * kSecondsPerWeek + (sow - other.sow);
}

std::string GpsTime::to_string() const {
  char buf[64];
  std::snprintf(buf, sizeof(buf), "week %d sow %.3f", week, sow);
  return buf;
}

GpsTime gps_time_from_calendar(int year, int month, int day, int hour, int minute,
                               double second) {
  static const long long kGpsEpochDays = days_from_civil(1980, 1, 6);
  const long long days = days_from_civil(year, month, day) - kGpsEpochDays;
  GpsTime t;
  t.week = static_cast<int>(days / 7);
  t.sow = static_cast<double>(days % 7) * 86400.0 + hour * 3600.0 + minute * 60.0 + second;
  return t.normalized();
}

bool parse_gps_time(const std::string& text, GpsTime* out) {
  int y, mo, d, h, mi;
  double s;
  char sep;
  if (std::sscanf(text.c_str(), "%d/%d/%d%c%d:%d:%lf", &y, &mo, &d, &sep, &h, &mi, &s) != 7) {
    return false;
  }
  if (mo < 1 || mo > 12 || d < 1 || d > 31 || h < 0 || h > 23 || mi < 0 || mi > 59 || s < 0 ||
      s >= 61) {
    return false;
  }
  *out = gps_time_from_calendar(y, mo, d, h, mi, s);
  return true;
}

double wrap_half_week(double dt) {
  if (dt > kHalfWeek) dt -= kSecondsPerWeek;
  if (dt < -kHalfWeek) dt += kSecondsPerWeek;
  return dt;
}

}  // namespace homesim
