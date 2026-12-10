#include "rs/common/geo.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace rs::geo {
namespace {
constexpr double kDeg = std::numbers::pi / 180.0;
}

Enu to_enu(const LatLon& origin, const LatLon& p, double up) {
  const double n = (p.lat_deg - origin.lat_deg) * kDeg * kEarthRadiusM;
  const double e = (p.lon_deg - origin.lon_deg) * kDeg * kEarthRadiusM * std::cos(origin.lat_deg * kDeg);
  return {e, n, up};
}

LatLon from_enu(const LatLon& origin, const Enu& p) {
  return {origin.lat_deg + p.n / kEarthRadiusM / kDeg,
          origin.lon_deg + p.e / (kEarthRadiusM * std::cos(origin.lat_deg * kDeg)) / kDeg};
}

double distance_m(const LatLon& a, const LatLon& b) {
  const double dlat = (b.lat_deg - a.lat_deg) * kDeg;
  const double dlon = (b.lon_deg - a.lon_deg) * kDeg;
  const double h = std::sin(dlat / 2) * std::sin(dlat / 2) +
                   std::cos(a.lat_deg * kDeg) * std::cos(b.lat_deg * kDeg) * std::sin(dlon / 2) * std::sin(dlon / 2);
  return 2 * kEarthRadiusM * std::asin(std::min(1.0, std::sqrt(h)));
}

LatLon offset(const LatLon& p, double east_m, double north_m) { return from_enu(p, {east_m, north_m, 0}); }

bool contains(const Polygon& poly, const LatLon& p) {
  if (poly.empty()) return false;
  const LatLon o = poly.vertices.front();
  const Enu q = to_enu(o, p);
  bool inside = false;
  const size_t n = poly.vertices.size();
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    const Enu a = to_enu(o, poly.vertices[i]);
    const Enu b = to_enu(o, poly.vertices[j]);
    if (((a.n > q.n) != (b.n > q.n)) && (q.e < (b.e - a.e) * (q.n - a.n) / (b.n - a.n) + a.e)) inside = !inside;
  }
  return inside;
}

double distance_to_boundary_m(const Polygon& poly, const LatLon& p) {
  if (poly.empty()) return std::numeric_limits<double>::infinity();
  const LatLon o = poly.vertices.front();
  const Enu q = to_enu(o, p);
  double best = std::numeric_limits<double>::infinity();
  const size_t n = poly.vertices.size();
  for (size_t i = 0; i < n; ++i) {
    const Enu a = to_enu(o, poly.vertices[i]);
    const Enu b = to_enu(o, poly.vertices[(i + 1) % n]);
    const double dx = b.e - a.e;
    const double dy = b.n - a.n;
    const double len2 = dx * dx + dy * dy;
    double t = len2 > 0 ? ((q.e - a.e) * dx + (q.n - a.n) * dy) / len2 : 0.0;
    t = std::clamp(t, 0.0, 1.0);
    const double ex = a.e + t * dx - q.e;
    const double ey = a.n + t * dy - q.n;
    best = std::min(best, std::hypot(ex, ey));
  }
  return best;
}

}  // namespace rs::geo
