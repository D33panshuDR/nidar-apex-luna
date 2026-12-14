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

bool is_simple(const Polygon& poly) {
  if (poly.empty()) return false;
  const size_t n = poly.vertices.size();
  std::vector<Enu> v;
  for (const auto& p : poly.vertices) v.push_back(to_enu(poly.vertices.front(), p));
  const auto cross = [](const Enu& a, const Enu& b, const Enu& c) {
    return (b.e - a.e) * (c.n - a.n) - (b.n - a.n) * (c.e - a.e);
  };
  const auto on_segment = [](const Enu& a, const Enu& b, const Enu& p) {
    return std::min(a.e, b.e) <= p.e && p.e <= std::max(a.e, b.e) && std::min(a.n, b.n) <= p.n && p.n <= std::max(a.n, b.n);
  };
  const auto touch = [&](const Enu& a, const Enu& b, const Enu& c, const Enu& d) {
    const double d1 = cross(a, b, c), d2 = cross(a, b, d), d3 = cross(c, d, a), d4 = cross(c, d, b);
    if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0))) return true;
    return (d1 == 0 && on_segment(a, b, c)) || (d2 == 0 && on_segment(a, b, d)) || (d3 == 0 && on_segment(c, d, a)) ||
           (d4 == 0 && on_segment(c, d, b));
  };
  for (size_t i = 0; i < n; ++i) {
    const Enu &a = v[i], &b = v[(i + 1) % n], &c = v[(i + 2) % n];
    if (std::hypot(b.e - a.e, b.n - a.n) < 0.01) return false;  // repeated corner
    // Neighbouring edges share b; they overlap only when the second folds straight back.
    if (cross(a, b, c) == 0 && (b.e - a.e) * (c.e - b.e) + (b.n - a.n) * (c.n - b.n) < 0) return false;
    for (size_t j = i + 2; j < n; ++j) {
      if (i == 0 && j == n - 1) continue;  // neighbours through the closing edge
      if (touch(a, b, v[j], v[(j + 1) % n])) return false;
    }
  }
  return true;
}

}  // namespace rs::geo
