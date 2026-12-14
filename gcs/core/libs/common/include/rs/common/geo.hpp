#pragma once
// WGS-84 <-> local ENU around a mission origin. Local tangent-plane approximation: error < 1 cm per km
// within the 10 ha mission area.

#include <vector>

namespace rs::geo {

struct LatLon {
  double lat_deg{0};
  double lon_deg{0};
};

struct Enu {
  double e{0};
  double n{0};
  double u{0};
};

inline constexpr double kEarthRadiusM = 6378137.0;

Enu to_enu(const LatLon& origin, const LatLon& p, double up = 0.0);
LatLon from_enu(const LatLon& origin, const Enu& p);
// Great-circle distance (haversine), metres.
double distance_m(const LatLon& a, const LatLon& b);
LatLon offset(const LatLon& p, double east_m, double north_m);

// Simple polygon in a local ENU frame.
struct Polygon {
  std::vector<LatLon> vertices;
  bool empty() const { return vertices.size() < 3; }
};
bool contains(const Polygon& poly, const LatLon& p);
// Distance from p to the nearest polygon edge, metres (always >= 0).
double distance_to_boundary_m(const Polygon& poly, const LatLon& p);
// No two edges cross or touch, apart from neighbours at their shared corner.
bool is_simple(const Polygon& poly);

}  // namespace rs::geo
