#include <cmath>
#include <gtest/gtest.h>

#include "rs/common/geo.hpp"

namespace rs::geo {

TEST(Geo, EnuRoundTrip) {
  const LatLon o{-35.363262, 149.165237};
  for (double e : {-300.0, 0.0, 250.0}) {
    for (double n : {-200.0, 10.0, 300.0}) {
      const LatLon p = from_enu(o, {e, n, 0});
      const Enu back = to_enu(o, p);
      EXPECT_NEAR(back.e, e, 1e-6);
      EXPECT_NEAR(back.n, n, 1e-6);
      EXPECT_NEAR(distance_m(o, p), std::hypot(e, n), 0.05 + 1e-4 * std::hypot(e, n));
    }
  }
}

TEST(Geo, PolygonContainsAndBoundaryDistance) {
  const LatLon o{-35.0, 149.0};
  Polygon sq{{offset(o, -100, -100), offset(o, 100, -100), offset(o, 100, 100), offset(o, -100, 100)}};
  EXPECT_TRUE(contains(sq, o));
  EXPECT_FALSE(contains(sq, offset(o, 150, 0)));
  EXPECT_NEAR(distance_to_boundary_m(sq, offset(o, 90, 0)), 10.0, 0.01);
  EXPECT_NEAR(distance_to_boundary_m(sq, offset(o, 110, 0)), 10.0, 0.01);
}

TEST(Polygon, SimpleMeansNoCrossingEdgesOrRepeatedCorners) {
  EXPECT_TRUE(is_simple({{{0, 0}, {0, 0.01}, {0.01, 0.01}, {0.01, 0}}}));
  EXPECT_TRUE(is_simple({{{0, 0}, {0, 0.01}, {0.002, 0.005}, {0.01, 0.005}}}));       // concave
  EXPECT_FALSE(is_simple({{{0, 0}, {0.01, 0.01}, {0, 0.01}, {0.01, 0}}}));            // bow tie
  EXPECT_FALSE(is_simple({{{0, 0}, {0, 0.01}, {0, 0.01}, {0.01, 0}}}));               // repeated corner
  EXPECT_FALSE(is_simple({{{0, 0}, {0, 0.01}, {0, 0.02}}}));                          // no area
}

}  // namespace rs::geo
