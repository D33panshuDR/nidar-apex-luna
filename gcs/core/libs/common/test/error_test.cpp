#include <gtest/gtest.h>

#include "rs/common/error.hpp"

namespace rs {

Result<int> half(int x) {
  if (x % 2 != 0) return fail(ErrorCode::kInvalidArgument, "odd");
  return x / 2;
}

TEST(Error, ResultCarriesValueOrError) {
  ASSERT_TRUE(half(4).has_value());
  EXPECT_EQ(*half(4), 2);
  auto r = half(3);
  ASSERT_FALSE(r.has_value());
  EXPECT_EQ(r.error().code, ErrorCode::kInvalidArgument);
}

TEST(Error, DescribeIncludesContextAndCause) {
  Error e = make_error(ErrorCode::kTimeout, "no ack").with("vehicle", "D1").caused_by(make_error(ErrorCode::kLinkDown, "ip down"));
  const std::string d = e.describe();
  EXPECT_NE(d.find("TIMEOUT: no ack"), std::string::npos);
  EXPECT_NE(d.find("vehicle=D1"), std::string::npos);
  EXPECT_NE(d.find("LINK_DOWN: ip down"), std::string::npos);
  EXPECT_NE(d.find("error_test.cpp"), std::string::npos);
}

}  // namespace rs
