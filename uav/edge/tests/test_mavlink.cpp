// Unit tests for the direct MAVLink reader. Reference frames were generated
// with pymavlink (the MAVLink project's own implementation), so these check
// our CRC_EXTRA table, v2 zero-trimming and field offsets against it.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "../src/pipeline/mavlink_source.h"

using namespace mavlink_min;

static std::vector<uint8_t> Hex(const std::string& h) {
  std::vector<uint8_t> v;
  for (size_t i = 0; i + 1 < h.size(); i += 2) v.push_back(uint8_t(std::stoi(h.substr(i, 2), nullptr, 16)));
  return v;
}
template <typename T>
static T Rd(const Message& m, size_t off) {
  T v;
  std::memcpy(&v, &m.payload[off], sizeof(T));
  return v;
}
#define CHECK(c)                                                          \
  do {                                                                    \
    if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); return 1; } \
  } while (0)
static bool Near(double a, double b, double e = 1e-5) { return std::fabs(a - b) < e; }

int main() {
  const char* HB = "fd090000000101000000000000000203510403e71e";
  const char* ATTQ = "fd2000000001011f000040e201005e836c3f000000000000000014efc33ecdcccc3dcdcc4c3e9a99993e6553";
  const char* LPN = "fd1c000000010120000040e20100000020410000a0410000f0c10000803f00000040000040c0aa71";
  const char* GPI = "fd1c000000010121000040e2010080030c1100c9032e90d00300307500006400c800d4fe94112120";
  const char* GPS = "fd1e000000010118000000ca5b070000000080030c1100c9032e90d003007800c80000000000030998f3";
  const char* CMD = "fd2000000001014c00000000f84100409c460000000000000000000000000000000000000000ff010101a7ee";

  std::vector<Message> got;
  Parser p([&](const Message& m) { got.push_back(m); });

  // Frames fed as one blob, split mid-frame, and with garbage in between.
  std::vector<uint8_t> blob;
  for (const char* h : {HB, ATTQ, LPN, GPI, GPS}) {
    auto f = Hex(h);
    blob.insert(blob.end(), {0x00, 0xFD, 0x55});  // junk incl. a false magic byte
    blob.insert(blob.end(), f.begin(), f.end());
  }
  size_t half = blob.size() / 2;
  p.Feed(blob.data(), half);
  p.Feed(blob.data() + half, blob.size() - half);
  CHECK(got.size() == 5);
  CHECK(got[0].msgid == 0 && got[0].payload[4] == 2 && got[0].payload[5] == 3);  // quadrotor, ArduPilot

  // ATTITUDE_QUATERNION: v2 trimmed it to 32 bytes; must zero-extend to 48.
  CHECK(got[1].msgid == 31 && got[1].payload.size() == 48);
  CHECK(Rd<uint32_t>(got[1], 0) == 123456);
  CHECK(Near(Rd<float>(got[1], 4), 0.9238795) && Near(Rd<float>(got[1], 16), 0.3826834));
  CHECK(got[2].msgid == 32 && Near(Rd<float>(got[2], 4), 10) && Near(Rd<float>(got[2], 12), -30) &&
        Near(Rd<float>(got[2], 24), -3));
  CHECK(got[3].msgid == 33 && Rd<int32_t>(got[3], 4) == 286000000 && Rd<int32_t>(got[3], 16) == 30000);
  CHECK(got[4].msgid == 24 && got[4].payload[28] == 3 && got[4].payload[29] == 9);

  // Corrupted frame is rejected, and the next good one still parses.
  got.clear();
  auto bad = Hex(LPN);
  bad[14] ^= 0x01;
  auto good = Hex(GPI);
  p.Feed(bad.data(), bad.size());
  p.Feed(good.data(), good.size());
  CHECK(got.size() == 1 && got[0].msgid == 33);
  CHECK(p.BadCrc() >= 1);

  // Outgoing COMMAND_LONG(SET_MESSAGE_INTERVAL 31 @ 20000us), seq 0, from sys 1 comp 1 -> sys 1 comp 1,
  // must be byte-identical to pymavlink's frame (generated with src sys 1 / comp 1).
  float prm[7] = {31, 20000, 0, 0, 0, 0, 0};
  auto cmd = BuildCommandLong(1, 1, 0, 1, 1, 511, prm);
  CHECK(cmd == Hex(CMD));

  // Attitude convention. Heading north, level (FRD==NED, q=identity) is ENU yaw 90 deg.
  Quat q = NedFrdToEnuFlu({1, 0, 0, 0});
  CHECK(Near(q.w, std::sqrt(0.5)) && Near(q.z, std::sqrt(0.5)) && Near(q.x, 0) && Near(q.y, 0));
  // Heading east (NED yaw +90 deg) is ENU yaw 0: identity.
  q = NedFrdToEnuFlu({std::sqrt(0.5), 0, 0, std::sqrt(0.5)});
  CHECK(Near(q.w, 1) && Near(q.x, 0) && Near(q.y, 0) && Near(q.z, 0));
  // Rolling right (FRD roll +30 deg) while heading north: FLU roll is also +30 about the forward axis,
  // which in ENU for a north-facing body is the +y axis.
  double c = std::cos(0.2617994), s = std::sin(0.2617994);  // half of 30 deg
  q = NedFrdToEnuFlu({c, s, 0, 0});
  // Expected: yaw90 then roll(-30 about the FLU x)  -> just verify rotation of the body x axis stays north
  // and the body y (left) axis tips up/down consistently: right-wing-down means left-wing up -> +z for y_body.
  auto rot = [&](double x, double y, double z) {  // rotate vector by q
    Quat v{0, x, y, z}, qc{q.w, -q.x, -q.y, -q.z};
    auto mul = [](const Quat& a, const Quat& b) {
      return Quat{a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z, a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                  a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x, a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
    };
    return mul(mul(q, v), qc);
  };
  auto fwd = rot(1, 0, 0), left = rot(0, 1, 0), up = rot(0, 0, 1);
  CHECK(Near(fwd.x, 0, 1e-6) && Near(fwd.y, 1, 1e-6) && Near(fwd.z, 0, 1e-6));  // nose points north (+y ENU)
  CHECK(left.z > 0.4);                                                           // right wing down => left side up
  CHECK(up.z > 0.8);                                                             // still mostly upright

  // Boot clock map: constant 5 ms link delay + jitter; the minimum wins, and a late burst does not shift it.
  BootClockMap cm;
  int64_t base = 1'000'000'000'000LL;
  for (int i = 0; i < 500; ++i) {
    uint32_t boot = 10000 + i * 20;
    int64_t jitter = (i % 7 == 0) ? 0 : (i % 5) * 1'000'000;  // 0..4 ms extra
    cm.Observe(boot, base + int64_t(boot) * 1'000'000 + 5'000'000 + jitter);
  }
  CHECK(Near(double(cm.ToHost(20000) - (base + 20000LL * 1'000'000)) / 1e6, 5.0, 1e-9));

  std::printf("all mavlink tests passed\n");
  return 0;
}
