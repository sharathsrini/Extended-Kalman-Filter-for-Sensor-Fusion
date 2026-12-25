// Prints one ride, reading by reading, so that other programs can check the filter.
//   replay KIND SEED [no-wrap] [angle-error]
// Columns: radar? a b c | true x y vx vy | mean (4) | covariance (16)
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "track/scene.hpp"

int main(int argc, char** argv) {
  if (argc < 3) return 1;
  track::Tracker t;
  for (int i = 3; i < argc; ++i) {
    if (!std::strcmp(argv[i], "no-wrap")) t.with.wrap_angles = false;
    else t.with.radar_angle = std::atof(argv[i]);
  }
  track::Ride ride(argv[1], static_cast<std::uint32_t>(std::atoi(argv[2])));
  for (int n = 0; n < track::Ride::kSteps; ++n) {
    if (n) ride.step(n);
    const auto z = ride.read(n % 2 == 1, t.with);
    track::feed(t, z, track::Ride::kStep);
    std::printf("%d %.17g %.17g %.17g %.17g %.17g %.17g %.17g", z.radar, z.a, z.b, z.c, ride.x(), ride.y(), ride.vx(), ride.vy());
    for (int i = 0; i < 4; ++i) std::printf(" %.17g", t.mean[i][0]);
    for (int i = 0; i < 16; ++i) std::printf(" %.17g", t.spread[i / 4][i % 4]);
    std::printf("\n");
  }
}
