// Runs every case in the README 200 times and prints one line per run:
//   case seed typical-error largest-error share-inside settled
// Errors are distances in metres, counted from 2 s after the first reading. "Inside" is the
// share of moments when the truth lies in the region the filter is 95% sure of. "Settled" is
// the moment, in seconds, after which the error stays below half a metre for the first 5 s.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "track/scene.hpp"

using track::Ride;
using track::Settings;
using track::Tracker;

struct Case {
  const char* name;
  const char* ride;
  bool lidar = true, radar = true, wrap = true, sure_and_wrong = false;
  double angle_error = 0.026, nearest = 0.5;
};

int main() {
  const Case cases[] = {
      {"both", "ride"},
      {"lidar", "ride", true, false},
      {"radar", "ride", false, true},
      {"radar 5", "ride", false, true, true, false, 0.0873},
      {"radar 10", "ride", false, true, true, false, 0.1745},
      {"radar 20", "ride", false, true, true, false, 0.3491},
      {"no wrap", "ride", true, true, false},
      {"close", "close"},
      {"close lidar", "close", true, false},
      {"close radar", "close", false, true},
      {"close radar unguarded", "close", false, true, true, false, 0.026, 1e-6},
      {"turn", "turn"},
      {"wrong", "ride", true, true, true, true},
  };
  for (const auto& c : cases) {
    for (std::uint32_t seed = 0; seed < 200; ++seed) {
      Tracker t;
      t.with.wrap_angles = c.wrap;
      t.with.radar_angle = c.angle_error;
      t.with.nearest = c.nearest;
      Ride ride(c.ride, seed);
      double sum = 0, largest = 0, settled = 0;
      int count = 0, inside = 0;
      for (int n = 0; n < Ride::kSteps; ++n) {
        if (n) ride.step(n);
        const bool radar = c.lidar && c.radar ? n % 2 == 1 : c.radar;
        if (c.lidar != c.radar && n % 2 != 0) continue;  // one sensor alone still reads ten times a second
        track::feed(t, ride.read(radar, t.with), Ride::kStep * (c.lidar && c.radar ? 1 : 2));
        if (n == 0 && c.sure_and_wrong) {  // certain that it rides backwards
          t.mean[2][0] = -ride.vx();
          t.mean[3][0] = -ride.vy();
          t.spread[2][2] = t.spread[3][3] = 0.01;
        }
        const double ex = ride.x() - t.mean[0][0], ey = ride.y() - t.mean[1][0], off = std::hypot(ex, ey);
        if (off > 0.5 && n < 100) settled = (n + 1) * Ride::kStep;
        if (n * Ride::kStep < 2) continue;
        track::Matrix<2, 2> p{{{{t.spread[0][0], t.spread[0][1]}, {t.spread[1][0], t.spread[1][1]}}}};
        track::Matrix<2, 1> e{{{{ex}, {ey}}}};
        inside += (e.flipped() * track::solve(p, e))[0][0] < 5.991464547107979;
        sum += off * off;
        largest = std::max(largest, off);
        ++count;
      }
      std::printf("%s\t%u\t%.6g\t%.6g\t%.4f\t%.2f\n", c.name, seed, std::sqrt(sum / count), largest, double(inside) / count, settled);
    }
  }
}
