// A made-up cyclist riding past a parked car, and what the car's sensors report.
#pragma once

#include <cmath>
#include <cstdint>
#include <string>

#include "track/tracker.hpp"

namespace track {

/// Small and the same on every machine and in the browser: mulberry32, then Box-Muller.
class Dice {
 public:
  explicit Dice(std::uint32_t seed) : state_(seed) {}

  double share() {
    state_ += 0x6D2B79F5u;
    std::uint32_t t = state_;
    t = (t ^ (t >> 15)) * (t | 1u);
    t ^= t + (t ^ (t >> 7)) * (t | 61u);
    return (t ^ (t >> 14)) / 4294967296.0;
  }
  double between(double a, double b) { return a + (b - a) * share(); }
  double bell() {
    const double size = std::sqrt(-2 * std::log(1 - share()));
    return size * std::cos(kTurn * share());
  }

 private:
  std::uint32_t state_;
};

struct Reading {
  bool radar;
  double a, b, c;  // x, y, 0 from lidar; range, angle, closing speed from radar
};

/// The ride. Speed is steady and the turn rate depends on the kind of ride.
class Ride {
 public:
  static constexpr double kStep = 0.05;  // s. Lidar and radar take turns
  static constexpr int kSteps = 400;     // 20 s

  Ride(const std::string& kind, std::uint32_t seed) : kind_(kind), dice_(seed * 7919u + 17u) {
    const double way = dice_.between(0, kTurn), side = dice_.share() < 0.5 ? -1 : 1;
    speed_ = dice_.between(4, 7);
    const double pass = side * (kind == "close" ? dice_.between(0, 0.5) : dice_.between(3, 8));
    phase_ = dice_.between(0, kTurn);
    bend_ = side;
    heading_ = way;
    x_ = -std::cos(way) * speed_ * 10 - std::sin(way) * pass;
    y_ = -std::sin(way) * speed_ * 10 + std::cos(way) * pass;
    vx_ = speed_ * std::cos(way);
    vy_ = speed_ * std::sin(way);
  }

  void step(int n) {
    if (kind_ == "model") {  // exactly the motion the filter assumes
      const double ax = 2.0 * dice_.bell(), ay = 2.0 * dice_.bell();
      x_ += vx_ * kStep + ax * kStep * kStep / 2;
      y_ += vy_ * kStep + ay * kStep * kStep / 2;
      vx_ += ax * kStep;
      vy_ += ay * kStep;
      return;
    }
    const double t = n * kStep;
    double rate = 0;
    if (kind_ == "ride") rate = 0.12 * std::sin(0.8 * t + phase_);
    if (kind_ == "turn" && t >= 10 && t < 10.5) rate = bend_ * kTurn / 2;  // 90° in half a second
    const double turned = rate * kStep, chord = speed_ * kStep * (turned == 0 ? 1 : std::sin(turned / 2) / (turned / 2));
    x_ += chord * std::cos(heading_ + turned / 2);
    y_ += chord * std::sin(heading_ + turned / 2);
    heading_ += turned;
    vx_ = speed_ * std::cos(heading_);
    vy_ = speed_ * std::sin(heading_);
  }

  Reading read(bool radar, const Settings& s) {
    if (!radar) {
      const double ex = s.lidar * dice_.bell(), ey = s.lidar * dice_.bell();
      return {false, x_ + ex, y_ + ey, 0};
    }
    const double r = std::hypot(x_, y_);
    const double er = s.radar_range * dice_.bell(), ea = s.radar_angle * dice_.bell(), es = s.radar_speed * dice_.bell();
    return {true, r + er, wrap(std::atan2(y_, x_) + ea), (x_ * vx_ + y_ * vy_) / r + es};
  }

  double x() const { return x_; }
  double y() const { return y_; }
  double vx() const { return vx_; }
  double vy() const { return vy_; }

 private:
  std::string kind_;
  Dice dice_;
  double x_, y_, vx_, vy_, heading_, speed_, phase_, bend_;
};

/// Feeds one reading to the tracker, starting it if this is the first.
inline void feed(Tracker& t, const Reading& z, double dt) {
  if (!t.started) {
    if (z.radar) {
      t.start(z.a * std::cos(z.b), z.a * std::sin(z.b), std::hypot(t.with.radar_range, z.a * t.with.radar_angle));
    } else {
      t.start(z.a, z.b, t.with.lidar);
    }
    return;
  }
  t.predict(dt);
  if (z.radar) {
    t.radar(z.a, z.b, z.c);
  } else {
    t.lidar(z.a, z.b);
  }
}

}  // namespace track
