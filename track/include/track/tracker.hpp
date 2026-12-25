// Follows one moving target with lidar and radar. The sensors sit at (0, 0).
//
// The belief is a mean [x, y, vx, vy] and a 4×4 covariance. Between readings the target is
// assumed to keep its speed, give or take a random push.
//
// Lidar measures x and y, so its update is exact. Radar measures distance, angle and closing
// speed, which are curved functions of the belief. The filter replaces each curve by the
// straight line that touches it at the current guess. That is what "extended" means, and it
// is good only as far as the curve is nearly straight across the width of the belief.
#pragma once

#include <cmath>

#include "track/matrix.hpp"

namespace track {

constexpr double kTurn = 6.283185307179586;

/// The same angle, between -π and π.
inline double wrap(double angle) { return angle - kTurn * std::round(angle / kTurn); }

struct Settings {
  double push = 2.0;        // m/s², how hard the target may speed up or turn
  double lidar = 0.10;      // m, in x and in y
  double radar_range = 0.25;  // m
  double radar_angle = 0.026;  // rad, about 1.5°
  double radar_speed = 0.20;  // m/s
  double nearest = 0.5;     // m. Closer than this the radar slopes blow up, so radar is skipped
  bool wrap_angles = true;  // false shows what happens when you forget
};

struct Tracker {
  Settings with;
  Matrix<4, 1> mean{};
  Matrix<4, 4> spread{};
  bool started = false;

  /// Starts from a lidar or radar position, with the speed unknown.
  void start(double x, double y, double position_error, double speed_error = 10) {
    mean = {};
    mean[0][0] = x;
    mean[1][0] = y;
    spread = {};
    for (int i = 0; i < 2; ++i) spread[i][i] = position_error * position_error;
    for (int i = 2; i < 4; ++i) spread[i][i] = speed_error * speed_error;
    started = true;
  }

  void predict(double dt) {
    auto step = Matrix<4, 4>::identity();
    step[0][2] = step[1][3] = dt;
    // One steady push over the whole interval moves the target by p·dt²/2 and adds p·dt of speed.
    Matrix<4, 2> pushed;
    pushed[0][0] = pushed[1][1] = with.push * dt * dt / 2;
    pushed[2][0] = pushed[3][1] = with.push * dt;
    mean = step * mean;
    spread = step * spread * step.flipped() + pushed * pushed.flipped();
  }

  void lidar(double x, double y) {
    Matrix<2, 4> slope;
    slope[0][0] = slope[1][1] = 1;
    Matrix<2, 1> surprise{{{{x - mean[0][0]}, {y - mean[1][0]}}}};
    correct(slope, surprise, {with.lidar, with.lidar});
  }

  /// Returns false, and changes nothing, when the target is believed to be too close.
  bool radar(double range, double angle, double speed) {
    const double x = mean[0][0], y = mean[1][0], vx = mean[2][0], vy = mean[3][0];
    const double r = std::hypot(x, y);
    if (r < with.nearest) return false;
    const double ux = x / r, uy = y / r;          // points at the target
    const double closing = ux * vx + uy * vy;     // speed along that line
    const double across = ux * vy - uy * vx;      // speed square to it

    Matrix<3, 4> slope;
    slope[0] = {ux, uy, 0, 0};
    slope[1] = {-uy / r, ux / r, 0, 0};
    // Moving sideways turns the line of sight, so some of `across` starts to count as closing.
    slope[2] = {-uy * across / r, ux * across / r, ux, uy};

    double turn = angle - std::atan2(y, x);
    if (with.wrap_angles) turn = wrap(turn);
    Matrix<3, 1> surprise{{{{range - r}, {turn}, {speed - closing}}}};
    correct(slope, surprise, {with.radar_range, with.radar_angle, with.radar_speed});
    return true;
  }

 private:
  template <std::size_t M>
  void correct(const Matrix<M, 4>& slope, const Matrix<M, 1>& surprise, const std::array<double, M>& error) {
    Matrix<M, M> noise;
    for (std::size_t i = 0; i < M; ++i) noise[i][i] = error[i] * error[i];
    const auto expected = slope * spread * slope.flipped() + noise;
    const auto gain = solve(expected, slope * spread).flipped();
    mean = mean + gain * surprise;
    // This longer form keeps the covariance symmetric and positive after rounding.
    const auto keep = Matrix<4, 4>::identity() - gain * slope;
    spread = keep * spread * keep.flipped() + gain * noise * gain.flipped();
  }
};

}  // namespace track
