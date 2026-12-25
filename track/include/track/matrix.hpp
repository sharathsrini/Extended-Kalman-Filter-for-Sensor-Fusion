// Matrices whose size is part of their type. Just enough for the filter.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <utility>

namespace track {

template <std::size_t R, std::size_t C>
struct Matrix {
  std::array<std::array<double, C>, R> at{};

  std::array<double, C>& operator[](std::size_t r) { return at[r]; }
  const std::array<double, C>& operator[](std::size_t r) const { return at[r]; }

  static Matrix identity() {
    static_assert(R == C);
    Matrix m;
    for (std::size_t i = 0; i < R; ++i) m[i][i] = 1;
    return m;
  }

  Matrix<C, R> flipped() const {
    Matrix<C, R> out;
    for (std::size_t r = 0; r < R; ++r)
      for (std::size_t c = 0; c < C; ++c) out[c][r] = at[r][c];
    return out;
  }
};

template <std::size_t R, std::size_t C>
Matrix<R, C> operator+(Matrix<R, C> a, const Matrix<R, C>& b) {
  for (std::size_t r = 0; r < R; ++r)
    for (std::size_t c = 0; c < C; ++c) a[r][c] += b[r][c];
  return a;
}

template <std::size_t R, std::size_t C>
Matrix<R, C> operator-(Matrix<R, C> a, const Matrix<R, C>& b) {
  for (std::size_t r = 0; r < R; ++r)
    for (std::size_t c = 0; c < C; ++c) a[r][c] -= b[r][c];
  return a;
}

template <std::size_t R, std::size_t M, std::size_t C>
Matrix<R, C> operator*(const Matrix<R, M>& a, const Matrix<M, C>& b) {
  Matrix<R, C> out;
  for (std::size_t r = 0; r < R; ++r)
    for (std::size_t c = 0; c < C; ++c)
      for (std::size_t m = 0; m < M; ++m) out[r][c] += a[r][m] * b[m][c];
  return out;
}

/// Solves a·x = b by elimination, always dividing by the largest number available.
template <std::size_t N, std::size_t C>
Matrix<N, C> solve(Matrix<N, N> a, Matrix<N, C> b) {
  for (std::size_t i = 0; i < N; ++i) {
    std::size_t best = i;
    for (std::size_t r = i + 1; r < N; ++r)
      if (std::abs(a[r][i]) > std::abs(a[best][i])) best = r;
    std::swap(a[i], a[best]);
    std::swap(b[i], b[best]);
    for (std::size_t r = 0; r < N; ++r) {
      if (r == i) continue;
      const double share = a[r][i] / a[i][i];
      for (std::size_t c = i; c < N; ++c) a[r][c] -= share * a[i][c];
      for (std::size_t c = 0; c < C; ++c) b[r][c] -= share * b[i][c];
    }
  }
  for (std::size_t r = 0; r < N; ++r)
    for (std::size_t c = 0; c < C; ++c) b[r][c] /= a[r][r];
  return b;
}

}  // namespace track
