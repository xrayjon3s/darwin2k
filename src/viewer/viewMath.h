//////////////////////////////////////////////////////////////////////
//
// Darwin2K - simulation and automated synthesis for robotics
// Copyright (C) 2000 P. Chris Leger
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// as published by the Free Software Foundation; either version 2
// of the License, or (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program; if not, write to the Free Software
// Foundation, Inc., 59 Temple Place - Suite 330,
// Boston, MA  02111-1307, USA.
//
//////////////////////////////////////////////////////////////////////

#ifndef INCviewMath_h
#define INCviewMath_h

#include <array>
#include <cmath>

// The little vector math that the viewer needs. It does not use the matrix
// classes of the simulator, so that it does not depend on their storage.
namespace viewer {

using Vec3 = std::array<double, 3>;

/// 4x4 matrix in column-major order, as OpenGL wants it
using Mat4 = std::array<double, 16>;

inline Vec3 operator+(const Vec3 &a, const Vec3 &b) {
  return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}

inline Vec3 operator-(const Vec3 &a, const Vec3 &b) {
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

inline Vec3 operator*(double s, const Vec3 &a) {
  return {s * a[0], s * a[1], s * a[2]};
}

inline double dot(const Vec3 &a, const Vec3 &b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

inline Vec3 cross(const Vec3 &a, const Vec3 &b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
          a[0] * b[1] - a[1] * b[0]};
}

inline double length(const Vec3 &a) { return std::sqrt(dot(a, a)); }

/// returns a scaled to length 1, or fallback if a is (almost) zero
inline Vec3 normalized(const Vec3 &a, const Vec3 &fallback) {
  double len = length(a);
  return len > 1e-9 ? (1 / len) * a : fallback;
}

inline Mat4 identity(void) {
  return {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
}

inline Mat4 translation(const Vec3 &t) {
  return {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, t[0], t[1], t[2], 1};
}

inline Mat4 operator*(const Mat4 &a, const Mat4 &b) {
  Mat4 m;
  for (int col = 0; col < 4; col++) {
    for (int row = 0; row < 4; row++) {
      double sum = 0;
      for (int k = 0; k < 4; k++) sum += a[4 * k + row] * b[4 * col + k];
      m[4 * col + row] = sum;
    }
  }
  return m;
}

inline Vec3 transformPoint(const Mat4 &m, const Vec3 &p) {
  Vec3 r;
  for (int i = 0; i < 3; i++) {
    r[i] = m[i] * p[0] + m[4 + i] * p[1] + m[8 + i] * p[2] + m[12 + i];
  }
  return r;
}

/// inverse of a rotation followed by a translation
inline Mat4 rigidInverse(const Mat4 &m) {
  Mat4 r = identity();
  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) r[4 * j + i] = m[4 * i + j];
  }
  Vec3 t = {m[12], m[13], m[14]};
  for (int i = 0; i < 3; i++) {
    r[12 + i] = -(r[i] * t[0] + r[4 + i] * t[1] + r[8 + i] * t[2]);
  }
  return r;
}

}  // namespace viewer

#endif /* INCviewMath_h */
