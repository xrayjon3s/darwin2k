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

#include <orbitCamera.h>

#include <algorithm>

namespace viewer {

static const double kPi = 3.14159265358979323846;
static const double kMaxElevation = kPi / 2;
static const double kMinDistance = 1e-3, kMaxDistance = 1e6;

OrbitCamera::OrbitCamera(void) { setView({0, 0, 1}, {0, 0, 0}, {0, 1, 0}); }

void OrbitCamera::setView(const Vec3 &eye, const Vec3 &target, const Vec3 &up) {
  initialEye_ = eye;
  initialTarget_ = target;
  initialUp_ = up;
  reset();
}

void OrbitCamera::reset(void) {
  Vec3 offset = initialEye_ - initialTarget_;
  target_ = initialTarget_;
  up_ = normalized(initialUp_, {0, 0, 1});
  distance_ = length(offset);
  if (distance_ < 1e-9) distance_ = 1;
  initialDistance_ = distance_;

  // Any direction will do if we look straight along the up direction.
  Vec3 other = std::fabs(up_[0]) < 0.9 ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
  Vec3 fallback = normalized(cross(up_, other), {1, 0, 0});
  double height = dot(offset, up_);
  Vec3 flat = offset - height * up_;
  horizontal_ = normalized(flat, fallback);
  elevation_ = std::atan2(height, length(flat));
}

void OrbitCamera::orbit(double azimuth, double elevation) {
  horizontal_ = normalized(std::cos(azimuth) * horizontal_ -
                               std::sin(azimuth) * cross(up_, horizontal_),
                           horizontal_);
  elevation_ =
      std::clamp(elevation_ + elevation, -kMaxElevation, kMaxElevation);
}

void OrbitCamera::pan(double dx, double dy) {
  double height = 2 * distance_ * std::tan(fov * kPi / 360);
  Vec3 screenUp = cross(backward(), right());
  target_ = target_ - (dx * height) * right() - (dy * height) * screenUp;
}

void OrbitCamera::zoom(double factor, double dx, double dy) {
  if (factor <= 0) return;
  double oldDistance = distance_;
  distance_ = std::clamp(distance_ * factor, kMinDistance, kMaxDistance);
  double height = 2 * (oldDistance - distance_) * std::tan(fov * kPi / 360);
  Vec3 screenUp = cross(backward(), right());
  target_ = target_ + (dx * height) * right() + (dy * height) * screenUp;
}

void OrbitCamera::setDistance(double distance) {
  Vec3 e = eye();
  distance_ = std::clamp(distance, kMinDistance, kMaxDistance);
  target_ = e - distance_ * backward();
}

void OrbitCamera::setScene(const Vec3 &center, double radius) {
  sceneCenter_ = center;
  sceneRadius_ = radius;
}

void OrbitCamera::showSphere(const Vec3 &center, double radius, double aspect) {
  double tangent = std::tan(fov * kPi / 360) * std::min(aspect, 1.0);
  target_ = center;
  distance_ = std::max(radius, 1e-3) / std::sin(std::atan(tangent));
}

Vec3 OrbitCamera::right(void) const { return cross(up_, horizontal_); }

Vec3 OrbitCamera::backward(void) const {
  return std::cos(elevation_) * horizontal_ + std::sin(elevation_) * up_;
}

Vec3 OrbitCamera::eye(void) const { return target_ + distance_ * backward(); }

Mat4 OrbitCamera::viewMatrix(void) const {
  Vec3 x = right(), z = backward();
  Vec3 y = cross(z, x), e = eye();
  return {x[0],       y[0],       z[0],       0,  //
          x[1],       y[1],       z[1],       0,  //
          x[2],       y[2],       z[2],       0,  //
          -dot(x, e), -dot(y, e), -dot(z, e), 1};
}

Mat4 OrbitCamera::projectionMatrix(double aspect) const {
  // Follow the distance, so that zooming does not clip the scene.
  double scale = distance_ / initialDistance_;
  double n = nearClip * std::min(scale, 1.0);
  double f = farClip * std::max(scale, 1.0);
  if (sceneRadius_ >= 0) {
    // Leave some space for lines, which are not part of the scene's sphere.
    double depth = dot(eye() - sceneCenter_, backward());
    n = std::max(n, 0.5 * (depth - sceneRadius_));
    f = std::max({f, 1.5 * (depth + sceneRadius_), 2 * n});
  }
  double t = 1 / std::tan(fov * kPi / 360);
  return {t / aspect, 0, 0,
          0,  //
          0,          t, 0,
          0,  //
          0,          0, (f + n) / (n - f),
          -1,  //
          0,          0, 2 * f * n / (n - f),
          0};
}

double OrbitCamera::depthToDistance(double depth) const {
  Mat4 m = projectionMatrix(1);
  return m[14] / (2 * depth - 1 + m[10]);
}

}  // namespace viewer
