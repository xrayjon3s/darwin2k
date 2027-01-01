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

#ifndef INCorbitCamera_h
#define INCorbitCamera_h

#include <viewMath.h>

namespace viewer {

/** A camera that turns around the point it looks at. The up direction stays
 * upright on the screen.
 */
class OrbitCamera {
 public:
  /// vertical field of view in degrees
  double fov = 70;

  /** Clipping distances for the view given to setView(). They are extended to
   * what is given to setScene().
   */
  double nearClip = 0.1, farClip = 20;

  OrbitCamera(void);

  /// sets the view; also the one that reset() returns to
  void setView(const Vec3 &eye, const Vec3 &target, const Vec3 &up);
  void reset(void);

  /// turns by angles in radians: around the up direction, and up or down
  void orbit(double azimuth, double elevation);

  /** Moves the camera so that a point at the distance of the target moves by
   * the given fraction of the image height to the right and up.
   */
  void pan(double right, double up);

  /// moves the camera and its target
  void moveBy(const Vec3 &offset) { target_ = target_ + offset; }

  /** Multiplies the distance to the target. What is at the distance of the
   * target and at the given position on the screen stays there; the position is
   * relative to the center, as a fraction of the image height to the right and
   * up.
   */
  void zoom(double factor, double right = 0, double up = 0);

  /** Moves the target to the given distance from the eye, without changing the
   * image.
   */
  void setDistance(double distance);

  /// gives a sphere around everything that should be visible
  void setScene(const Vec3 &center, double radius);

  /// moves the camera to see all of a sphere, without turning
  void showSphere(const Vec3 &center, double radius, double aspect);

  Vec3 eye(void) const;
  const Vec3 &target(void) const { return target_; }
  const Vec3 &up(void) const { return up_; }
  double distance(void) const { return distance_; }

  Mat4 viewMatrix(void) const;

  /// aspect is width / height
  Mat4 projectionMatrix(double aspect) const;

  /** Returns the distance from the eye, along the direction it looks in, for a
   * value from 0 to 1 in the depth buffer.
   */
  double depthToDistance(double depth) const;

 private:
  Vec3 right(void) const;
  Vec3 backward(void) const;  // from the target to the eye

  Vec3 target_, up_;
  Vec3 horizontal_;  // backward() without its part along up_
  double elevation_;
  double distance_;

  Vec3 sceneCenter_ = {};
  double sceneRadius_ = -1;  // negative if unknown

  Vec3 initialEye_, initialTarget_, initialUp_;
  double initialDistance_;
};

}  // namespace viewer

#endif /* INCorbitCamera_h */
