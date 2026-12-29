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

#ifndef INCmesh_h
#define INCmesh_h

#include <vector>

#include <viewMath.h>

namespace viewer {

struct Vertex {
  float position[3];
  float normal[3];
  float color[3];
};

/// Triangles; every three vertices make one
struct Mesh {
  std::vector<Vertex> vertices;
};

/// A box around a set of points
class Bounds {
 public:
  void add(const Vec3 &p);
  bool empty(void) const { return empty_; }
  Vec3 center(void) const { return 0.5 * (min_ + max_); }

  /// radius of the sphere around the box
  double radius(void) const { return 0.5 * length(max_ - min_); }

  /// the corners of the box, for i from 0 to 7
  Vec3 corner(int i) const;

 private:
  bool empty_ = true;
  Vec3 min_ = {}, max_ = {};
};

Bounds meshBounds(const Mesh &mesh);

/// Line segments; every two vertices make one
class LineSet {
 public:
  struct Point {
    float position[3];
    float color[3];
  };

  void add(const Vec3 &from, const Vec3 &to, const Vec3 &color);
  void clear(void) { points_.clear(); }
  const std::vector<Point> &points(void) const { return points_; }

 private:
  std::vector<Point> points_;
};

}  // namespace viewer

#endif /* INCmesh_h */
