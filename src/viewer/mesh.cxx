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

#include <mesh.h>

#include <algorithm>

namespace viewer {

void Bounds::add(const Vec3 &p) {
  if (empty_) min_ = max_ = p;
  empty_ = false;
  for (int i = 0; i < 3; i++) {
    min_[i] = std::min(min_[i], p[i]);
    max_[i] = std::max(max_[i], p[i]);
  }
}

Vec3 Bounds::corner(int i) const {
  return {i & 1 ? max_[0] : min_[0], i & 2 ? max_[1] : min_[1],
          i & 4 ? max_[2] : min_[2]};
}

Bounds meshBounds(const Mesh &mesh) {
  Bounds bounds;
  for (const Vertex &v : mesh.vertices) {
    bounds.add({v.position[0], v.position[1], v.position[2]});
  }
  return bounds;
}

void LineSet::add(const Vec3 &from, const Vec3 &to, const Vec3 &color) {
  for (const Vec3 *p : {&from, &to}) {
    Point point;
    for (int i = 0; i < 3; i++) {
      point.position[i] = static_cast<float>((*p)[i]);
      point.color[i] = static_cast<float>(color[i]);
    }
    points_.push_back(point);
  }
}

}  // namespace viewer
