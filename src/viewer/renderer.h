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

#ifndef INCrenderer_h
#define INCrenderer_h

#include <map>
#include <vector>

#include <mesh.h>
#include <viewMath.h>

namespace viewer {

/** Draws meshes and lines with OpenGL 3.3, lit from the camera. All methods,
 * including the destructor, need the OpenGL context to be current.
 */
class Renderer {
 public:
  Renderer(void);
  ~Renderer(void);
  Renderer(const Renderer &) = delete;
  Renderer &operator=(const Renderer &) = delete;

  /// copies the mesh to the graphics card and returns its id
  int addMesh(const Mesh &mesh);
  void removeMesh(int id);

  /// clears a part of the window (in pixels) and prepares for drawing there
  void begin(int x, int y, int width, int height,
             const std::array<float, 3> &background, const Mat4 &view,
             const Mat4 &projection);
  void drawMesh(int id, const Mat4 &pose);

  /// onTop: draw over everything that is there already
  void drawLines(const LineSet &lines, bool onTop);
  void end(void);

 private:
  struct Buffers {
    unsigned int vertexArray = 0;
    unsigned int vertexBuffer = 0;
    int count = 0;
  };

  void setModelView(const Mat4 &modelView);

  unsigned int program_ = 0;
  int modelViewLocation_, projectionLocation_, litLocation_;
  Mat4 view_;
  std::map<int, Buffers> meshes_;
  int nextId_ = 1;
  Buffers lines_;
};

/// An image in graphics memory, to draw into while it exists
class OffscreenImage {
 public:
  OffscreenImage(int width, int height);
  ~OffscreenImage(void);
  OffscreenImage(const OffscreenImage &) = delete;
  OffscreenImage &operator=(const OffscreenImage &) = delete;

  /// 8-bit RGB, top row first
  std::vector<char> color(void) const;

  /// 8-bit depth, top row first
  std::vector<char> depth(void) const;

  /** Finds the pixel closest to the given one where something was drawn.
   * Changes x and y to its position, and returns its depth, from 0 to 1.
   * Returns 1 if there is nothing. The top left pixel is 0, 0.
   */
  double nearestDepth(int *x, int *y) const;

 private:
  int width_, height_;
  unsigned int framebuffer_ = 0;
  unsigned int renderbuffers_[2] = {};
};

}  // namespace viewer

#endif /* INCrenderer_h */
