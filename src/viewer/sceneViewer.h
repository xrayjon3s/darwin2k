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

#ifndef INCsceneViewer_h
#define INCsceneViewer_h

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <guiWindow.h>
#include <mesh.h>
#include <orbitCamera.h>
#include <renderer.h>
#include <simControl.h>

namespace viewer {

/// How to show the scene. Read from parameter files by readSceneSettings().
struct SceneSettings {
  std::array<float, 3> background = {0, 0, 0};
  Vec3 eyePos = {0, 0, 1};
  Vec3 lookAt = {0, 0, 0};
  Vec3 vup = {0, 1, 0};
  double nearClip = 0.1, farClip = 20, fov = 70;

  /// size of the scene, without the panels next to it
  int xsize = 640, ysize = 480;
  bool useLowDetail = true;
  bool displayBPolys = false;
  bool smoothShading = true;
  bool drawWorldAxes = false;

  /** attach the camera to the robot, so that it also turns with it; eyePos,
   * lookAt, and vup are in the coordinates of the robot's base then
   */
  bool relativeToBase = false;
  bool displayConnectionForces = false;
  double forceScale = 0.1, momentScale = 0.1;
};

/** A window with a 3D scene, a panel with controls, and the log. The scene
 * consists of meshes that move and of lines that are made for each frame.
 */
class SceneViewer {
 public:
  using PoseFunction = std::function<Mat4(void)>;
  using LineFunction = std::function<void(LineSet *lines)>;

  /// can be changed at any time; call resetView() after changing the view
  SceneSettings settings;
  SimControl control;

  /// images of animations are called <imageName>00000.ppm and so on
  std::string imageName = "syn";
  int nextFrame = 0;

  /// save an image in every call of update()
  bool recording = false;

  /// do not run faster than real time, except to save images
  bool realTime = true;

  /// throws std::runtime_error if the window can't be opened
  SceneViewer(const std::string &title, const SceneSettings &settings);
  ~SceneViewer(void);

  /** Adds a mesh and returns its id. pose returns the current transformation
   * from the coordinates of the mesh to those of the world.
   */
  int addMesh(const Mesh &mesh, PoseFunction pose);
  void removeMesh(int id);

  /// adds lines, optionally drawn over everything else
  void addLines(LineFunction lines, bool onTop = false);

  /// sets what the camera can follow, or be attached to
  void setBase(PoseFunction pose);

  /** Moves the camera along with the base, without turning it. The view doesn't
   * change when this is switched on or off.
   */
  void follow(bool on);

  /// adds a section to the panel; draw makes the ImGui calls
  void addSection(const std::string &title, std::function<void(void)> draw);

  /// goes back to the view and size in settings
  void resetView(void);
  void resetSize(void);
  void viewAll(void);
  const OrbitCamera &camera(void) const { return camera_; }

  /** Shows the scene after a step of the simulation. Waits while the simulation
   * is paused, or ahead of the clock. Does not draw more often than the eye can
   * see. Returns false if the user wants to quit.
   */
  bool update(double time);

  /// shows a scene without a simulation until the user quits
  void run(void);

  /// handles events and draws once
  void draw(void);

  /** Saves the scene as a PPM image, and optionally the depth as PGM. Uses
   * imageName and nextFrame if name is empty.
   */
  bool saveImage(const std::string &name = "", bool saveDepth = false);

 private:
  struct Item {
    int mesh;
    Bounds bounds;
    PoseFunction pose;
  };
  struct Lines {
    LineFunction add;
    bool onTop;
  };
  struct Section {
    std::string title;
    std::function<void(void)> draw;
  };

  /// how far the camera has followed the base
  Vec3 followOffset(void) const;

  /// from the coordinates of the world to those of the camera's position
  Mat4 worldToCameraFrame(void) const;

  /// bounds of everything but lines, in the coordinates of the camera's view
  Bounds sceneBounds(void) const;

  /** Finds what is closest to a position in the image (in ImGui's units). Moves
   * the target of the camera to its distance, and makes zoom() go there.
   */
  void focusAt(double x, double y);
  void zoom(double factor) { camera_.zoom(factor, zoomX_, zoomY_); }

  void drawScene(int x, int y, int width, int height);
  void drawPanel(void);
  void drawControls(void);
  void drawViewSection(void);
  void drawImageSection(void);
  void handleInput(void);

  GuiWindow window_;
  Renderer renderer_;
  OrbitCamera camera_;
  RateLimiter limiter_;
  Pacer pacer_;
  std::map<int, Item> items_;
  std::vector<Lines> lines_;
  std::vector<Section> sections_;
  PoseFunction base_;
  bool follow_ = false;
  Vec3 baseStart_ = {};         // where the base was in setBase()
  Vec3 followStart_ = {};       // where it was when the camera began to follow
  Vec3 lastFollowOffset_ = {};  // in the last frame
  int nextId_ = 1;
  double time_ = 0;
  bool hasSimulation_ = true;
  std::string message_;

  // layout of the last frame, in ImGui's units
  float sceneWidth_ = 1, sceneHeight_ = 1;

  // the position for OrbitCamera::zoom()
  double zoomX_ = 0, zoomY_ = 0;
};

/// draws the log in the current ImGui window
void drawLog(void);

}  // namespace viewer

#endif /* INCsceneViewer_h */
