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

#ifndef INCguiWindow_h
#define INCguiWindow_h

#include <string>

struct GLFWwindow;
struct ImGuiContext;

namespace viewer {

/// A window with an OpenGL context and Dear ImGui
class GuiWindow {
 public:
  /** size in screen units, without scaling for high resolutions. Throws
   * std::runtime_error if the window can't be opened.
   */
  GuiWindow(const std::string &title, int width, int height);
  ~GuiWindow(void);
  GuiWindow(const GuiWindow &) = delete;
  GuiWindow &operator=(const GuiWindow &) = delete;

  void makeCurrent(void);
  bool closeRequested(void) const;

  /// factor by which to enlarge the contents
  float scale(void) const { return scale_; }

  void setSize(int width, int height);
  void size(int *width, int *height) const;
  void framebufferSize(int *width, int *height) const;

  /// handles events; waits up to the given time in seconds if there are none
  static void handleEvents(double wait);

  /// ImGui calls belong between these two
  void beginFrame(void);
  void endFrame(void);

 private:
  GLFWwindow *window_;
  ImGuiContext *context_;
  float scale_ = 1;
};

/// begins an ImGui window at a fixed place; needs ImGui::End()
void beginPanel(const char *name, float x, float y, float width, float height);

}  // namespace viewer

#endif /* INCguiWindow_h */
