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

#include <guiWindow.h>

#include <algorithm>
#include <stdexcept>

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include <log.h>

namespace viewer {

static int windowCount = 0;

static void errorCallback(int code, const char *description) {
  logPrintf("GLFW error %d: %s\n", code, description);
}

GuiWindow::GuiWindow(const std::string &title, int width, int height) {
  glfwSetErrorCallback(errorCallback);
  if (!glfwInit()) throw std::runtime_error("can't initialize GLFW");

  glfwDefaultWindowHints();
  glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
  glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
  glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
  glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GLFW_TRUE);
#endif
  glfwWindowHint(GLFW_SCALE_TO_MONITOR, GLFW_TRUE);
  glfwWindowHint(GLFW_SAMPLES, 4);
  window_ = glfwCreateWindow(width, height, title.c_str(), nullptr, nullptr);
  if (!window_) {
    if (windowCount == 0) glfwTerminate();
    throw std::runtime_error("can't open a window with OpenGL 3.3");
  }
  windowCount++;
  glfwMakeContextCurrent(window_);

  // Drawing is limited by RateLimiter. Waiting for the screen here would slow
  // down the simulation.
  glfwSwapInterval(0);

  ImGuiContext *previous = ImGui::GetCurrentContext();
  context_ = ImGui::CreateContext();
  ImGui::SetCurrentContext(context_);
  ImGui::GetIO().IniFilename = nullptr;
  ImGui::StyleColorsDark();
  scale_ = ImGui_ImplGlfw_GetContentScaleForWindow(window_);
  ImGui::GetStyle().ScaleAllSizes(scale_);
  ImGui::GetStyle().FontScaleDpi = scale_;
  ImGui_ImplGlfw_InitForOpenGL(window_, true);
  ImGui_ImplOpenGL3_Init("#version 330 core");
  if (previous) ImGui::SetCurrentContext(previous);
}

GuiWindow::~GuiWindow(void) {
  makeCurrent();
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplGlfw_Shutdown();
  ImGui::DestroyContext(context_);
  glfwDestroyWindow(window_);
  if (--windowCount == 0) glfwTerminate();
}

void GuiWindow::makeCurrent(void) {
  glfwMakeContextCurrent(window_);
  ImGui::SetCurrentContext(context_);
}

bool GuiWindow::closeRequested(void) const {
  return glfwWindowShouldClose(window_);
}

void GuiWindow::setSize(int width, int height) {
  glfwSetWindowSize(window_, width, height);
}

void GuiWindow::size(int *width, int *height) const {
  glfwGetWindowSize(window_, width, height);
}

void GuiWindow::framebufferSize(int *width, int *height) const {
  glfwGetFramebufferSize(window_, width, height);
}

void GuiWindow::handleEvents(double wait) {
  if (wait > 0) {
    glfwWaitEventsTimeout(wait);
  } else {
    glfwPollEvents();
  }
}

void GuiWindow::beginFrame(void) {
  makeCurrent();
  ImGui_ImplOpenGL3_NewFrame();
  ImGui_ImplGlfw_NewFrame();
  ImGui::NewFrame();
}

void GuiWindow::endFrame(void) {
  ImGui::Render();
  ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
  glfwSwapBuffers(window_);
}

void beginPanel(const char *name, float x, float y, float width, float height) {
  ImGui::SetNextWindowPos(ImVec2(x, y));
  ImGui::SetNextWindowSize(ImVec2(width, height));
  ImGui::Begin(name, nullptr,
               ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
                   ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoTitleBar |
                   ImGuiWindowFlags_NoBringToFrontOnFocus);
}

}  // namespace viewer
