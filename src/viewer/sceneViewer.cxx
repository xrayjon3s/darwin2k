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

#include <sceneViewer.h>

#include <algorithm>
#include <chrono>
#include <cmath>

#include <imgui.h>
#include <misc/cpp/imgui_stdlib.h>

#include <images.h>
#include <imageFile.h>
#include <log.h>
#include <logBuffer.h>

namespace viewer {

static const int kPanelWidth = 310;
static const int kLogHeight = 170;
static const double kFrameInterval = 1.0 / 60;

static double now(void) {
  std::chrono::duration<double> t =
      std::chrono::steady_clock::now().time_since_epoch();
  return t.count();
}

SceneViewer::SceneViewer(const std::string &title,
                         const SceneSettings &sceneSettings)
    : settings(sceneSettings),
      window_(title, settings.xsize + kPanelWidth, settings.ysize + kLogHeight),
      limiter_(kFrameInterval) {
  sharedLog();
  resetView();
}

SceneViewer::~SceneViewer(void) {
  // renderer_ is about to be deleted.
  window_.makeCurrent();
}

int SceneViewer::addMesh(const Mesh &mesh, PoseFunction pose) {
  window_.makeCurrent();
  int id = nextId_++;
  items_[id] = {renderer_.addMesh(mesh), meshBounds(mesh), std::move(pose)};
  return id;
}

void SceneViewer::removeMesh(int id) {
  auto it = items_.find(id);
  if (it == items_.end()) return;
  window_.makeCurrent();
  renderer_.removeMesh(it->second.mesh);
  items_.erase(it);
}

void SceneViewer::addLines(LineFunction lines, bool onTop) {
  lines_.push_back({std::move(lines), onTop});
}

void SceneViewer::addSection(const std::string &title,
                             std::function<void(void)> draw) {
  sections_.push_back({title, std::move(draw)});
}

static Vec3 position(const Mat4 &pose) {
  return {pose[12], pose[13], pose[14]};
}

void SceneViewer::setBase(PoseFunction pose) {
  // the old base may not exist any more
  if (follow_ && base_) camera_.moveBy(lastFollowOffset_);
  base_ = std::move(pose);
  lastFollowOffset_ = {};
  if (base_) baseStart_ = followStart_ = position(base_());
}

void SceneViewer::follow(bool on) {
  if (on == follow_) return;
  if (!on) camera_.moveBy(followOffset());
  follow_ = on;
  if (on && base_) followStart_ = position(base_());
}

Vec3 SceneViewer::followOffset(void) const {
  return follow_ && base_ ? position(base_()) - followStart_ : Vec3{};
}

Mat4 SceneViewer::worldToCameraFrame(void) const {
  if (settings.relativeToBase && base_) return rigidInverse(base_());
  return translation(-1 * followOffset());
}

void SceneViewer::resetView(void) {
  followStart_ = baseStart_;  // the same view of the robot as at the start
  camera_.fov = settings.fov;
  camera_.nearClip = settings.nearClip;
  camera_.farClip = settings.farClip;
  camera_.setView(settings.eyePos, settings.lookAt, settings.vup);
}

void SceneViewer::resetSize(void) {
  float scale = window_.scale();
  window_.setSize(static_cast<int>((settings.xsize + kPanelWidth) * scale),
                  static_cast<int>((settings.ysize + kLogHeight) * scale));
}

Bounds SceneViewer::sceneBounds(void) const {
  const Mat4 toView = worldToCameraFrame();
  Bounds all;
  for (const auto &entry : items_) {
    const Item &item = entry.second;
    if (item.bounds.empty()) continue;
    Mat4 pose = toView * item.pose();
    for (int i = 0; i < 8; i++) {
      all.add(transformPoint(pose, item.bounds.corner(i)));
    }
  }
  return all;
}

void SceneViewer::viewAll(void) {
  Bounds all = sceneBounds();
  if (all.empty()) return;
  camera_.showSphere(all.center(), all.radius(), sceneWidth_ / sceneHeight_);
}

void SceneViewer::focusAt(double x, double y) {
  int width = std::max(static_cast<int>(sceneWidth_), 1);
  int height = std::max(static_cast<int>(sceneHeight_), 1);
  double depth;
  {
    OffscreenImage image(width, height);
    drawScene(0, 0, width, height);
    int column = static_cast<int>(x), row = static_cast<int>(y);
    depth = image.nearestDepth(&column, &row);
    zoomX_ = (column + 0.5 - 0.5 * width) / height;
    zoomY_ = (0.5 * height - row - 0.5) / height;
  }
  if (depth < 1) camera_.setDistance(camera_.depthToDistance(depth));
}

bool SceneViewer::update(double time) {
  time_ = time;
  if (recording) saveImage();
  double next = pacer_.nextStep(time, now());
  while (true) {
    double wait = 0;
    if (control.paused()) {
      pacer_.reset();
      wait = 0.05;
    } else if (realTime && !recording) {
      wait = std::clamp(next - now(), 0.0, kFrameInterval);
    }
    GuiWindow::handleEvents(wait);
    if (control.paused() || limiter_.ready(now())) draw();

    bool early = !control.paused() && !control.quitRequested() && realTime &&
                 !recording && now() < next;
    if (!early && control.proceed()) break;
  }
  return !control.quitRequested();
}

void SceneViewer::run(void) {
  hasSimulation_ = false;
  while (!control.quitRequested()) {
    GuiWindow::handleEvents(0.05);
    draw();
  }
}

void SceneViewer::draw(void) {
  window_.beginFrame();

  float scale = window_.scale();
  ImVec2 size = ImGui::GetIO().DisplaySize;
  float panelWidth = std::min(kPanelWidth * scale, size.x - 1);
  float logHeight = std::min(kLogHeight * scale, size.y - 1);
  sceneWidth_ = std::max(size.x - panelWidth, 1.0f);
  sceneHeight_ = std::max(size.y - logHeight, 1.0f);

  beginPanel("Controls", sceneWidth_, 0, panelWidth, size.y);
  drawPanel();
  ImGui::End();
  beginPanel("Log", 0, sceneHeight_, sceneWidth_, logHeight);
  drawLog();
  ImGui::End();
  handleInput();
  if (window_.closeRequested()) control.requestQuit();

  int width, height;
  window_.framebufferSize(&width, &height);
  if (width > 0 && height > 0 && size.x > 0 && size.y > 0) {
    float xratio = width / size.x, yratio = height / size.y;
    int w = std::max(static_cast<int>(sceneWidth_ * xratio), 1);
    int h = std::max(static_cast<int>(sceneHeight_ * yratio), 1);
    drawScene(0, height - h, w, h);
  }
  window_.endFrame();
}

void SceneViewer::drawScene(int x, int y, int width, int height) {
  double aspect = static_cast<double>(width) / height;
  const Mat4 view = camera_.viewMatrix() * worldToCameraFrame();
  lastFollowOffset_ = followOffset();
  Bounds all = sceneBounds();
  if (!all.empty()) camera_.setScene(all.center(), all.radius());

  renderer_.begin(x, y, width, height, settings.background, view,
                  camera_.projectionMatrix(aspect));
  for (const auto &entry : items_) {
    renderer_.drawMesh(entry.second.mesh, entry.second.pose());
  }
  LineSet lines, linesOnTop;
  if (settings.drawWorldAxes) {
    lines.add({0, 0, 0}, {1, 0, 0}, {1, 0, 0});
    lines.add({0, 0, 0}, {0, 1, 0}, {0, 1, 0});
    lines.add({0, 0, 0}, {0, 0, 1}, {0.2, 0.4, 1});
  }
  for (const Lines &l : lines_) l.add(l.onTop ? &linesOnTop : &lines);
  renderer_.drawLines(lines, false);
  renderer_.drawLines(linesOnTop, true);
  renderer_.end();
}

bool SceneViewer::saveImage(const std::string &name, bool saveDepth) {
  std::string filename =
      name.empty() ? frameFilename(imageName, nextFrame) : imageFilename(name);
  if (name.empty()) nextFrame++;

  window_.makeCurrent();
  int windowWidth, windowHeight;
  window_.size(&windowWidth, &windowHeight);
  float scale = window_.scale();
  int width = static_cast<int>(windowWidth / scale + 0.5) - kPanelWidth;
  int height = static_cast<int>(windowHeight / scale + 0.5) - kLogHeight;
  width = std::max(width, 1);
  height = std::max(height, 1);

  OffscreenImage image(width, height);
  drawScene(0, 0, width, height);
  std::vector<char> color = image.color();
  bool ok = writePPM(width, height, color.data(), filename.c_str());
  if (ok && saveDepth) {
    std::vector<char> depth = image.depth();
    ok = writePGM(width, height, depth.data(), depthFilename(filename).c_str());
  }
  message_ = (ok ? "Saved " : "Can't write ") + filename;
  if (!ok) {
    logError("SceneViewer::saveImage");
    logPrintf("  couldn't write %s\n", filename.c_str());
  }
  return ok;
}

void SceneViewer::handleInput(void) {
  ImGuiIO &io = ImGui::GetIO();

  if (!io.WantCaptureMouse) {
    // Everything is relative to the height, so that a point that is panned
    // stays under the mouse.
    double dx = io.MouseDelta.x / sceneHeight_;
    double dy = io.MouseDelta.y / sceneHeight_;
    bool left = ImGui::IsMouseDown(ImGuiMouseButton_Left);

    // Turn around, move with, and zoom to what is under the mouse.
    ImVec2 mouse = io.MousePos;
    if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) ||
        ImGui::IsMouseClicked(ImGuiMouseButton_Middle) ||
        ImGui::IsMouseClicked(ImGuiMouseButton_Right)) {
      focusAt(mouse.x, mouse.y);
    }
    if (ImGui::IsMouseDown(ImGuiMouseButton_Middle) || (left && io.KeyShift)) {
      camera_.pan(dx, -dy);
    } else if (left) {
      camera_.orbit(4 * dx, 4 * dy);
    } else if (ImGui::IsMouseDown(ImGuiMouseButton_Right)) {
      zoom(std::exp(3 * dy));
    }
    if (io.MouseWheel != 0) {
      focusAt(mouse.x, mouse.y);
      zoom(std::exp(-0.15 * io.MouseWheel));
    }
  }

  if (!io.WantTextInput) {
    if (hasSimulation_) {
      if (ImGui::IsKeyPressed(ImGuiKey_P, false)) {
        control.setPaused(!control.paused());
      }
      if (ImGui::IsKeyPressed(ImGuiKey_N)) control.step();
    }
    if (ImGui::IsKeyPressed(ImGuiKey_S, false)) saveImage();
    if (ImGui::IsKeyPressed(ImGuiKey_R, false)) resetView();
    if (ImGui::IsKeyPressed(ImGuiKey_F, false)) viewAll();
    if (ImGui::IsKeyPressed(ImGuiKey_Q, false)) control.requestQuit();
  }
}

void SceneViewer::drawPanel(void) {
  ImGui::PushItemWidth(ImGui::GetFontSize() * 9);
  drawControls();
  for (const Section &section : sections_) {
    if (ImGui::CollapsingHeader(section.title.c_str(),
                                ImGuiTreeNodeFlags_DefaultOpen)) {
      ImGui::PushID(&section);
      section.draw();
      ImGui::PopID();
    }
  }
  if (ImGui::CollapsingHeader("View", ImGuiTreeNodeFlags_DefaultOpen)) {
    drawViewSection();
  }
  if (ImGui::CollapsingHeader("Images", ImGuiTreeNodeFlags_DefaultOpen)) {
    drawImageSection();
  }
  ImGui::PopItemWidth();
}

void SceneViewer::drawControls(void) {
  if (hasSimulation_) {
    bool paused = control.paused();
    if (ImGui::Button(paused ? "Run (P)###run" : "Pause (P)###run")) {
      control.setPaused(!paused);
    }
    ImGui::SameLine();
    if (ImGui::Button("Step (N)")) control.step();
    ImGui::SameLine();
  }
  if (ImGui::Button("Quit (Q)")) control.requestQuit();
  if (hasSimulation_) {
    ImGui::AlignTextToFramePadding();
    ImGui::Text("Time: %.2f s", time_);
    ImGui::SameLine();
    ImGui::TextDisabled(control.paused() ? "paused" : "running");
    ImGui::SameLine();
    ImGui::Checkbox("Real time", &realTime);
  }
}

void SceneViewer::drawViewSection(void) {
  if (ImGui::Button("Reset (R)")) resetView();
  ImGui::SameLine();
  if (ImGui::Button("View all (F)")) viewAll();
  ImGui::Checkbox("World axes", &settings.drawWorldAxes);
  if (base_ && settings.relativeToBase) {
    ImGui::TextDisabled("The camera is attached to the robot");
  } else if (base_) {
    bool on = follow_;
    if (ImGui::Checkbox("Follow robot", &on)) follow(on);
  }
  ImGui::ColorEdit3("Background", settings.background.data(),
                    ImGuiColorEditFlags_NoInputs);
  ImGui::TextDisabled("Drag: left turns, middle or");
  ImGui::TextDisabled("shift+left moves, right or wheel");
  ImGui::TextDisabled("zooms to what is under the mouse");
}

void SceneViewer::drawImageSection(void) {
  ImGui::InputText("Base name", &imageName);
  ImGui::InputInt("Next image", &nextFrame);
  nextFrame = std::max(nextFrame, 0);
  if (ImGui::Button("Save image (S)")) saveImage();
  if (hasSimulation_) {
    ImGui::SameLine();
    ImGui::Checkbox("Every step", &recording);
  }
  if (!message_.empty()) ImGui::TextWrapped("%s", message_.c_str());
}

void drawLog(void) {
  LogBuffer &log = sharedLog();
  if (ImGui::SmallButton("Clear")) log.clear();
  ImGui::SameLine();
  if (ImGui::SmallButton("Copy")) {
    std::string text;
    for (const std::string &line : log.lines()) text += line + "\n";
    ImGui::SetClipboardText(text.c_str());
  }
  ImGui::Separator();

  ImGui::BeginChild("text", ImVec2(0, 0), ImGuiChildFlags_None,
                    ImGuiWindowFlags_HorizontalScrollbar);
  ImGuiListClipper clipper;
  clipper.Begin(static_cast<int>(log.lines().size()));
  while (clipper.Step()) {
    for (int i = clipper.DisplayStart; i < clipper.DisplayEnd; i++) {
      ImGui::TextUnformatted(log.lines()[i].c_str());
    }
  }
  if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY()) ImGui::SetScrollHereY(1);
  ImGui::EndChild();
}

}  // namespace viewer
