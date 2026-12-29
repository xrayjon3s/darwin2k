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

// The controls of the configuration viewer (displayCfgView)
#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <configuration.h>
#include <guiControl.h>

#include <cstdio>
#include <string>
#include <vector>

#include <imgui.h>

#include <jointControl.h>
#include <synViewerDisplay.h>

// in displayCfgGL.cxx
void printStateVars(configuration *cfg);

namespace {

class CfgPanel {
 public:
  CfgPanel(configuration *cfg, synViewerDisplay *display,
           const std::string &filename)
      : cfg_(cfg),
        display_(display),
        filename_(filename),
        chains_(viewer::jointControls(cfg)) {}

  void draw(void) {
    ImGui::TextWrapped("%s", filename_.c_str());
    if (chains_.empty()) {
      ImGui::TextUnformatted("no serial chains");
    } else {
      drawJoints();
    }
    if (ImGui::Button("Print joint state")) printStateVars(cfg_);
    ImGui::SameLine();
    if (ImGui::Button("Print view")) display_->printViewpoint(stdout);
  }

 private:
  void drawJoints(void) {
    std::string label = "Chain " + std::to_string(chain_);
    if (ImGui::BeginCombo("##chain", label.c_str())) {
      for (int i = 0; i < static_cast<int>(chains_.size()); i++) {
        label = "Chain " + std::to_string(i);
        if (ImGui::Selectable(label.c_str(), i == chain_)) chain_ = i;
      }
      ImGui::EndCombo();
    }

    for (viewer::JointControl &jt : chains_[chain_]) {
      const double scale = jt.isAngle() ? 180 / M_PI : 1;
      double value = scale * jt.value();
      double min = scale * jt.min(), max = scale * jt.max();
      if (ImGui::SliderScalar(jt.name().c_str(), ImGuiDataType_Double, &value,
                              &min, &max, jt.isAngle() ? "%.1f deg" : "%.3f m",
                              ImGuiSliderFlags_AlwaysClamp)) {
        jt.setValue(value / scale);
      }
    }
    ImGui::TextDisabled("Ctrl+click to type a value");
  }

  configuration *cfg_;
  synViewerDisplay *display_;
  std::string filename_;
  std::vector<std::vector<viewer::JointControl>> chains_;
  int chain_ = 0;
};

}  // namespace

void initCfgGUI(int &, char *[], configuration *cfg, const char *filename,
                const char *baseName, synDisplay *disp) {
  synViewerDisplay *display = static_cast<synViewerDisplay *>(disp);
  auto panel = std::make_shared<CfgPanel>(cfg, display, filename);
  display->view->addSection("Joints", [panel] { panel->draw(); });
  display->view->imageName = baseName ? baseName : "syn";
}

void checkGUI(void) {}
