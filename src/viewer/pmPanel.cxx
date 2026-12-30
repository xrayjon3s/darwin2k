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

// The window of the population manager
#define D2K_INTERNAL
#include <log.h>
#include <pm.h>
#include <pmControls.h>
#include <pmGui.h>

#include <algorithm>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <imgui.h>

#include <guiWindow.h>
#include <logBuffer.h>
#include <sceneViewer.h>

namespace {

const int kWidth = 760, kHeight = 560;
const float kControlHeight = 340;

class PmPanel : public pmGui {
 public:
  PmPanel(pmObject *obj, const std::string &paramFilename)
      : window_(new viewer::GuiWindow("Darwin2K population manager", kWidth,
                                      kHeight)),
        limiter_(1.0 / 60),
        obj_(obj),
        paramFilename_(paramFilename) {
    viewer::sharedLog();
  }

  void showStatus(const char *message) override { status_ = message; }

  void update(void) override {
    if (!window_) return;
    viewer::GuiWindow::handleEvents(0);
    if (window_->closeRequested()) {
      window_.reset();
      logPrintf("Window closed; the population manager goes on.\n");
      return;
    }
    std::chrono::duration<double> now =
        std::chrono::steady_clock::now().time_since_epoch();
    if (!limiter_.ready(now.count())) return;

    window_->beginFrame();
    ImVec2 size = ImGui::GetIO().DisplaySize;
    float height = std::min(kControlHeight * window_->scale(), size.y);
    viewer::beginPanel("Controls", 0, 0, size.x, height);
    ImGui::TextUnformatted(paramFilename_.c_str());
    ImGui::Separator();
    if (ImGui::BeginTable("columns", 2)) {
      ImGui::TableNextColumn();
      drawRates();
      ImGui::TableNextColumn();
      drawProgress();
      drawActions();
      ImGui::EndTable();
    }
    ImGui::Separator();
    ImGui::TextWrapped("%s", status_.c_str());
    ImGui::End();
    viewer::beginPanel("Log", 0, height, size.x, size.y - height);
    viewer::drawLog();
    ImGui::End();
    window_->endFrame();
  }

 private:
  void drawRates(void) {
    ImGui::SeparatorText("Rates");
    ImGui::PushItemWidth(ImGui::GetFontSize() * 6);
    for (std::size_t i = 0; i < pmRates().size(); i++) {
      const pmRate &rate = pmRates()[i];
      double &value = editedRates_[i];
      ImGui::InputDouble(rate.label, &value, 0, 0, "%.3f");
      // Not while typing, since half a number may be a valid rate.
      if (ImGui::IsItemDeactivatedAfterEdit()) {
        std::string message;
        if (setPmRate(&obj_->params, rate, value, &message)) {
          obj_->updateOperatorProbabilities();
        }
        printStatusMessage("%s", message.c_str());
      }
      if (!ImGui::IsItemActive()) value = obj_->params.*rate.value;
    }
    ImGui::PopItemWidth();
  }

  void drawProgress(void) {
    pmStatus s = getPmStatus(*obj_);
    ImGui::SeparatorText("Progress");
    ImGui::Text("Configurations: %d", s.individuals);
    ImGui::Text("Population: %d (size %d)", s.population, s.populationSize);
    ImGui::Text("Feasible: %d, optimal: %d", s.feasible, s.optimal);
    ImGui::Text("To evaluate: %d, pending: %d", s.evaluationQueue,
                s.pendingQueue);
    if (s.numGroups > 0) {
      ImGui::Text("Requirement group: %d of %d", s.group + 1, s.numGroups);
    }
  }

  void drawActions(void) {
    ImGui::SeparatorText("Actions");
    if (ImGui::Button("Write population")) writePopulation();
    pmStatus s = getPmStatus(*obj_);
    if (s.numGroups > 0) {
      ImGui::SameLine();
      if (ImGui::Button("Next group...")) ImGui::OpenPopup("Next group");
      if (ImGui::BeginPopup("Next group")) {
        ImGui::TextUnformatted("Go on to the next requirement group?");
        if (ImGui::Button("Yes")) {
          nextGroup(s.feasible);
          ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("No")) ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
      }
    }

    // Only used if the parameter file asks for the evaluation of an
    // individual configuration.
    int &id = obj_->params.evaluateIndividual;
    if (id < 0) return;
    ImGui::PushItemWidth(ImGui::GetFontSize() * 6);
    ImGui::InputInt("Configuration", &editedId_, 0);
    if (ImGui::IsItemDeactivatedAfterEdit() && editedId_ >= 0) id = editedId_;
    if (!ImGui::IsItemActive()) editedId_ = id;
    ImGui::PopItemWidth();
    if (ImGui::Button("Previous")) step(-1);
    ImGui::SameLine();
    if (ImGui::Button("Next")) step(1);
  }

  void writePopulation(void) {
    char name[60], path[600];
    snprintf(name, sizeof(name), "pop%d.cfg.hjson", obj_->currentIndividual);
    if (!obj_->composeFilename(path, name, sizeof(path))) return;
    obj_->pdb->writePopulation(path);
    printStatusMessage("Wrote %s", path);
  }

  void nextGroup(int feasible) {
    if (feasible > 0) {
      advanceToNextGroup(obj_);
    } else {
      printStatusMessage("There is no feasible configuration yet.");
    }
  }

  void step(int count) {
    int &id = obj_->params.evaluateIndividual;
    id = neighborId(pmConfigurationIds(*obj_), id, count);
  }

  std::unique_ptr<viewer::GuiWindow> window_;
  viewer::RateLimiter limiter_;
  pmObject *obj_;
  std::string paramFilename_;
  std::string status_;

  // contents of the input fields, which differ from the parameters while the
  // user is typing
  std::vector<double> editedRates_ = std::vector<double>(pmRates().size());
  int editedId_ = 0;
};

}  // namespace

std::unique_ptr<pmGui> createPmGui(int, char *[], pmObject *obj,
                                   const char *paramFilename) {
  try {
    return std::unique_ptr<pmGui>(new PmPanel(obj, paramFilename));
  } catch (const std::runtime_error &error) {
    logWarning("createPmGui");
    logPrintf("  %s; going on without a display\n", error.what());
    return nullptr;
  }
}
