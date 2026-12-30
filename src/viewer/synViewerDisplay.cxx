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

#define D2K_INTERNAL
#include <globals.h>
#include <dynoUser.h>
#include <darwin2k.h>
#include <metric.h>
#include <paramParser.h>
#include <path.h>

#include <synViewerDisplay.h>

#include <algorithm>
#include <stdexcept>

#include <imgui.h>

#include <sceneAdapter.h>

using viewer::LineSet;
using viewer::Vec3;
using viewer::operator+;
using viewer::operator*;

DEFINE_CLASS_ID(synViewerDisplay);

static viewer::SceneSettings readSettings(paramParser *parser) {
  viewer::SceneSettings settings;
  if (parser) viewer::readSceneSettings(parser, &settings);
  return settings;
}

synViewerDisplay::synViewerDisplay(d2kSimulator *Sim, const char *Name,
                                   paramParser *parser)
    : synDisplay(Sim) {
  name = Name ? Name : "Darwin2K";
  if (parser) synDisplay::parseDisplayVariables(parser);
  view.reset(new viewer::SceneViewer(name, readSettings(parser)));
  xsize = view->settings.xsize;
  ysize = view->settings.ysize;
  addPanelSections();
}

void synViewerDisplay::addPanelSections(void) {
  view->addSection("Configuration", [this] { drawConfigurations(); });
  if (sim && IS_OF_TYPE(sim, evaluator, 1)) {
    view->addSection("Metrics", [this] { drawMetrics(); });
  }
  if (sim) {
    view->addSection("Display", [this] {
      bool paths = displayPaths != 0;
      if (ImGui::Checkbox("Paths", &paths)) displayPaths = paths;
      ImGui::Checkbox("Connection forces",
                      &view->settings.displayConnectionForces);
    });
  }
  view->addLines(
      [this](LineSet *lines) {
        if (view->settings.displayConnectionForces) addForceLines(lines);
      },
      true);
}

void synViewerDisplay::addCfg(configuration *cfg, enum axesDisplayType) {
  if (cfgs.empty()) {
    class link *base = cfg->mech->root;
    view->setBase([base] { return viewer::linkPose(*base); });
  }
  cfgs.push_back(cfg);

  mechanism *mech = cfg->mech;
  for (int i = 0; i < mech->numLinks(); i++) {
    class link *l = mech->getLink(i);
    cfgMeshes[cfg].push_back(
        view->addMesh(viewer::linkMesh(*l, view->settings),
                      [l] { return viewer::linkPose(*l); }));
  }
  cfgInfo[cfg] = {cfg->id, mech->numLinks(), mech->numJoints(), cfg->numDOFs,
                  cfg->computeMass()};
}

void synViewerDisplay::removeCfg(configuration *cfg) {
  if (!cfgs.empty() && getCfg(0) == cfg) view->setBase(nullptr);
  removeValue(cfgs, cfg);
  for (int id : cfgMeshes[cfg]) view->removeMesh(id);
  cfgMeshes.erase(cfg);
  cfgInfo.erase(cfg);
}

void synViewerDisplay::addPayload(payload *p) {
  if (!p->l) return;
  view->addMesh(viewer::linkMesh(*p->l, view->settings),
                [p] { return viewer::linkPose(*p->l); });
}

// Shows the path as a line, with a short one along the z axis of each point.
void synViewerDisplay::addPath(path *p) {
  view->addLines([this, p](LineSet *lines) {
    if (!displayPaths || !p->active) return;
    triple last;
    for (int i = 0; i < p->np; i++) {
      triple t;
      quaternion q;
      p->getPoint(i, t, q);
      triple tip = t + (q * triple(0, 0, 0.1) * ~q);
      lines->add(viewer::toVec3(t), viewer::toVec3(tip), {1, 1, 1});
      if (i > 0) {
        lines->add(viewer::toVec3(last), viewer::toVec3(t), {0.2, 1, 0.2});
      }
      last = t;
    }
  });
}

// Shows forces in red and moments in green.
void synViewerDisplay::addForceLines(LineSet *lines) {
  const Vec3 red = {1, 0.2, 0.2}, green = {0.2, 1, 0.2};
  const viewer::SceneSettings &s = view->settings;
  for (int i = 0; i < isize(cfgs); i++) {
    mechanism *mech = getCfg(i)->mech;
    for (int j = 0; j < mech->numLinks(); j++) {
      class link *l = mech->getLink(j);
      for (int k = 0; k < l->numParts(); k++) {
        part *p = l->getPart(k);
        for (int m = 0; m < p->numConnectors(); m++) {
          connector *c = p->getConnector(m);
          connection *cn = c->getConnection();
          if (c == p->parentConnector || !cn) continue;
          Vec3 pos = viewer::toVec3(c->computePosition());
          lines->add(pos, pos + s.forceScale * viewer::toVec3(cn->fc), red);
          lines->add(pos, pos + s.momentScale * viewer::toVec3(cn->nc), green);
        }
      }
    }
  }
}

void synViewerDisplay::drawConfigurations(void) {
  for (const auto &entry : cfgInfo) {
    const CfgInfo &info = entry.second;
    ImGui::Text("ID %d: %d DOFs", info.id, info.dofs);
    ImGui::Text("%d links, %d joints, %.2f kg", info.links, info.joints,
                info.mass);
  }
}

void synViewerDisplay::drawMetrics(void) {
  evaluator *ev = (evaluator *)sim;
  for (int i = 0; i < isize(ev->metrics); i++) {
    metric *m = ev->getMetric(i);
    if (!m->isStateDependent()) continue;
    stateDependentMetric *sdm = (stateDependentMetric *)m;
    double value = sdm->len > 0 ? sdm->val[sdm->len - 1] : 0;
    double range = sdm->highLimit - sdm->lowLimit;
    double fraction = range != 0 ? (value - sdm->lowLimit) / range : 0;
    char text[40];
    snprintf(text, sizeof(text), "%.4g", value);
    ImGui::TextUnformatted(sdm->className());
    ImGui::ProgressBar(static_cast<float>(std::clamp(fraction, 0.0, 1.0)),
                       ImVec2(-1, 0), text);
  }
}

void synViewerDisplay::drawScene(void) { view->draw(); }

void synViewerDisplay::updateDisplay(void) {
  // Programs can set these members directly.
  if ((_paused != 0) != view->control.paused()) {
    view->control.setPaused(_paused != 0);
  }
  view->recording = recording != 0;
  view->update(sim && sim->ds ? sim->ds->currentTime() : 0);
  _paused = view->control.paused();
  recording = view->recording;
  frameCount = view->nextFrame;
}

void synViewerDisplay::mainLoop(void) { view->run(); }

int synViewerDisplay::paused(void) { return view->control.paused(); }

int synViewerDisplay::setSize(int x, int y) {
  view->settings.xsize = xsize = x;
  view->settings.ysize = ysize = y;
  view->resetSize();
  return 1;
}

void synViewerDisplay::resetViewpoint(void) { view->resetView(); }

void synViewerDisplay::renderFramesToFiles(const char *baseName,
                                           int startingFrame) {
  view->imageName = baseName;
  view->nextFrame = frameCount = startingFrame;
  recording = 1;
}

void synViewerDisplay::stopFileRendering(void) { recording = 0; }

int synViewerDisplay::saveFrame(const char *filename, int saveRange) {
  return view->saveImage(filename ? filename : "", saveRange != 0);
}

void synViewerDisplay::printViewpoint(FILE *) { viewer::printView(*view); }

void synViewerDisplay::parseDisplayVariables(paramParser *p) {
  synDisplay::parseDisplayVariables(p);
  viewer::readSceneSettings(p, &view->settings);
  if (view->settings.xsize != xsize || view->settings.ysize != ysize) {
    setSize(view->settings.xsize, view->settings.ysize);
  }
}

void synViewerDisplay::viewAll(void) { view->viewAll(); }

static void addObstacles(dynamicSystem *ds, viewer::SceneViewer *view) {
  for (int i = 0; i < ds->numObjects(); i++) {
    dynoObject *obj = ds->getObject(i);
    if (!IS_OF_TYPE(obj, dynoContactor, 1)) continue;
    dynoCollisionDetector *cd = ((dynoContactor *)obj)->cd.get();
    for (int j = 0; j < isize(cd->obstacles); j++) {
      viewer::addObstacle(cd->getObstacle(j), view);
    }
    break;
  }
}

synDisplay *initDisplay(d2kSimulator *sim, std::vector<configuration *> *cfgs,
                        paramParser *parser, const char *name) {
  bool hasContext = parser && parser->pushContext("synGLDisplay");
  synViewerDisplay *display;
  try {
    display = new synViewerDisplay(sim, name, hasContext ? parser : NULL);
  } catch (const std::runtime_error &error) {
    logError("initDisplay");
    logPrintf("  %s\n", error.what());
    exit(-1);
  }
  if (hasContext) parser->popContext();

  for (configuration *cfg : *cfgs) display->addCfg(cfg);
  if (sim) {
    for (int i = 0; i < isize(sim->d2kComponents); i++) {
      createObjDisplay(sim->getComponent(i), display);
    }
    if (sim->ds) addObstacles(sim->ds, display->view.get());
  }
  display->updateDisplay();
  return display;
}

int createObjDisplay(synObject *c, synDisplay *d) {
  synViewerDisplay *display = (synViewerDisplay *)d;
  if (IS_OF_TYPE(c, payload, 1)) {
    display->addPayload((payload *)c);
    return 1;
  }
  if (IS_OF_TYPE(c, path, 1)) {
    display->addPath((path *)c);
    return 1;
  }
  return 0;
}
