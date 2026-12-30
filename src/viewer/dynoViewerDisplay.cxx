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
#include <systemIncs.h>
#include <dynoGlobals.h>
#include <dyno.h>
#include <dynoCollision.h>
#include <paramParser.h>

#include <dynoViewerDisplay.h>

#include <stdexcept>

#include <imgui.h>

#include <sceneAdapter.h>

DEFINE_CLASS_ID(dynoViewerDisplay);

dynoViewerDisplay::dynoViewerDisplay(dynamicSystem *Ds, paramParser *parser) {
  ds = Ds;
  name = "Darwin2K dynamics";
  viewer::SceneSettings settings;
  if (parser && parser->pushContext("dynoGLDisplay")) {
    parseDisplayVariables(parser);
    viewer::readSceneSettings(parser, &settings);
    parser->popContext();
  }
  view.reset(new viewer::SceneViewer(name, settings));
  view->imageName = "dyno";
  xsize = settings.xsize;
  ysize = settings.ysize;
  view->addSection("Mechanisms", [this] { drawMechanisms(); });
}

void dynoViewerDisplay::addMechanism(mechanism *mech, enum axesDisplayType) {
  for (int i = 0; i < mech->numLinks(); i++) {
    class link *l = mech->getLink(i);
    // This display has always shown the detailed polyhedra, if there are any.
    viewer::SceneSettings settings = view->settings;
    settings.useLowDetail = true;
    meshes[mech].push_back(view->addMesh(viewer::linkMesh(*l, settings),
                                         [l] { return viewer::linkPose(*l); }));
  }
}

void dynoViewerDisplay::removeMech(mechanism *mech) {
  for (int id : meshes[mech]) view->removeMesh(id);
  meshes.erase(mech);
}

void dynoViewerDisplay::drawMechanisms(void) {
  for (int i = 0; i < ds->numMechs(); i++) {
    mechanism *m = ds->getMech(i);
    ImGui::Text("%d: %d links, %d joints, %d DOFs", i, m->numLinks(),
                m->numJoints(), m->numDOFs);
  }
}

void dynoViewerDisplay::drawScene(void) { view->draw(); }

int dynoViewerDisplay::updateDisplay(void) {
  // Programs can set these members directly.
  if ((_paused != 0) != view->control.paused()) {
    view->control.setPaused(_paused != 0);
  }
  view->recording = recording != 0;
  bool goOn = view->update(ds->currentTime());
  _paused = view->control.paused();
  recording = view->recording;
  frameCount = view->nextFrame;
  return !goOn;
}

int dynoViewerDisplay::paused(void) { return view->control.paused(); }

int dynoViewerDisplay::setSize(int x, int y) {
  view->settings.xsize = xsize = x;
  view->settings.ysize = ysize = y;
  view->resetSize();
  return 1;
}

void dynoViewerDisplay::renderFramesToFiles(const char *baseName) {
  view->imageName = baseName;
  view->nextFrame = frameCount = 0;
  recording = 1;
}

void dynoViewerDisplay::stopFileRendering(void) { recording = 0; }

int dynoViewerDisplay::saveFrame(const char *filename, int saveRange) {
  return view->saveImage(filename ? filename : "", saveRange != 0);
}

void dynoViewerDisplay::printViewpoint(FILE *) { viewer::printView(*view); }

void dynoViewerDisplay::viewAll(void) { view->viewAll(); }

dynoDisplay *initDisplay(dynamicSystem *ds, paramParser *parser) {
  dynoViewerDisplay *display;
  try {
    display = new dynoViewerDisplay(ds, parser);
  } catch (const std::runtime_error &error) {
    logError("initDisplay");
    logPrintf("  %s\n", error.what());
    exit(-1);
  }

  for (int i = 0; i < ds->numMechs(); i++) {
    display->addMechanism(ds->getMech(i));
  }
  for (int i = 0; i < ds->numObjects(); i++) {
    dynoObject *obj = ds->getObject(i);
    if (!IS_OF_TYPE(obj, dynoContactor, 1)) continue;
    dynoCollisionDetector *cd = ((dynoContactor *)obj)->cd.get();
    for (int j = 0; j < isize(cd->obstacles); j++) {
      viewer::addObstacle(cd->getObstacle(j), display->view.get());
    }
  }
  display->updateDisplay();
  return display;
}
