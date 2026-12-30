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
#include <paramParser.h>

#include <glDisplayHook.h>

#include <logBuffer.h>
#include <synViewerDisplay.h>

DEFINE_CLASS_ID(glDisplayHook);

int glDisplayHook::readParams(paramParser *p) {
  d2kDisplayHook::readParams(p);
  p->QGET_INT(recordFrames);
  p->QGET_INT(startingFrame);
  const char *name;
  if (p->getString("animBaseName", name, 1)) animBaseName = name;

  // Some evaluators read parameters again while the window is open.
  if (display) {
    display->parseDisplayVariables(p);
    display->resetViewpoint();
    if (recordFrames) {
      display->renderFramesToFiles(animBaseName.c_str(), startingFrame);
    }
  }
  return 1;
}

int glDisplayHook::init(std::vector<configuration *> *) {
  cleanup();
  theSynDisplay = initDisplay(sim, &sim->cfgs, &theSimParser);
  display = static_cast<synViewerDisplay *>(theSynDisplay);
  if (recordFrames) {
    logPrintf("Recording frames: basename = %s starting frame = %d\n",
              animBaseName.c_str(), startingFrame);
    display->renderFramesToFiles(animBaseName.c_str(), startingFrame);
  }
  setPauseState(startPaused);
  return 1;
}

int glDisplayHook::update(int &violated) {
  violated = 0;
  if (!display) return 1;
  display->updateDisplay();
  violated = display->view->control.quitRequested();
  return 1;
}

void glDisplayHook::setPauseState(int paused) {
  if (display) display->_paused = paused;
}

int glDisplayHook::getPauseState(void) {
  return display ? display->_paused : 0;
}

int glDisplayHook::cleanup(void) {
  if (!display) return 1;
  if (theSynDisplay == display) theSynDisplay = NULL;
  delete display;
  display = NULL;
  return 1;
}

extern "C" {
// Parameter files name this function for lookup at run time.
int glDisplayInit(void) {
  viewer::sharedLog();
  ADD_DB_TYPE(d2kComponent, glDisplayHook, NULL);
  return 1;
}
}
