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
#include <pmGui.h>

#include <stdarg.h>

#include <string>

#include <globals.h>
#include <log.h>
#include <pm.h>

static std::unique_ptr<pmGui> theGui;

// Handling an event can print a status message, so updates could nest.
static void updateGui(void) {
  static bool updating = false;
  if (!theGui || updating) return;
  updating = true;
  theGui->update();
  updating = false;
}

void initDisplay(int argc, char *argv[], pmObject *obj,
                 const char *paramFilename) {
  if (!obj->params.useDisplay) return;
  theGui = createPmGui(argc, argv, obj, paramFilename);
}

void checkDisplay(void) { updateGui(); }

void clearStatusBar(void) {
  if (theGui) theGui->showStatus("");
  updateGui();
}

void printStatusMessage(const char *fmt, ...) {
  char message[4000];
  va_list args;

  va_start(args, fmt);
  vsnprintf(message, sizeof(message), fmt, args);
  va_end(args);
  logPrintf("%s\n", message);
  fflush(stdout);
  if (logFP) fflush(logFP);

  if (theGui) {
    std::string line(message);
    while (!line.empty() && line.back() == '\n') line.pop_back();
    theGui->showStatus(line.c_str());
    updateGui();
  }
}
