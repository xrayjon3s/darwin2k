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
// CVS ID:
//   $Id: synDisp.cxx,v 1.13 2002/01/27 17:28:57 xrayjones Exp $
//
// Change history:
//   $Log: synDisp.cxx,v $
//   Revision 1.13  2002/01/27 17:28:57  xrayjones
//   Added pathGLDisplay
//
//   Revision 1.12  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>

#include <log.h>
#include <synDB.h>
#include <synDisp.h>
#include <d2kComponent.h>
#include <paramParser.h>

DEFINE_CLASS_ID(synDisplay);
DEFINE_CLASS_ID(objDisplay);

synDisplay::synDisplay(d2kSimulator *Sim, int Xsize, int Ysize) {
  sim = Sim;
  xsize = Xsize;
  ysize = Ysize;
  objDisplays = new std::vector<objDisplay *>;
  objDisplaysDirty = 0;
  verboseLevel = SO_WARNINGS;
  displayPaths = 1;
  displayPoints = 0;
  recording = 0;
  baseFileName = "d2kAnim";
  _paused = 0;
  name = NULL;
  frameCount = 0;
  showAxes = NONE;
}

synDisplay::~synDisplay(void) {
  for (int i = 0; i < isize(*objDisplays);) {
    objDisplay *od = getObjDisplay(0);

    // this removes od from objDisplays, thus decrementing objDisplays->n
    delete od;
  }
  delete objDisplays;
}

void synDisplay::parseDisplayVariables(paramParser *p) {
  p->QGET_INT(displayPoints);
  p->QGET_INT(displayPaths);
}

void synDisplay::addObjDisplay(objDisplay *obj) {
  objDisplays->push_back(obj);
  objDisplaysDirty = 1;
}

void synDisplay::removeObjDisplay(objDisplay *obj) {
  removeValue(*objDisplays, obj);
}

// use this function to force an d2kComponent's display to be updated
// (e.g. scene graph or display list to be remade)
int synDisplay::updateObjDisplay(synObject *o) {
  objDisplay *od = getObjDisplay(od);
  if (od) {
    od->dirty = 1;
    objDisplaysDirty = 1;
  } else {
    if (verboseLevel >= SO_WARNINGS) {
      logWarning("synDisplay::updateObjDisplay");
      if (IS_OF_TYPE(o, d2kComponent, 1)) {
        d2kComponent *evc = (d2kComponent *)o;
        logPrintf("  no objDisplay found for %s %p (label = %s)\n",
                  o->className(), o, evc->label);
      } else {
        logPrintf("  no objDisplay found for %s %p (label = %s)\n",
                  o->className(), o);
      }
    }
    return 0;
  }

  return 1;
}

void synDisplay::checkObjDisplays(void) {
  if (objDisplaysDirty) {
    for (int i = 0; i < isize(*objDisplays); i++) {
      if (getObjDisplay(i)->dirty) getObjDisplay(i)->makeDisplay();
    }
    objDisplaysDirty = 0;
  }
}
