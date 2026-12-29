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
//   $Id: dynoDisp.cxx,v 1.3 2001/12/13 18:26:38 xrayjones Exp $
//
// Change history:
//   $Log: dynoDisp.cxx,v $
//   Revision 1.3  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <systemIncs.h>
#include <dynoGlobals.h>

#include <log.h>
#include <dynoDisp.h>
#include <paramParser.h>

DEFINE_CLASS_ID(dynoDisplay);
DEFINE_CLASS_ID(objDisplay);

dynoDisplay::dynoDisplay(int Xsize, int Ysize) {
  xsize = Xsize;
  ysize = Ysize;
  objDisplays = new std::vector<objDisplay *>;
  objDisplaysDirty = 0;
  verboseLevel = SO_WARNINGS;
  displayPaths = displayPoints = 0;
  recording = 0;
  baseFileName = "dynoAnim";
  _paused = 0;
  name = NULL;
  frameCount = 0;
  showAxes = NONE;
}

dynoDisplay::~dynoDisplay(void) {
  for (int i = isize(*objDisplays) - 1; i >= 0; i--) {
    objDisplay *od = getObjDisplay(i);
    removeObjDisplay(od);
    delete od;
  }
  delete objDisplays;
}

void dynoDisplay::parseDisplayVariables(paramParser *p) {
  p->QGET_INT(displayPoints);
  p->QGET_INT(displayPaths);
}

void dynoDisplay::addObjDisplay(objDisplay *obj) {
  objDisplays->push_back(obj);
  objDisplaysDirty = 1;
}

void dynoDisplay::removeObjDisplay(objDisplay *obj) {
  removeValue(*objDisplays, obj);
}

int dynoDisplay::updateObjDisplay(synObject *o) {
  objDisplay *od = getObjDisplay(od);
  if (od) {
    od->dirty = 1;
    objDisplaysDirty = 1;
  } else {
    if (verboseLevel >= SO_WARNINGS) {
      logWarning("dynoDisplay::updateObjDisplay");
      logPrintf("  no objDisplay found for %s %p (label = %s)\n",
                o->className(), o);
    }
    return 0;
  }

  return 1;
}

void dynoDisplay::checkObjDisplays(void) {
  if (objDisplaysDirty) {
    for (int i = 0; i < isize(*objDisplays); i++) {
      if (getObjDisplay(i)->dirty) getObjDisplay(i)->makeDisplay();
    }
    objDisplaysDirty = 0;
  }
}
