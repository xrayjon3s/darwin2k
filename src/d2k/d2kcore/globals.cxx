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
//   $Id: globals.cxx,v 1.1 2002/01/29 04:27:59 xrayjones Exp $
//
// Change history:
//   $Log: globals.cxx,v $
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.10  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <dynoGlobals.h>
#include <synObject.h>
#include <log.h>
#include <paramParser.h>

//////////////////////////////////////////////////////////////////////
//
// Global variables
//
//////////////////////////////////////////////////////////////////////
thread_local int gldispVerboseLevel = SO_WARNINGS;
thread_local int synIvDispVerboseLevel = SO_WARNINGS;
thread_local int cfgVerboseLevel = SO_WARNINGS;
thread_local int moduleVerboseLevel = SO_WARNINGS;
thread_local int componentVerboseLevel = SO_WARNINGS;
thread_local int metricVerboseLevel = SO_WARNINGS;

thread_local double simTime = 0.0;
thread_local int preventInitialPose = 0;
thread_local double jointGlobalVtol = 1e-3;  // 1 mrad/s or 1mm/s
thread_local int addDynamicJointFriction = 1;
thread_local int addStaticJointFriction = 1;
thread_local int addJointLimitConstraints = 0;
thread_local int useKinematicFriction = 0;
thread_local int useSVDforSRI = 0;

// display

//////////////////////////////////////////////////////////////////////
//
// function for parsing global stuff
//
//////////////////////////////////////////////////////////////////////
int d2kParseFile(paramParser *p, const char *filename) {
  if (!p->parseFile(filename)) {
    logError("d2kParseFile");
    logPrintf("  failed to parse file %s\n", filename);
    return 0;
  }
  if (!parseGlobals(p)) {
    logError("d2kParseFile");
    logPrintf("  couldn't parse dyno globals in file %s\n", filename);
    return 0;
  }
  p->QGET_INT(gldispVerboseLevel);
  p->QGET_INT(synIvDispVerboseLevel);
  p->QGET_INT(cfgVerboseLevel);
  p->QGET_INT(moduleVerboseLevel);
  p->QGET_INT(componentVerboseLevel);
  p->QGET_INT(metricVerboseLevel);

  if (p->QGET_INT(addDynamicJointFriction)) {
    logPrintf("addDynamicJointFriction = %d\n", addDynamicJointFriction);
  }
  if (p->QGET_INT(addStaticJointFriction)) {
    logPrintf("addStaticJointFriction = %d\n", addStaticJointFriction);
  }
  if (p->QGET_INT(addJointLimitConstraints)) {
    logPrintf("addJointLimitConstraints = %d\n", addJointLimitConstraints);
  }
  if (p->QGET_INT(useKinematicFriction)) {
    logPrintf("useKinematicFriction = %d\n", useKinematicFriction);
  }

  p->QGET_INT(preventInitialPose);
  if (p->QGET_INT(useSVDforSRI)) {
    logPrintf("useSVDforSRI = %d\n", useSVDforSRI);
  }

  return 1;
}
