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
//   $Id: dynoGlobals.cxx,v 1.23 2003/02/12 01:04:44 xrayjones Exp $
//
// Change history:
//   $Log: dynoGlobals.cxx,v $
//   Revision 1.23  2003/02/12 01:04:44  xrayjones
//   Added dependent include files
//
//   Revision 1.22  2002/03/05 04:03:22  xrayjones
//   Featherstone constraints seem to be working.  Woo!
//
//   Revision 1.21  2002/03/04 15:44:20  xrayjones
//   Featherstone stuff
//
//   Revision 1.20  2002/02/27 06:11:22  xrayjones
//   argh
//
//   Revision 1.19  2002/02/11 05:56:37  xrayjones
//   Working on Featherstone stuff
//
//   Revision 1.18  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <synObject.h>
#include <dynoGlobals.h>

//////////////////////////////////////////////////////////////////////
//
// Global variables
//
//////////////////////////////////////////////////////////////////////
thread_local int dynamicVerboseLevel = SO_ERRORS;
thread_local int constraintVerboseLevel = SO_ERRORS;
thread_local int svalVerboseLevel = SO_WARNINGS;
thread_local int solverVerboseLevel = SO_WARNINGS;
thread_local int dsVerboseLevel = SO_WARNINGS;
thread_local int collisionVerboseLevel = SO_WARNINGS;

thread_local int featherstoneBreakpoint = -1;
thread_local int useFeatherstone = 0;
thread_local int useFeatherstoneConstraints = 0;

thread_local int intersectVerboseLevel = SO_ERRORS;
thread_local int patchVerboseLevel = SO_WARNINGS;
thread_local int patchAverageNormals = 2;
thread_local int patchDebugCount = 0;
thread_local int patchBreakpoint = -1;
thread_local int patchWriteFiles = 0;

thread_local double dynoJointVelTol = 1e-2;

// constraints
thread_local int constraintUseCorrections = 1;
thread_local int constraintApplyImpulses = 1;
thread_local int constraintComputeForces = 1;
thread_local int constraintBreakpoint = -1;
thread_local int constraintDebugCount = 0;
thread_local int constraintUseIter = 0;

// display
thread_local double MECHpartConnectionDist = -1;
thread_local double MECHmoduleConnectionDist = -1;
thread_local double MECHjointConnectionDist = -1;
thread_local int mechVerboseLevel = SO_WARNINGS;
thread_local int addDisplayPolys = 1;

//////////////////////////////////////////////////////////////////////
//
// function for parsing global stuff
//
//////////////////////////////////////////////////////////////////////
int parseGlobals(paramParser *p) {
  p->QGET_INT(intersectVerboseLevel);
  p->QGET_INT(dsVerboseLevel);
  p->QGET_INT(patchVerboseLevel);
  p->QGET_INT(patchBreakpoint);
  p->QGET_INT(patchWriteFiles);
  p->QGET_INT(patchAverageNormals);
  p->QGET_INT(svalVerboseLevel);
  p->QGET_INT(dynamicVerboseLevel);
  p->QGET_INT(constraintVerboseLevel);
  p->QGET_INT(solverVerboseLevel);
  p->QGET_INT(collisionVerboseLevel);

  p->QGET_INT(constraintUseCorrections);
  p->QGET_INT(constraintApplyImpulses);
  p->QGET_INT(constraintComputeForces);
  p->QGET_INT(constraintBreakpoint);
  p->QGET_INT(constraintUseIter);

  p->QGET_QUANTITY(MECHpartConnectionDist, "m");
  p->QGET_QUANTITY(MECHmoduleConnectionDist, "m");
  p->QGET_QUANTITY(MECHjointConnectionDist, "m");
  p->QGET_INT(mechVerboseLevel);

  p->QGET_INT(useFeatherstone);
  if (useFeatherstone) useFeatherstoneConstraints = 1;

  p->QGET_INT(featherstoneBreakpoint);

  p->QGET_DOUBLE(dynoJointVelTol);

  p->QGET_INT(addDisplayPolys);

  return 1;
}
