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
//   $Id: evconfig.cxx,v 1.13 2002/01/26 19:37:23 xrayjones Exp $
//
// Change history:
//   $Log: evconfig.cxx,v $
//   Revision 1.13  2002/01/26 19:37:23  xrayjones
//   Changes for multiple modules, and updated plugin stuff
//
//   Revision 1.12  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <evlocal.h>  
#pragma hdrstop

#include <synDB.h>
#include <modules.h>
#include <metrics.h>
#include <components.h>
#include <path.h>
#include <interactivePath.h>
#include <dynoSolver.h>
#include <sriController.h>
#include <roverController.h>
#include <ffController.h>
#include <hexController.h>
#include <jointController.h>
#include <pidController.h>
#include <collision.h>
#include <payload.h>
#include <reactionForce.h>
#include <terrain.h>

//////////////////////////////////////////////////////////////////////
// Add include files for each evaluator class here.
//////////////////////////////////////////////////////////////////////
#include <pathEvaluator.h>

//////////////////////////////////////////////////////////////////////
// add include files for new modules here
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
// add include files for new metrics here
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
// add include files for new components here
//////////////////////////////////////////////////////////////////////



//////////////////////////////////////////////////////////////////////
//
// evconfig gets called by evmain() to add new evaluator, module,
// metric, and component classes to their respective lists.  
// this is used later when parsing the configuration
// file to create the type of evaluator desired by the user.
//
//////////////////////////////////////////////////////////////////////

int initializeEvalDB(void) {
  int retval = 1;
 
  /////////////////////////////////////////////////////////////////////
  // new evaluators
  /////////////////////////////////////////////////////////////////////

  ADD_DB_TYPE(d2kSimulator, d2kSimulator, NULL);
  ADD_DB_TYPE(d2kSimulator, evaluator, NULL);
  ADD_DB_TYPE(d2kSimulator, pathEvaluator, NULL);

  /////////////////////////////////////////////////////////////////////
  // new metrics
  /////////////////////////////////////////////////////////////////////

  //////////////////////////////////////////////////////////////////////
  // new d2kComponents
  //////////////////////////////////////////////////////////////////////

  ADD_DB_TYPE(d2kComponent, roverController, NULL);
  ADD_DB_TYPE(d2kComponent, sriController, NULL);
  ADD_DB_TYPE(d2kComponent, ffController, NULL);
  ADD_DB_TYPE(d2kComponent, collisionDetector, NULL);
  ADD_DB_TYPE(d2kComponent, reactionForceCalculator, NULL);
  ADD_DB_TYPE(d2kComponent, path, NULL); 
  ADD_DB_TYPE(d2kComponent, relativePath, NULL);
  ADD_DB_TYPE(d2kComponent, interactivePath, NULL);
  ADD_DB_TYPE(d2kComponent, payload, NULL);
  ADD_DB_TYPE(d2kComponent, hexController, NULL);
  ADD_DB_TYPE(d2kComponent, terrainGenerator, NULL);
  ADD_DB_TYPE(d2kComponent, terrainModel, NULL);
  ADD_DB_TYPE(d2kComponent, jointController, NULL);
  ADD_DB_TYPE(d2kComponent, pidController, NULL);

  //////////////////////////////////////////////////////////////////////
  // user objects
  //////////////////////////////////////////////////////////////////////

#if 0
  if (!(retval &= initializeUserEvalDB())) {
    logError("initializeEvalDB");
    logPrintf("  initializeUserEvalDB failed.\n");
  }
#endif

  return retval;
}



