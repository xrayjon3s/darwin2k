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
//   $Id: simconfig.cxx,v 1.3 2002/03/14 17:14:06 xrayjones Exp $
//
// Change history:
//   $Log: simconfig.cxx,v $
//   Revision 1.3  2002/03/14 17:14:06  xrayjones
//   Misc stuff
//
//   Revision 1.2  2002/01/29 07:16:23  xrayjones
//   Reorganizing
//
//   Revision 1.1  2002/01/29 06:04:09  xrayjones
//   Reorganizing
//
//   Revision 1.13  2002/01/26 19:37:23  xrayjones
//   Changes for multiple modules, and updated plugin stuff
//
//   Revision 1.12  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <darwin2k.h>
#include <modules.h>
#include <metrics.h>
#include <components.h>
#include <path.h>
#include <interactivePath.h>
#include <sriController.h>
#include <roverController.h>
#include <roverController2.h>
#include <ffController.h>
#include <hexController.h>
#include <jointController.h>
#include <pidController.h>
#include <collision.h>
#include <motionPlanner.h>
#include <payload.h>
#include <reactionForce.h>
#include <terrain.h>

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

  /////////////////////////////////////////////////////////////////////
  // new metrics
  /////////////////////////////////////////////////////////////////////

  //////////////////////////////////////////////////////////////////////
  // new d2kComponents
  //////////////////////////////////////////////////////////////////////

  ADD_DB_TYPE(d2kComponent, roverController, NULL);
  ADD_DB_TYPE(d2kComponent, roverController2, NULL);
  ADD_DB_TYPE(d2kComponent, roverSequencer, NULL);
  ADD_DB_TYPE(d2kComponent, sriController, NULL);
  ADD_DB_TYPE(d2kComponent, ffController, NULL);
  ADD_DB_TYPE(d2kComponent, collisionDetector, NULL);
  ADD_DB_TYPE(d2kComponent, reactionForceCalculator, NULL);
  ADD_DB_TYPE(d2kComponent, motionPlanner, NULL);
  ADD_DB_TYPE(d2kComponent, path, NULL);
  ADD_DB_TYPE(d2kComponent, relativePath, NULL);
  ADD_DB_TYPE(d2kComponent, interactivePath, NULL);
  ADD_DB_TYPE(d2kComponent, payload, NULL);
  ADD_DB_TYPE(d2kComponent, hexController, NULL);
  ADD_DB_TYPE(d2kComponent, terrainGenerator, NULL);
  ADD_DB_TYPE(d2kComponent, terrainModel, NULL);
  ADD_DB_TYPE(d2kComponent, jointController, NULL);
  ADD_DB_TYPE(d2kComponent, pidController, NULL);
  ADD_DB_TYPE(d2kComponent, d2kDisplayHook, NULL);
  ADD_DB_TYPE(d2kComponent, tetherAnchor, NULL);

  return retval;
}
