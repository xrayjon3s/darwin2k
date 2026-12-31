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
//   $Id: builtInSynTypes.cxx,v 1.25 2003/01/16 18:55:46 xrayjones Exp $
//
// Change history:
//   $Log: builtInSynTypes.cxx,v $
//   Revision 1.25  2003/01/16 18:55:46  xrayjones
//   Added joint modules w/ 2-stage gearheads
//
//   Revision 1.24  2002/03/05 17:13:10  xrayjones
//   Misc
//
//   Revision 1.23  2002/02/02 06:58:13  xrayjones
//   *** empty log message ***
//
//   Revision 1.22  2002/01/29 06:04:08  xrayjones
//   Reorganizing
//
//   Revision 1.21  2002/01/26 19:37:23  xrayjones
//   Changes for multiple modules, and updated plugin stuff
//
//   Revision 1.20  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <darwin2k.h>
#include <configuration.h>
#include <modules.h>
#include <components.h>
#include <pmComponent.h>
#include <metrics.h>

dbClassList *moduleDBList = NULL;
dbClassList *componentDBList = NULL;
dbClassList *metricDBList = NULL;
dbClassList *d2kSimulatorDBList = NULL;
dbClassList *cfgFilterDBList = NULL;
dbClassList *d2kComponentDBList = NULL;
dbClassList *pmComponentDBList = NULL;

//////////////////////////////////////////////////////////////////////
//  void initializeModuleClasses(void)
//////////////////////////////////////////////////////////////////////
int initializeModuleClasses(void) {
  if (!createModuleDBList()) return 0;

  // bases
  ADD_DB_TYPE(module, virtualBase, NULL);
  ADD_DB_TYPE(module, fixedBase, NULL);
  ADD_DB_TYPE(module, testBase, NULL);
  ADD_DB_TYPE(module, offroadChassis, NULL);
  ADD_DB_TYPE(module, offroadChassis4WS, NULL);
  ADD_DB_TYPE(module, mechanumBase, NULL);
  ADD_DB_TYPE(module, hexapodBase, NULL);
  ADD_DB_TYPE(module, rockerBase, NULL);

  // joints
  ADD_DB_TYPE(module, elbowJoint, NULL);
  ADD_DB_TYPE(module, inlineRevolute, NULL);
  ADD_DB_TYPE(module, dualArmBase, NULL);
  ADD_DB_TYPE(module, prismaticBeam2, NULL);
  ADD_DB_TYPE(module, prismaticBeam3, NULL);
  ADD_DB_TYPE(module, bushJoint, NULL);
  ADD_DB_TYPE(module, elbowJoint2, elbowJoint2::initializeDependencyTable);
  ADD_DB_TYPE(module, offsetElbow, offsetElbow::initializeDependencyTable);
  ADD_DB_TYPE(module, offsetElbow2, offsetElbow2::initializeDependencyTable);
  ADD_DB_TYPE(module, rightAngleJoint,
              rightAngleJoint::initializeDependencyTable);
  ADD_DB_TYPE(module, rightAngleJoint2,
              rightAngleJoint2::initializeDependencyTable);
  ADD_DB_TYPE(module, inlineRevolute2,
              inlineRevolute2::initializeDependencyTable);
  ADD_DB_TYPE(module, inlineRevolute3,
              inlineRevolute3::initializeDependencyTable);
  ADD_DB_TYPE(module, prismaticBeam2M,
              prismaticBeam2M::initializeDependencyTable);
  ADD_DB_TYPE(module, prismaticBeam3M,
              prismaticBeam3M::initializeDependencyTable);
  ADD_DB_TYPE(module, prismaticTube, prismaticTube::initializeDependencyTable);
  ADD_DB_TYPE(module, scaraElbow, scaraElbow::initializeDependencyTable);
  ADD_DB_TYPE(module, scaraElbow2, NULL);
  ADD_DB_TYPE(module, driveMotor, NULL);
  ADD_DB_TYPE(module, genericJoint, genericJoint::initializeDependencyTable);
  ADD_DB_TYPE(module, tetherModule, tetherModule::initializeDependencyTable);

  // links
  ADD_DB_TYPE(module, virtualLink, NULL);
  ADD_DB_TYPE(module, virtualElbow, NULL);
  ADD_DB_TYPE(module, virtualTee, NULL);
  ADD_DB_TYPE(module, squarePrism, NULL);
  ADD_DB_TYPE(module, counterWeight, NULL);
  ADD_DB_TYPE(module, hollowTube, NULL);
  ADD_DB_TYPE(module, angledHollowTube, NULL);
  ADD_DB_TYPE(module, elbowLink, NULL);
  ADD_DB_TYPE(module, elbowLink2, NULL);
  ADD_DB_TYPE(module, rockerTube, NULL);
  ADD_DB_TYPE(module, genericLink, NULL);

  // tools
  ADD_DB_TYPE(module, palletFork, NULL);
  ADD_DB_TYPE(module, simpleTool, NULL);
  ADD_DB_TYPE(module, simpleWheel, NULL);
  ADD_DB_TYPE(module, rubberWheel, NULL);
  ADD_DB_TYPE(module, sphericalWheel, NULL);
  ADD_DB_TYPE(module, simpleFoot, NULL);
  ADD_DB_TYPE(module, rubberFoot, NULL);

  return 1;
}

//////////////////////////////////////////////////////////////////////
//  void initializeComponentList(void)
//////////////////////////////////////////////////////////////////////
int initializeComponentClasses(void) {
  if (!createComponentDBList()) return 0;

  ADD_DB_TYPE(component, rotaryActuator, NULL);
  ADD_DB_TYPE(component, linearActuator, NULL);
  ADD_DB_TYPE(component, gearBox, NULL);
  ADD_DB_TYPE(component, leadScrew, NULL);
  ADD_DB_TYPE(component, material, NULL);
  ADD_DB_TYPE(component, fileGeometry, NULL);

  return 1;
}

//////////////////////////////////////////////////////////////////////
//  void initializeMetricList(void)
//////////////////////////////////////////////////////////////////////
int initializeMetricClasses(void) {
  if (!createMetricDBList()) return 0;

  ADD_DB_TYPE(metric, pathCompletionMetric, NULL);
  ADD_DB_TYPE(metric, dynamicPathCompletionMetric, NULL);
  ADD_DB_TYPE(metric, taskCompletionMetric, NULL);
  ADD_DB_TYPE(metric, peakTorqueMetric, NULL);
  ADD_DB_TYPE(metric, peakVelocityMetric, NULL);
  ADD_DB_TYPE(metric, powerMetric, NULL);
  ADD_DB_TYPE(metric, specificPowerMetric, NULL);
  ADD_DB_TYPE(metric, rotationErrorMetric, NULL);
  ADD_DB_TYPE(metric, motorRevolutionMetric, NULL);
  ADD_DB_TYPE(metric, stabilityMetric, NULL);
  ADD_DB_TYPE(metric, timeMetric, NULL);
  ADD_DB_TYPE(metric, massMetric, NULL);
  ADD_DB_TYPE(metric, positionErrorMetric, NULL);
  ADD_DB_TYPE(metric, collisionMetric, NULL);
  ADD_DB_TYPE(metric, actuatorSaturationMetric, NULL);
  ADD_DB_TYPE(metric, continuousSaturationMetric, NULL);
  ADD_DB_TYPE(metric, linkDeflectionMetric, NULL);
  ADD_DB_TYPE(metric, structuralSafetyMetric, NULL);
  ADD_DB_TYPE(metric, wheelSlippageMetric, NULL);

  return 1;
}

//////////////////////////////////////////////////////////////////////
//  void initializeSimulatorClasses(void)
//////////////////////////////////////////////////////////////////////
int initializeD2kSimulatorClasses(void) {
  if (!createD2kSimulatorDBList()) return 0;

  // unlike metrics, modules, and components, no simulators are
  // added by default since we don't want everything to have to link
  // the simulator libraries

  return 1;
}

//////////////////////////////////////////////////////////////////////
//  void initializeFilterClasses(void)
//
//  nothing added by default
//////////////////////////////////////////////////////////////////////
int initializeCfgFilterClasses(void) {
  if (!createCfgFilterDBList()) return 0;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//  void initializeD2kComponentClasses(void)
//
//  nothing added by default
//////////////////////////////////////////////////////////////////////
int initializeD2kComponentClasses(void) {
  if (!createD2kComponentDBList()) return 0;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//  void initializePmComponentClasses(void)
//
//  nothing added by default
//////////////////////////////////////////////////////////////////////
int initializePmComponentClasses(void) {
  if (!createPmComponentDBList()) return 0;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// other functions
//
//////////////////////////////////////////////////////////////////////
int initializeDB(dbInitFunc userInitFunc) {
  int retval = 1;

  retval &= initializeComponentClasses();
  retval &= initializeModuleClasses();
  retval &= initializeMetricClasses();
  retval &= initializeCfgFilterClasses();
  retval &= initializeD2kSimulatorClasses();
  retval &= initializeD2kComponentClasses();
  retval &= initializePmComponentClasses();

  if (userInitFunc) {
    retval &= (*userInitFunc)();
  }

  if (!retval) {
    logError("initializeDB");
    logPrintf("  one or more class initializations failed (see above).\n");
  }

  retval &= theSynDB.initTypes();

  return retval;
}
