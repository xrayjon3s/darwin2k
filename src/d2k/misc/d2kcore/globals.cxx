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

#include <systemIncs.h>
#include <synObject.h>
#include <log.h>
#include <paramParse.h>


//////////////////////////////////////////////////////////////////////
//
// Global variables
// 
//////////////////////////////////////////////////////////////////////
int gldispVerboseLevel = SO_WARNINGS;
int synIvDispVerboseLevel = SO_WARNINGS;
int dynamicVerboseLevel = SO_WARNINGS;
int cfgVerboseLevel = SO_WARNINGS;
int moduleVerboseLevel = SO_WARNINGS;
int constraintVerboseLevel = SO_WARNINGS;
int dsolveVerboseLevel = SO_WARNINGS;
int componentVerboseLevel = SO_WARNINGS;
int metricVerboseLevel = SO_WARNINGS;
int lowDetailTubeNumSides = 8; 

// constraints
int constraintUseCorrections = 1;
int constraintApplyImpulses = 1;
int constraintComputeForces = 1;
int constraintBreakpoint = -1;
int constraintDebugCount = 0;
int constraintUseIter = 0;
int constraintUseDonlp2 = 0;

int dsolveUseCorrections = 1;
int dsolveApplyImpulses = 1;
int dsolveComputeForces = 1;
int dsolveBreakpoint = -1;
int dsolveDebugCount = 0;

double simTime = 0.0;
int preventInitialPose = 0;
double jointGlobalVtol = 1e-3;  // 1 mrad/s or 1mm/s
int addDynamicJointFriction = 0;
int addStaticJointFriction = 0;
int addJointLimitConstraints = 0;
int useKinematicFriction = 1;  


// display
double MECHpartConnectionDist = -1;
double MECHmoduleConnectionDist = -1;
double MECHjointConnectionDist = -1;
int formsInitialized = 0;

// matrix stuff 
int ludVerboseLevel = SO_WARNINGS;
int svdVerboseLevel = SO_ERRORS;
int nullspaceVerboseLevel = SO_ERRORS;

// contact patch calculation
int patchVerboseLevel = SO_WARNINGS;
int patchWriteFiles = 0;      
int patchBreakpoint = -1;      
int patchAverageNormals = 2;  
int patchDebugCount;
int intersectVerboseLevel = SO_WARNINGS;


//////////////////////////////////////////////////////////////////////
//
// function for parsing global stuff
//
//////////////////////////////////////////////////////////////////////
int parseGlobals(paramParser *p) {
  int bombOnError = 0;
  int bombOnWarning = 0;

  if (p->QGET_INT(bombOnError)) {
    setBombOnError(bombOnError);
  }
  if (p->QGET_INT(bombOnWarning)) {
    setBombOnWarning(bombOnWarning);
  }
  p->QGET_INT(gldispVerboseLevel);
  p->QGET_INT(synIvDispVerboseLevel);
  p->QGET_INT(dynamicVerboseLevel);
  p->QGET_INT(cfgVerboseLevel);
  p->QGET_INT(moduleVerboseLevel);
  p->QGET_INT(constraintVerboseLevel);
  p->QGET_INT(dsolveVerboseLevel);
  p->QGET_INT(componentVerboseLevel); 
  p->QGET_INT(metricVerboseLevel); 
  p->QGET_INT(lowDetailTubeNumSides); 

  p->QGET_INT(constraintUseCorrections);
  p->QGET_INT(constraintApplyImpulses); 
  p->QGET_INT(constraintComputeForces); 
  p->QGET_INT(constraintBreakpoint);    
  p->QGET_INT(constraintUseIter);       

  p->QGET_INT(constraintUseDonlp2);       
  p->QGET_INT(dsolveUseCorrections);
  p->QGET_INT(dsolveApplyImpulses); 
  p->QGET_INT(dsolveComputeForces); 
  p->QGET_INT(dsolveBreakpoint);    
  
  p->QGET_DOUBLE(jointGlobalVtol);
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

  p->QGET_DOUBLE(MECHpartConnectionDist);
  p->QGET_DOUBLE(MECHmoduleConnectionDist);
  p->QGET_DOUBLE(MECHjointConnectionDist);
  p->QGET_INT(nullspaceVerboseLevel);
  p->QGET_INT(ludVerboseLevel);
  p->QGET_INT(svdVerboseLevel);
  p->QGET_INT(patchVerboseLevel);
  p->QGET_INT(patchWriteFiles);     
  p->QGET_INT(patchBreakpoint);     
  p->QGET_INT(patchAverageNormals); 
  p->QGET_INT(intersectVerboseLevel);
  p->QGET_INT(preventInitialPose);

  return 1;
}
