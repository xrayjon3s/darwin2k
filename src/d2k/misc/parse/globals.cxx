#include <systemIncs.h>
#include <synObject.h>
#include <log.h>
#include <paramParse.h>
#include <globals.h>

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
int lowDetailTubeNumSides = 8; 

// constraints
int constraintUseCorrections = 1;
int constraintApplyImpulses = 1;
int constraintComputeForces = 1;
int constraintBreakpoint = -1;
int constraintDebugCount = 0;
int constraintUseIter = 0;

double simTime = 0.0;
int preventInitialPose = 0;

// display
double MECHpartConnectionDist = -1;
double MECHmoduleConnectionDist = -1;
double MECHjointConnectionDist = -1;

// matrix stuff 
int nullspaceVerboseLevel = SO_WARNINGS;
int ludVerboseLevel = SO_WARNINGS;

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
  p->QGET_INT(gldispVerboseLevel);
  p->QGET_INT(synIvDispVerboseLevel);
  p->QGET_INT(dynamicVerboseLevel);
  p->QGET_INT(cfgVerboseLevel);
  p->QGET_INT(moduleVerboseLevel);
  p->QGET_INT(constraintVerboseLevel);
  p->QGET_INT(dsolveVerboseLevel);
  p->QGET_INT(lowDetailTubeNumSides); 
  p->QGET_INT(constraintUseCorrections);
  p->QGET_INT(constraintApplyImpulses); 
  p->QGET_INT(constraintComputeForces); 
  p->QGET_INT(constraintBreakpoint);    
  p->QGET_INT(constraintUseIter);       
  p->QGET_DOUBLE(MECHpartConnectionDist);
  p->QGET_DOUBLE(MECHmoduleConnectionDist);
  p->QGET_DOUBLE(MECHjointConnectionDist);
  p->QGET_INT(nullspaceVerboseLevel);
  p->QGET_INT(ludVerboseLevel);
  p->QGET_INT(patchVerboseLevel);
  p->QGET_INT(patchWriteFiles);     
  p->QGET_INT(patchBreakpoint);     
  p->QGET_INT(patchAverageNormals); 
  p->QGET_INT(intersectVerboseLevel);
  p->QGET_INT(preventInitialPose);
}
