#ifndef INCdynoGlobals_h
#define INCdynoGlobals_h

class paramParser;

extern int mechVerboseLevel;
extern int dynamicVerboseLevel;    // dynamic equations
extern int constraintVerboseLevel; // constraints
extern int dsolveVerboseLevel; 
extern int svalVerboseLevel;
extern int solverVerboseLevel;
extern int dsVerboseLevel;  // for dynamicSystems
extern int collisionVerboseLevel;
extern double dynoJointVelTol;
extern int linkNumCells;              // # cells to use in computing inertia

//////////////////////////////////////////////////////////////////////
//
// breakpoints - these will call a function and start spewing debugging
// output when the corresponding debug counter reaches the specified 
// number.  A value < 0 disables a breakpoint.
//
//////////////////////////////////////////////////////////////////////
extern int constraintDebugCount;
extern int constraintBreakpoint;

extern int intersectVerboseLevel;
extern int patchVerboseLevel;
extern int patchDebugCount;
extern int patchBreakpoint;
extern int patchWriteFiles;
extern int patchAverageNormals;
// constraints
extern int constraintUseCorrections; 
extern int constraintApplyImpulses;  
extern int constraintComputeForces;  
extern int constraintUseIter;        
extern int constraintUseDonlp2;

extern int dsolveVerboseLevel;
extern int dsolveUseCorrections;
extern int dsolveApplyImpulses;
extern int dsolveComputeForces;
extern int dsolveBreakpoint;
extern int dsolveDebugCount;

// the next three variables are handy for creating images showing
// how modules, parts, and links fit together, as they add extra
// distance between the indicated types of connections.  Values <= 0
// are not used.
extern double MECHpartConnectionDist;   
extern double MECHmoduleConnectionDist;
extern double MECHjointConnectionDist;

extern int addDisplayPolys;  

int parseGlobals(paramParser *p);


#endif /* INCdynoGlobals_h */
