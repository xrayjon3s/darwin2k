#ifndef INCdynoGlobals_h
#define INCdynoGlobals_h

#ifdef D2K_INTERNAL
#include <paramParser.h>
#else
#include <darwin2k/paramParser.h>
#endif

extern thread_local int mechVerboseLevel;
extern thread_local int dynamicVerboseLevel;     // dynamic equations
extern thread_local int constraintVerboseLevel;  // constraints
extern thread_local int svalVerboseLevel;
extern thread_local int solverVerboseLevel;
extern thread_local int dsVerboseLevel;  // for dynamicSystems
extern thread_local int collisionVerboseLevel;
extern thread_local double dynoJointVelTol;
extern thread_local int useFeatherstone;
extern thread_local int useFeatherstoneConstraints;
extern thread_local int featherstoneBreakpoint;

//////////////////////////////////////////////////////////////////////
//
// breakpoints - these will call a function and start spewing debugging
// output when the corresponding debug counter reaches the specified
// number.  A value < 0 disables a breakpoint.
//
//////////////////////////////////////////////////////////////////////
extern thread_local int constraintDebugCount;
extern thread_local int constraintBreakpoint;

extern thread_local int intersectVerboseLevel;
extern thread_local int patchVerboseLevel;
extern thread_local int patchDebugCount;
extern thread_local int patchBreakpoint;
extern thread_local int patchWriteFiles;
extern thread_local int patchAverageNormals;

// constraints
extern thread_local int constraintUseCorrections;
extern thread_local int constraintApplyImpulses;
extern thread_local int constraintComputeForces;
extern thread_local int constraintUseIter;

// the next three variables are handy for creating images showing
// how modules, parts, and links fit together, as they add extra
// distance between the indicated types of connections.  Values <= 0
// are not used.
extern thread_local double MECHpartConnectionDist;
extern thread_local double MECHmoduleConnectionDist;
extern thread_local double MECHjointConnectionDist;

extern thread_local int addDisplayPolys;

int parseGlobals(paramParser *p);

#endif /* INCdynoGlobals_h */
