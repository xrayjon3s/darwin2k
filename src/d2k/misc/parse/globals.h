#ifndef INCglobals_h
#define INCglobals_h

class paramParser;

//////////////////////////////////////////////////////////////////////
//
// All of the variables in this file are system-wide globals.  They
// are parsed automatically by paramParser::parseFile().  To explicitly
// parse them, use parseGlobals() below.  (That's what paramParser::
// parseFile uses.)
//
//////////////////////////////////////////////////////////////////////

int parseGlobals(paramParser *p);

//////////////////////////////////////////////////////////////////////
//
// verbose-level flags - how much does a given chunk of code spew?
//   See synObject.h for authoritative definitions for verboseLevel
//   values.  
//
//////////////////////////////////////////////////////////////////////

extern int gldispVerboseLevel;     // GL display
extern int synIvDispVerboseLevel;  // Inventor display
extern int dynamicVerboseLevel;    // dynamic equations
extern int cfgVerboseLevel;        // general configuration stuff
extern int moduleVerboseLevel;     // modules
extern int constraintVerboseLevel; // constraints
extern int dsolveVerboseLevel;     // constraint solving using DONLP2
extern int lowDetailTubeNumSides;  // # sides in cylinder for low-detail models
extern int nullspaceVerboseLevel;  // computing matrix nullspaces
extern int ludVerboseLevel;        // LU decomposition
extern int patchVerboseLevel;      // computing contact patches
extern int intersectVerboseLevel;  // computing polygon intersections


//////////////////////////////////////////////////////////////////////
//
// debugging file i/o
//
//////////////////////////////////////////////////////////////////////
extern int patchWriteFiles;      // can cause LOTS of files to be written

//////////////////////////////////////////////////////////////////////
//
// display
//
//////////////////////////////////////////////////////////////////////

// the next three variables are handy for creating images showing
// how modules, parts, and links fit together, as they add extra
// distance between the indicated types of connections.  Values <= 0
// are not used.
extern double MECHpartConnectionDist;   
extern double MECHmoduleConnectionDist;
extern double MECHjointConnectionDist;

//////////////////////////////////////////////////////////////////////
//
// simulation stuff
//
//////////////////////////////////////////////////////////////////////
extern double simTime;           // global simulation time
extern int preventInitialPose;   // when 1, all joints start in middle

//////////////////////////////////////////////////////////////////////
//
// breakpoints - these will call a function and start spewing debugging
// output when the corresponding debug counter reaches the specified 
// number.  A value < 0 disables a breakpoint.
//
//////////////////////////////////////////////////////////////////////
extern int patchBreakpoint;    
extern int patchDebugCount;
extern int constraintDebugCount;
extern int constraintBreakpoint;

//////////////////////////////////////////////////////////////////////
//
// stuff you probably shouldn't touch unless you know what you're 
// doing (affects simulation engine)
//
//////////////////////////////////////////////////////////////////////

// contact calculations
extern int patchAverageNormals; 

// constraints
extern int constraintUseCorrections; 
extern int constraintApplyImpulses;  
extern int constraintComputeForces;  
extern int constraintUseIter;        

#endif /* INCglobals_h */
