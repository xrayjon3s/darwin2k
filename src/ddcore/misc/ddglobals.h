#ifndef INCddglobals_h
#define INCddglobals_h

/*MAKEDOC++ */

class paramParser;

extern int nullspaceVerboseLevel;  // computing matrix nullspaces
extern int ludVerboseLevel;        // LU decomposition
extern int svdVerboseLevel;        // singular value decomposition

int parseDDGlobals(paramParser *p);

#endif /* INCddglobals_h */
