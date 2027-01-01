#ifndef INCddglobals_h
#define INCddglobals_h

/*MAKEDOC++ */
#ifdef D2K_INTERNAL
#include <paramParser.h>
#else
#include <darwin2k/paramParser.h>
#endif

/** @name ddglobals.h
 * @memo Miscellaneous globals shared between dyno and darwin2k.
 * @doc These variables are read by parseDDGlobals, which in turn
 * is called by parseDynoGlobals().
 */

//@{

/// amount of debugging output in findNullspace()
extern thread_local int nullspaceVerboseLevel;

/// amount of debugging output in LU decomposition code
extern thread_local int ludVerboseLevel;

/// amount of debugging output in SVD code
extern thread_local int svdVerboseLevel;

/// Parses global variables shared between dyno and darwin2k
int parseDDGlobals(paramParser *p);

//@}

#endif /* INCddglobals_h */
