#ifndef INCddglobals_h
#define INCddglobals_h

/*MAKEDOC++ */
#ifdef D2K_INTERNAL
# include <paramParser.h>
#else
# include <darwin2k/paramParser.h>
#endif

/** @name ddglobals.h
 * @memo Miscellaneous globals shared between dyno and darwin2k.
 * @doc These variables are read by parseDDGlobals, which in turn
 * is called by parseDynoGlobals().
 */

//@{

/// amount of debugging output in findNullspace()
extern int nullspaceVerboseLevel;  

/// amount of debugging output in LU decomposition code
extern int ludVerboseLevel;        

/// amount of debugging output in SVD code
extern int svdVerboseLevel;        

/** Order in which to try different SVD algorithms.
 * Sigh.  This shouldn't be necessary, but I have yet to find (or write, 
 * but I don't want to go there) truly stable SVD code in C or C++ that
 * doesn't require a heap of extra code to support it.  dyno currently
 * uses two separate SVD algorithms, as each one seems to have its own 
 * failure conditions.  svdTryOrder determines which algorithm is used
 * as the default; the other is used only when the default method fails
 * to converge.  If you're getting incorrect behaviour out of SVD or are
 * seeing error/warning messages about SVD failing, you can try setting
 * this variable to 1 (default is 0).  Good luck--you may need it.
 */
extern int svdTryOrder;            

/// Parses global variables shared between dyno and darwin2k
int parseDDGlobals(paramParser *p);

//@}

#endif /* INCddglobals_h */
