#ifndef INCdynoUser_h
#define INCdynoUser_h

/*MAKEDOC++ -- this comment causes doc++ to be run on this file */

/** @name dynoUser.h
 * @memo Header file for dyno core libraries.
 * @doc This head file includes all of the core dyno header files: 
 * <ul>
 * <li> dyno.h
 * <li> dynoGlobals.h
 * <li> dynoConstraint.h
 * <li> dynoInfluence.h
 * <li> dynoSolver.h
 * <li> dynoCollision.h
 * </ul>
 */

#ifdef D2K_INTERNAL
#include <dyno.h>
#include <dynoGlobals.h>
#include <dynoConstraint.h>
#include <dynoInfluence.h>
#include <dynoSolver.h>
#include <dynoCollision.h>
#else
#include <darwin2k/dyno.h>
#include <darwin2k/dynoGlobals.h>
#include <darwin2k/dynoConstraint.h>
#include <darwin2k/dynoInfluence.h>
#include <darwin2k/dynoSolver.h>
#include <darwin2k/dynoCollision.h>
#endif


#endif /* INCdynoUser_h */
