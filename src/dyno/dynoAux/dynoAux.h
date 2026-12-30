#ifndef INCdynoAux_h
#define INCdynoAux_h

/*MAKEDOC++ */

#ifdef D2K_INTERNAL
#include <dynoGeometry.h>
#include <dynoCollision.h>
#else
#include <darwin2k/dynoGeometry.h>
#include <darwin2k/dynoCollision.h>
#endif

/** @name dynoAux.h
 * @memo Miscellaneous utility functions for dyno.
 * @doc This file (src/dyno/dynoAux/dynoAux.h) contains class definitions
 * and function prototypes for miscellaneous utility functions that
 * aren't part of the core dyno library, but which are likely to be useful
 * to many users.
 */

//@{

//######################################################################
//
// data types and variables
//
//######################################################################

class daObsStruct {
 public:
  double muS, muD;
  std::unique_ptr<mpoly> mp;

  daObsStruct(std::unique_ptr<mpoly> MP, double ms, double md)
      : muS(ms), muD(md), mp(std::move(MP)) {}
};

//######################################################################
//
// global functions
//
//######################################################################

/** Adds obstacles and a dynoContactor to a dynamicSystem.
 * This function reads obstacles from the file given by 'filename',
 * creates a dynoContactor, adds the obstacles to the dynoContactor,
 * and adds the dynoContactor to the specified dynamicSystem.  See
 * daReadObstacles() for the file format.
 */
dynoContactor *daInitializeObstacles(dynamicSystem *ds, const char *filename);

/**
 * Reads a list of obstacles from a file pointer.
 * The file format is:
 * <pre>
  [n, number of obstacles]
  n obstacles, each in the format:
    [obstacle type (either "polyhedron" or "elevationMap")]
    [static friction coefficient] [dynamic friction coefficient]
    [an mpoly in the format described by readMPoly, or an elevation map:
     <nx = # x points> <ny = # y points>
     <x cell size> <y cell size>
     <x starting coord> <y starting coord>
     <nx * ny elevation values>]
 </pre>
 * @see readMPoly
 * @see daReadElevationMap
*/
std::vector<daObsStruct> daReadObstacles(FILE *fp, int &error);

/**
 * Reads a list of obstacles from a file.
 * The file format is:
 * <pre>
  [n, number of obstacles]
  n obstacles, each in the format:
    [obstacle type (either "polyhedron" or "elevationMap")]
    [static friction coefficient] [dynamic friction coefficient]
    [an mpoly in the format described by readMPoly, or an elevation map:
     <nx = # x points> <ny = # y points>
     <x cell size> <y cell size>
     <x starting coord> <y starting coord>
     <nx * ny elevation values>]
 </pre>
 * @see readMPoly
 * @see daReadElevationMap
*/
std::vector<daObsStruct> daReadObstacles(const char *filename, int &error);

/**
 * Reads an elevation map from a file.  The file should contain
 * nx * ny floating-point numbers in text format; each number
 * is the elevation (z coordinate) of a point.
 * <p>
 */
std::unique_ptr<mpoly> daReadElevationMap(FILE *fp, int nx, int ny, double xs,
                                          double ys, double xo = 0,
                                          double yo = 0, float *color = NULL,
                                          int averageNormals = 1);

/**
 * Looks for a dynoContactor in ds's list of dynoObjects.  If one is found,
 * it is returned; otherwise, a new dynoContactor is created, added to ds,
 * and returned.  Returns NULL on error.
 */
dynoContactor *daAddContactor(dynamicSystem *ds);

/** Writes the time, the pose and velocity of every link, and the position and
 * velocity (and forces, if recorded) of every joint to 'fp' as text, one item
 * per line.  The regression tests compare this output with recorded results. */
void daWriteState(const dynamicSystem *ds, FILE *fp);

//@}
#endif /* INCdynoAux_h */
