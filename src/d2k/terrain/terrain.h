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
// CVS ID:
//   $Id: terrain.h,v 1.23 2003/02/12 19:24:36 xrayjones Exp $
//
// Change history:
//   $Log: terrain.h,v $
//   Revision 1.23  2003/02/12 19:24:36  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.22  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.21  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCterrain_h
#define INCterrain_h

class contactConstraint;
class collisionDetector;
class contactPatch;
class cdPolyhedronObstacle;
class module;
class footModule;
class wheelModule;
class dynoContactor;

#ifdef D2K_INTERNAL
#include <d2kComponent.h>
#include <dynoCollision.h>
#include <terrainMaterial.h>
#else
#include <darwin2k/dynoCollision.h>
#include <darwin2k/terrainMaterial.h>
#include <darwin2k/d2kComponent.h>
#endif

/*MAKEDOC++ */

/** @name Terrain classes
 * @memo terrain.h - classes for terrain objects
 */

//@{

//@Include: terrainMaterial.h

//######################################################################
//
// terrainModel
//
//######################################################################
/** Class for managing terrain and locomotor module objects.  The terrain
 * model adds both terrain objects and locomotor module objects to a
 * dynoContactor.  locomotor modules have special callback functions for
 * creating and updating contact influences and constraints, some of which
 * depend on terrain properties.  Thus, the terrain model also serves as
 * a repository for terrain-specific information such as soil mechanical
 * properties.  The terrainGenerator only adds locomotor modules to
 * the dynoContactor that computes contacts, via toolModule::addContactInfo.
 * For more general-purpose collision checking and contact simulation,
 * the collisionDetector class can be used.
 * <p>
 * @see collisionDetector
 * @see dynoContactor
 * @see locomotion.h
 */
class terrainModel : public d2kComponent {
  collisionDetector *cd;

 public:
  /// The dynoContactor being used for computing contacts
  dynoContactor *dc;

  /// default soil material
  terrainMaterial *defaultSoil;

  /// default rock material
  terrainMaterial *defaultRock;

  /// Tolerance used by dc
  double tol;

  /// The filename containing terrain polyhedra
  char terrainFilename[200];

  /// A list of objects that are part of the terrain
  std::vector<cdRecord *> terrainRecs;

  /** Indicates whether DYNO_CHECK_LINK_COLLISIONS should be set
   * when adding locomotorModules to dynoContactor. This is only used
   * if there is no collisionDetector among the d2kSimulator's list of
   * d2kComponents.
   */
  int checkLinkCollisions;

  MAKE_COVER_FUNCTIONS(terrainModel);
  DECLARE_PARENT_CLASS(d2kComponent);

  terrainModel(void);
  ~terrainModel(void);

  virtual int simInit(d2kSimulator *ev);
  virtual int init(std::vector<configuration *> *Cfgs);
  virtual int cleanup(void);
  virtual int readParams(paramParser *parser);

  /** Reads terrain objects from a file, in the format used by
   * <a href="daReadObstacles.2.html">daReadObstacles()</a>
   */
  int addTerrainFromFile(const char *fname, terrainMaterial *m = NULL);

  /// Adds an mpoly to the terrain, which will own it.
  int addTerrainShape(std::unique_ptr<mpoly> mp, double muS, double muD,
                      terrainMaterial *m = NULL);

  /// Removes an mpoly from the terrain and deletes it.
  int removeTerrainShape(mpoly *mp);

  /// Removes all terrain objects
  int clearTerrain(void);

  /// Returns the cdPolyhedonObstacle corresponding to the i'th terrain object
  inline cdPolyhedronObstacle *getTerrainObj(int i) {
    return getTerrainRec(i)->o;
  }

  /// Returns the cdRecord for the i'th terrain object
  inline cdRecord *getTerrainRec(int i) { return terrainRecs[i]; }
};

//######################################################################
/** creates mpolys for various types of terrain.  The most useful
 * methods are generateRock() and createRocksFromDistribution().
 */
//######################################################################
class terrainGenerator : public d2kComponent {
 public:
  MAKE_COVER_FUNCTIONS(terrainGenerator);
  DECLARE_PARENT_CLASS(d2kComponent);

  /** List of modes for terrain generation.
   * <ul>
   * <li> FROM_EVALUTOR - Evaluator will make explicit calls to
   * terrainGenerator methods to create terrain
   * <li> FLAT - generate a flat terrain when init() is called
   * <li> SINUSOID - generate a sinusoidal terrain when init() is called
   * <li> RANDOM - generate a random terrain when init() is called
   * </ul>
   */
  enum terrainMode { FROM_EVALUATOR = 0, FLAT, SINUSOID, RANDOM };

  /** List of predefined distributions based on Mars data.
   * <ul>
   * <li> COVERAGE_10: 10% coverage of ground by discrete rocks
   * <li> COVERAGE_20: 20% coverage of ground by discrete rocks
   * <li> COVERAGE_30: 30% coverage of ground by discrete rocks
   * <li> COVERAGE_40: 40% coverage of ground by discrete rocks
   * </ul>
   */
  enum rockDistribution { COVERAGE_10, COVERAGE_20, COVERAGE_30, COVERAGE_40 };

  /// mode for creating terrain; see terrainMode enumerated type
  int mode;

  /// number cells in the x direction
  int nx;

  /// number cells in the y direction
  int ny;

  /// map origin
  triple origin;

  /// x cellsize
  double xs;

  /// y cellsize
  double ys;

  /// orientation (rotation about z)
  double rz;

  quaternion q;
  double flatLength;
  double flatHeight;
  double blendDist;

  //////////////////////////////
  // new methods
  //////////////////////////////

  /// generates a flat terrain with the given height
  mpoly *generateFlatTerrain(double h);

  /// generates sinusoidal terrain from the given parameters
  mpoly *generateSinusoidalTerrain(double xWavelen, double xAmp, double xPhase,
                                   double yWavelen, double yAmp, double yPhase,
                                   int funcMode);
  /// generates (bad) random terrain
  mpoly *generateRandomTerrain(int nsamp, double exponent, double max);

  /// generates an mpoly representing a rock
  mpoly *generateRock(int isEllipsoidal, const triple &dim,
                      const triple &center, int detailLevel = 2,
                      int randomOrientation = 0);

  /// creates rocks of varying size based on a stochastic model
  std::vector<mpoly *> *createRocksFromDistribution(double coverage, double a2,
                                                    double d2,
                                                    double dmin = 0.1,
                                                    double dmax = 1.5,
                                                    long seed = -1);

  /** creates rocks of varying size from one of several predefined
   * distributions
   */
  std::vector<mpoly *> *createRocksFromDistribution(rockDistribution dist,
                                                    double dmin = 0.1,
                                                    double dmax = 1.5,
                                                    long seed = -1);

  /// converts from map to world coordinates
  inline triple toWorld(const triple &xmap) { return q * xmap * (~q) + origin; }

  //////////////////////////////
  // inherited methods
  //////////////////////////////
  virtual int readParams(paramParser *parser);

  virtual int setVariables(
      const std::vector<taskParamRecord *> *taskParamRecs) {
    return 1;
  }
  virtual int simInit(d2kSimulator *Ev);
};

//@}

#endif /* INCterrain_h */
