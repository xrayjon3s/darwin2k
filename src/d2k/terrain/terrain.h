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
#include <dynoCollision.h>
#else
#include <darwin2k/dynoCollision.h>
#endif

//######################################################################
/** Class for describing terrain (soil/rock/snow) mechanical properties 
 * for improved contact simulation
 */
//######################################################################
class terrainMaterial {
public:
  /** Different classes of terrain materials.
   * <ul>
   * <li> ROCK - rocks or solid ice; effectively rigid
   * <li> SOIL - sand, clay, drift material, and other particulate materials
   * <li> SNOW - Snow or unconsolidated ice
   * </ul>
   */
  enum terrainMaterialType { ROCK, SOIL, SNOW };

  //########################################
  /// @name General properties
  //########################################

  //@{ 

  /// Type of material
  int materialType;

  /// size of particles in material (m)
  double grainSize;

  /// density of material
  double bulkDensity;

  /// Cohesion, in kPa
  double cohesion;

  /// internal friction (degrees).  
  double internalFriction;
  
  //@}

  //########################################
  /** @name Soil constants
   * @memo Constants for Terzaghi's equation
   * @doc Tergazhi's equation for bearing
   * capacity requires several coefficients
   * which depend on the angle of internal
   * friction and whether a soil is
   * cohesionless or not.  These coefficients
   * are usually obtained from a table,
   * such as that on p. 375 of "Essentials of
   * Soil Mechanics and Foundations" by
   * McCarthy.
   */
  //########################################

  //@{

  /** Constant for cohesion in Terzaghi equation.  Reasonable values
   * are 3.5 to 18 for cohesionless soils and 5-70 for others.  
   * Worst case cohesionless Martian drift materials has Nc = 3.5
   * (though cohension is 0, so this term is not used)
   */
  double Nc;

  /** Constant for soil surcharge in Terzaghi equation.  Reasonable
   * values are 0-16 for cohesionless soils and 0-70 for others.
   * Worst case cohesionless Martian drift materials has Nq = 3.5.
   */
  double Nq;

  /** Constant for gamma in Terzaghi equation.  Reasonable values are
   * 0-16 for cohesionless soilds and 0-70 for others.  For phi <= 14 deg,
   * Ng is 0.
   * Worst case cohesionless Martian drift materials has Ng = 1.0.
   */
  double Ng;

  /// soil specific weight; equals density * gravity.  Units = Newtons
  double gamma;

  /// cohesion * Nc
  double cNc;

  //@}

  /** computes constants needed for later calculations, some of which depend
   * on gravity */
  void computeDerivedConstants(double gravity);

  /** returns the sinkage of a wheel supporting a given force over
   * a given area, which has a given width.  Sinkage is computed
   * using Terzaghi's equation.
   */
  double computeSinkage(double force, double width, double area);

  /** Computes the rolling resistance (in Newtons) for the given
   * contact patch.  The value for 'sinkage' can be obtained from
   * terrainMaterial::computeSinkage().
   */
  double computeRollingResistance(double sinkage, double force,
				  double width, double area);

  /** reads parameters from the current context of a parser.
   * The parameters are:
   * <ul>
   * <li>enum { ROCK, SOIL, SNOW } materialType;	
   * <li>double grainSize (meters)
   * <li>double bulkDensity (kg/m^3)
   * <li>double cohesion (kPa)
   * <li>double internalFriction (degrees)
   * </ul>
   * <p>
   * For materials of type SOIL or SNOW, the following additional parameters
   * are read:
   * <ul>
   * <li>double Nc (dimensionless)
   * <li>double Ny (dimensionless)
   * <li>double Nq (dimensionless)
   * </ul>
   * These last three coefficients (bearing capacity factors) depend on
   * the angle of internal friction and can be found in texts on
   * foundations and soil mechanics (e.g. "Essentials of Soil Mechanics
   * and Foundations", McCarthy, p. 375).
   */
  int readParams(paramParser *p);
};

//######################################################################
/// Class for managing terrain and locomotor module objects.
//######################################################################
class terrainModel : public d2kComponent {
public:
  /// The dynoContactor being used for computing contacts
  dynoContactor *dc;

  /// Tolerance used by dc
  double tol;

  /// The filename containing terrain polyhedra
  char terrainFilename[200];

  /// A list of objects that are part of the terrain
  ptrList terrainRecs;

  MAKE_COVER_FUNCTIONS(terrainModel);
  DECLARE_PARENT_CLASS(d2kComponent);

  virtual int simInit(d2kSimulator *ev);
  virtual int init(configuration *Cfg);
  virtual int cleanup(void);
  virtual int readParams(paramParser *parser);

  /// Reads terrain objects from a file
  int addTerrainFromFile(const char *fname);
  
  /// Adds an mpoly to the terrain.
  int addTerrainShape(mpoly *mp, double muS, double muD);
  
  /// Removes an mpoly from the terrain.
  int removeTerrainShape(mpoly *mp);

  /// Removes all terrain objects
  int clearTerrain(void);

  /// Returns the cdPolyhedonObstacle corresponding to the i'th terrain object
  cdPolyhedronObstacle *getTerrainObj(int i) {
    return getTerrainRec(i)->o;
  }

  /// Returns the cdRecord for the i'th terrain object
  cdRecord *getTerrainRec(int i) {
    return (cdRecord *)terrainRecs(i);
  }
};


//######################################################################
//
// terrainGenerator stuff
/// creates mpolys for various types of terrain
//
//######################################################################
class terrainGenerator : public d2kComponent {
public:
  MAKE_COVER_FUNCTIONS(terrainGenerator);
  DECLARE_PARENT_CLASS(d2kComponent);

  enum terrainMode { FROM_EVALUATOR = 0, FLAT, SINUSOID, RANDOM };
  enum rockDistribution { COVERAGE_10, COVERAGE_20, COVERAGE_30,
			  COVERAGE_40 };

  int mode;
  int nx, ny;       // # cells in x, y direction
  triple origin;    // map origin
  double xs, ys;    // x, y cellsize
  double rz;        // orientation (rotation about z)
  quaternion q;
  double flatLength;   
  double flatHeight;
  double blendDist;
  
  //////////////////////////////	
  // new methods
  //////////////////////////////
  mpoly *generateFlatTerrain(double h);
  mpoly *generateSinusoidalTerrain(double xWavelen, double xAmp, double xPhase,
				double yWavelen, double yAmp, double yPhase,
				int funcMode);
  mpoly *generateRandomTerrain(int nsamp, double exponent, double max);
  mpoly *generateRock(int isEllipsoidal, const triple &dim,
		      const triple &center,
		      int detailLevel = 2,
		      int randomOrientation = 0);

  ptrList *createRocksFromDistribution(double coverage,
				       double a2, double d2,
				       double dmin = 0.1, double dmax = 1.5,
				       long seed = -1);
  ptrList *createRocksFromDistribution(rockDistribution dist,
				       double dmin = 0.1, double dmax = 1.5,
				       long seed = -1);


  triple toWorld(const triple &xmap) {
    return q*xmap*(~q) + origin;
  }
  
  //////////////////////////////
  // inherited methods
  //////////////////////////////
  virtual int readParams(paramParser *parser);

  virtual int setVariables(const ptrList *taskParamRecs) { return 1; }
  virtual int simInit(d2kSimulator *Ev);
};

#endif /* INCterrain_h */

