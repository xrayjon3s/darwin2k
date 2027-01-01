#ifndef INCterrainMaterial_h
#define INCterrainMaterial_h

#ifdef D2K_INTERNAL
#include <synObject.h>
#else
#include <darwin2k/synObject.h>
#endif

class paramParser;

//######################################################################
/** Class for describing terrain (soil/rock/snow) mechanical properties
 * for improved contact simulation
 */
//######################################################################
class terrainMaterial : public synObject {
 public:
  MAKE_COVER_FUNCTIONS(terrainMaterial);
  DECLARE_PARENT_CLASS(synObject);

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
  int materialType = SOIL;

  //@}

  /** returns the sinkage of a wheel supporting a given force over
   * a given area, which has a given width.  Sinkage is computed
   * using Terzaghi's equation.  If the computed sinkage required
   * to support the supplied force is greater than zwMax, then force
   * will be clipped to the maximum force supportable at zwMax.
   * Three different useful values for assumeCohesionless can be supplied:
   * <ul>
   * <li> 1 - assume soil is cohesionless (worst case; cohesion = 0)
   * <li> 0 - use current value of 'cohesion'
   * <li> -1 - use the value of 'cohesionlessSinkage'
   * </ul>
   */
  virtual double computeSinkage(double &force, double width, double area,
                                double zwMax, int assumeCohesionless = -1) {
    return 0;
  }

  /** returns the sinkage of a wheel supporting a given force over
   * a given area, which has a given width.  Sinkage is computed
   * using Terzaghi's equation, with a trapezoidal approximation
   * to tire deflection. If the computed sinkage required
   * to support the supplied force is greater than zwMax, then force
   * will be clipped to the maximum force supportable at zwMax.
   * Three different useful values for assumeCohesionless can be supplied:
   * <ul>
   * <li> 1 - assume soil is cohesionless (worst case; cohesion = 0)
   * <li> 0 - use current value of 'cohesion'
   * <li> -1 - use the value of 'cohesionlessSinkage'
   * </ul>
   */
  virtual double computeSinkage(double &force, double width, double area,
                                double dwDz, double zwMax,
                                int assumeCohesionless = -1) {
    return 0;
  }

  /** Computes the rolling resistance (in Newtons) for the given
   * contact patch.  The value for 'sinkage' can be obtained from
   * terrainMaterial::computeSinkage().
   */
  inline virtual double computeRollingResistance(double force, double width,
                                                 double area, double sinkage) {
    if (force <= 0) return 0;
    return force * 0.05;
  }

  /** Computes the maximum traction that can be supported by the given
   * contact area and force.
   */
  double computeMaximumTraction(double area, double force) { return force; }

  /** Reads parameters; called by terrainModel::readParams().
   * <ul><li> materialType - "ROCK", "SOIL" (the default), or "SNOW"</ul>
   */
  virtual int readParams(paramParser *p);
};

#endif /* INCterrainMaterial_h */
