#ifndef INCterrainMaterial_h
#define INCterrainMaterial_h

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

  /// tangent of angle of internal friction
  double tanPhi;

  /** indicates whether or not cohesion should be considered when computing
   * sinkage.  cohesionlessSinkage = 1 is worst case (conservative)
   */
  int cohesionlessSinkage;

  //@}


  /** computes constants needed for later calculations, some of which depend
   * on gravity */
  void computeDerivedConstants(double gravity);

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
  double computeSinkage(double &force, double width, double area,
			double zwMax,
			int assumeCohesionless = -1);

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
  double computeSinkage(double &force, double width, double area,
			double dwDz, double zwMax,
			int assumeCohesionless = -1);

  /** Computes the rolling resistance (in Newtons) for the given
   * contact patch.  The value for 'sinkage' can be obtained from
   * terrainMaterial::computeSinkage().
   */
  inline double computeRollingResistance(double force, double width, 
					 double area, double sinkage) {
    if (force <= 0) return 0;
    return force*sinkage*width/area;
  }

  /** Computes the maximum traction that can be supported by the given
   * contact area and force, based on soil cohesion and internal friction
   */
  double computeMaximumTraction(double area, double force);

  /** reads parameters from the current context of a parser.
   * The parameters are:
   * <ul>
   * <li>enum { ROCK, SOIL, SNOW } materialType;	
   * <li>double grainSize (meters)
   * <li>double bulkDensity (kg/m^3)
   * <li>double cohesion (kPa)
   * <li>double internalFriction (degrees)
   * <li>int cohesionlessSinkage (1 or 0)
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



#endif /* INCterrainMaterial_h */
