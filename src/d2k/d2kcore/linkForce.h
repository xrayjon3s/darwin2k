//######################################################################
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
//   $Id: linkForce.h,v 1.1 2002/01/29 04:27:59 xrayjones Exp $
//
// Change history:
//   $Log: linkForce.h,v $
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.8  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//######################################################################

/*MAKEDOC++ */

/** @name linkForce.h
 * @memo Functions and classes for computing link deformations and stressess
 */
//@{

#ifndef INClinkForce_h
#define INClinkForce_h

#ifdef D2K_INTERNAL
#include <mathClasses.h>
#else
#include <darwin2k/mathClasses.h>
#endif

class link;
class joint;

/** Computes maximum stress using Von Mises formula */
double computeVonMisesStress(double Sx, double Sy, double Sz, double Txy,
                             double Tyz, double Txz);

/** Computes inertias for a member with hollow cylindrical cross section.
 * 'od' is the outer diameter, 'thickness' is the wall thickness, and
 * the inertias are returned in I (bending), J (torsion), and A (area)
 */
void computeCylindricalInertias(double od, double thickness, double &I,
                                double &J, double &A);

/** Computes the safety factor at a particular point along the length of
 * a member with hollow cylindrical cross section, given the internal
 * force and moment at the point.  'axis' is perpendicular to the cross
 * section; 'od' is the outer diameter, 'f' and 'n' are the internal force
 * and moment, respectively, E is the modulus of elasticity, and I, J, and
 * A are the inertias for the cross section.  Note that only stresses, not
 * buckling failure, are accounted for.  This function is conservative
 * in that the stresses arising from 'f' are added to the stresses arising
 * from 'n', whereas in practice the peak combined stress may be lower.
 */
double computeTubeSafetyFactor(const triple &axis, double od, const triple &f,
                               const triple &n, double maxAllowableStress,
                               double I, double J, double A,
                               int verboseLevel = SO_ERRORS);

/** finds the maxima of a parabola computed from points at
 * f1 = f(d1) & f2 = f(d2), with df1 = f'(d1) and df2 = f'(d2)
 */
double findParabolaMax(double d1, double d2, double f1, double f2, double df1,
                       double df2, double &dmax);

/** finds the maxima of a cubic computed from points at
 * f1 = f(d1) & f2 = f(d2), with df1 = f'(d1) and df2 = f'(d2)
 */
double findCubicMax(double d1, double d2, double n1, double n2, double dn1,
                    double dn2, double &dmax);

//######################################################################
//
// linkForceContext
//
//######################################################################
/** class used for computing link deflections & stresses */
class linkForceContext {
 public:
  /// one end of the link
  triple p1;

  /// the other end of the link
  triple p2;

  /// the center of mass
  triple pc;

  /// link x axis
  triple x;

  /// link y axis
  triple y;

  /// link z axis
  triple z;

  /// link mass
  double m;

  /// link length
  double l;

  /// inverse of link length
  double linv;

  /// force applied at pt2 by this link
  triple f2;

  /// moment applied at pt2 by this link
  triple n2;

  /// acceleration of pt1
  triple vDot;

  /// angular velocity of link
  triple omega;

  /// angular acceleration of link
  triple omegaDot;

  /// inertial stuff to distribute
  triple inertialSlime;

  /// cross produce of x and f2
  triple xCrossF2;

  /** constructor.  All quantities are in world coordinates, and F2 and N2
   * are the force & moment applied by the link to the next link (at pt2)
   */
  linkForceContext(const triple &pt1, const triple &pt2, const triple &pc,
                   const triple &F2, const triple &N2, const triple &vDot,
                   const triple &omega, const triple &omegaDot, double m,
                   const matrix3 &I);

  triple pcs(double d) { return pc + d * linv * (p2 - pc); }
  double ms(double d) { return m * (1 - d * linv); }
  triple vsDot(double d);

  triple dpcs(void) { return linv * (p2 - pc); }
  double dms(void) { return -m * linv; }
  triple dvsDot(double d);

  double computeD(const triple &pt) { return (pt - p1) * x; }

  /** computes the maximum force along the link between d1 and d2 in
   * the direction indicated by dir.
   * @return Returns the value of d at which the max force was found, and
   * sets max to the magnitude of the force.
   */
  double findMaxForce(double d1, double d2, const triple &dir, double &max);

  /** computes the maximum shear force along the link between d1 and d2.
   * @return Returns the value of d at which the maximum shear force
   * was found, and returns the force is max.
   */
  double findMaxShearForce(double d1, double d2, triple &max);

  /** computes the maximum axial force (compression or tension) between
   * d1 and d2.  Returns the force's magnitude in max. */
  double findMaxAxialForce(double d1, double d2, double &max);

  /** computes the maximum moment between d1 and d2 in the direction
   * indicated by dir.  Returns the value of d at which the moment occurs,
   * and returns the magnitude in max.
   */
  double findMaxMoment(double d1, double d2, const triple &dir, double &max);

  /** computes the maximum bending moment between d1 and d2.
   * Returns the value of d at which the moment occurs, and returns
   * the magnitude in max.
   */
  double findMaxBendingMoment(double d1, double d2, triple &max);

  /** computes the maximum bending moments between d1 and d2 in the Y and Z
   * directions.
   */
  void findMaxBendingMoments(double d1, double d2, double &maxY, double &maxZ,
                             double &dY, double &dZ);

  /** computes the maximum twisting moment between d1 and d2.
   * Returns the value of d at which the moment occurs, and returns the
   * magnitude in max.
   */
  double findMaxTwistingMoment(double d1, double d2, double &max);

  /// computes the force and its derivative at position d along the link.
  void computeForce(double d, triple *f, triple *df = NULL);

  /// computes the moment  and its derivative at position d along the link.
  void computeMoment(double d, triple *f, triple *df = NULL);

  /// computes the linear and angular deflection of the link
  void computeDeflection(double d1, double d2, double Iy, double Iz, double J,
                         double A, double E, double G, triple &dx,
                         quaternion &dq);
};

//@}

#endif /* INClinkForce_h */
