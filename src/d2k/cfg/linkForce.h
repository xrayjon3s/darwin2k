#ifndef INClinkForce_h
#define INClinkForce_h

#include <mathClasses.h>

class link;
class joint;

// finds the maxima of a parabola computed from points at
// f1 = f(d1) & f2 = f(d2), with df1 = f'(d1) and df2 = f'(d2)
double findParabolaMax(double d1, double d2,
		       double f1, double f2, 
		       double df1, double df2,
		       double &dmax);

// finds the maxima of a cubic computed from points at
// f1 = f(d1) & f2 = f(d2), with df1 = f'(d1) and df2 = f'(d2)
double findCubicMax(double d1, double d2,
		    double n1, double n2, 
		    double dn1, double dn2,
		    double &dmax);


class linkForceContext {
public:
  link *ml;              //link
  joint *jt1, *jt2;       // bounding joints
  triple p1, p2, pc;      // joint centers, COM
  triple x, y, z;         // axes
  double l, m, linv;      // length, mass, inverse length
  triple f2, n2, vDot, omega, omegaDot;  // from computed torques
  triple inertialSlime;   // inertial stuff to distribute
  triple xCrossF2;        // x x F2

  linkForceContext(link *ml, joint *jt1, joint *jt2,
		   const triple &pt1, const triple &pt2,
		   const triple &pc,
		   const triple &F2, const triple &N2,
		   const triple &vDot, 
		   const triple &omega, const triple &omegaDot, 
		   double m, const matrix &I);

  triple pcs(double d) { return pc + d*linv*(p2-pc); }
  double ms(double d) { return m*(1-d*linv); }
  triple vsDot(double d);

  triple dpcs(void) { return linv*(p2-pc); }
  double dms(void) { return -m*linv; }
  triple dvsDot(double d);

  double computeD(const triple &pt) {
    return (pt-p1) * x;
  }

  // these all return the value of d which gives the max
  double findMaxForce(double d1, double d2, const triple &dir, double &max);
  double findMaxShearForce(double d1, double d2, triple &max);
  double findMaxAxialForce(double d1, double d2, double &max);

  double findMaxMoment(double d1, double d2, const triple &dir, double &max);
  double findMaxBendingMoment(double d1, double d2, triple &max);
  double findMaxTwistingMoment(double d1, double d2, double &max);

  void computeForce(double d, triple *f, triple *df = NULL);
  void computeMoment(double d, triple *f, triple *df = NULL);
  void computeDeflection(double d1, double d2, 
			 double Iy, double Iz, double J,
			 double A, double E, double G,
			 triple &dx, quaternion &dq);
};

#endif /* INClinkForce_h */
