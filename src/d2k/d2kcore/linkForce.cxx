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
//   $Id: linkForce.cxx,v 1.2 2002/01/29 05:52:33 xrayjones Exp $
//
// Change history:
//   $Log: linkForce.cxx,v $
//   Revision 1.2  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.9  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//////////////////////////////////////////////////////////////////////

#include <d2kLocal.h>
#pragma hdrstop

#include <linkForce.h>

//#define DEBUG

double computeVonMisesStress(double Sx, double Sy, double Sz, double Txy,
                             double Tyz, double Txz) {
  double temp = Sz;
  Sz = Sx - Sz;
  Sx = Sx - temp;
  Sy = Sy - temp;

  Sx *= Sx;
  Sy *= Sy;
  Sz *= Sz;
  Txy *= 6 * Txy;
  Tyz *= 6 * Tyz;
  Txz *= 6 * Txz;
  return sqrt(Sx + Sy + Sz + Txy + Tyz + Txz) / M_SQRT2;
}

void computeCylindricalInertias(double od, double thickness, double &I,
                                double &J, double &A) {
  double orad = od / 2;
  double ir = orad - thickness;

  I = M_PI * 0.25 * (orad * orad * orad * orad - ir * ir * ir * ir);
  J = I * 2;
  A = M_PI * (orad * orad - ir * ir);
}

double computeTubeSafetyFactor(const triple &axis, double od, const triple &f,
                               const triple &n, double maxAllowableStress,
                               double I, double J, double A, int verboseLevel) {
  double fz = f * axis;
  triple fxy = f - fz * axis;
  double nz = n * axis;
  triple nxy = n - nz * axis;
  od /= 2;

  // compute shear stress in X (radial) direction, which is equal to the
  // stress from shear forces.  Note that we're defining x to be in
  // the direction of shear.  Also compute torsional stress in xy
  // plane arising from axial moment
  double Txy = fabs(nz) * od / J + abs(fxy) / A;

  // compute stress in Z (axial) direction, which is equal to the
  // stress from bending moments about x and y plus the stress from
  // tension/compression along Z
  double Sz = abs(nxy) * od / I + fabs(fz) / A;

  // use Von Mises to compute actual stress

  double stress = sqrt(Sz * Sz + 6 * Txy * Txy) / M_SQRT2;

  if (verboseLevel >= SO_DEBUG) {
    PRINT_TRIPLE(f);
    PRINT_TRIPLE(n);
    logPrintf("fz: %.3f\n", fz);
    PRINT_TRIPLE(fxy);
    logPrintf("nz: %.3f\n", nz);
    PRINT_TRIPLE(nxy);
    logPrintf("Txy = %.3f  Sz = %.3f  stress = %.3f\n", Txy, Sz, stress);
    logPrintf("safety factor: %.3f\n", maxAllowableStress / stress);
  }

  return maxAllowableStress / stress;
}

// when using the returned equation with regular coords (i.e. [d1,d2]),
// subtract offset from coord and multiply by scale

void computeCubicCoefficients(double d1, double d2, double n1, double n2,
                              double dn1, double dn2, double c[4],
                              double &scale, double &offset) {
  double dn1p = dn1 * (d2 - d1);
  double dn2p = dn2 * (d2 - d1);

  // we want to fit a cubic polynomial to the moments & derivatives.
  // in order to use a closed form, we'll map the interval [d1, d2] to
  // [0, 1]; that's why dn1 and dn2 were multiplied by (d2-d1) above.
  // the equations below are for a cubic spline which matches 2 endpoints
  // and their derivatives; it's taken from Foley & Van Dam

  c[0] = 2 * n1 - 2 * n2 + dn1p + dn2p;
  c[1] = -3 * n1 + 3 * n2 - 2 * dn1p - dn2p;
  c[2] = dn1p;
  c[3] = n1;

  scale = 1.0 / (d2 - d1);
  offset = d1;
}

double findParabolaMax(double d1, double d2, double f1, double f2, double df1,
                       double df2, double &max) {
  max = 0;
  double dmax;

  if (df1 * df2 < 0 && df1 * f1 > 0) {
    // min/max in interior

    double ddf = (df2 - df1) / (d2 - d1);
    dmax = d1 - df1 / ddf;

    max =
        f1 + df1 * (dmax - d1) + ddf * (0.5 * (sq(dmax) + sq(d1)) - dmax * d1);
  }

  if (fabs(f1) > max) {
    max = f1;
    dmax = d1;
  }

  if (fabs(f2) > fabs(f1)) {
    max = f2;
    dmax = d2;
  }

  max = f2;
  return dmax;
}

double findCubicMax(double d1, double d2, double n1, double n2, double dn1,
                    double dn2, double &max) {
  double c[4];
  double scale, offset;

  computeCubicCoefficients(d1, d2, n1, n2, dn1, dn2, c, scale, offset);

  if (fabs(c[0]) > 1e-10) {
    // cubic
    // find roots of derivative

    double disc =
        c[1] * c[1] - 3 * c[0] * c[2];  // yes, it's supposed to be 3, not 4
    if (disc > 0) {
      // derivative has two roots, so there may be a max in the interior
      disc = sqrt(disc);
      double x1 = (-c[1] + disc) / (3 * c[0]);
      double x2 = (-c[1] - disc) / (3 * c[0]);

      double ni1 = (((c[0] * x1 + c[1]) * x1) + c[2]) * x1 + c[3];
      double ni2 = (((c[0] * x2 + c[1]) * x2) + c[2]) * x2 + c[3];

      if (fabs(ni2) > fabs(ni1) && x2 >= 0 && x2 <= 1) {
        // want max in ni1/x1
        ni1 = ni2;
        x1 = x2;
      }

      if (fabs(ni1) > fabs(n1) && fabs(ni1) > fabs(n2) && x1 >= 0 && x1 <= 1) {
        max = ni1;
        return x1 / scale + offset;  // have to warp coords back to normal
      }  // interior min/max was smaller than boundary pts, so fall through

    }  // else the derivative has 1 or 0 roots; one of the endpoints is the max
    if (fabs(n1) > fabs(n2)) {
      max = n1;
      return d1;
    }

    max = n2;
    return d2;
  }

  // parabolic or linear, so use other function
  return findParabolaMax(d1, d2, n1, n2, dn1, dn2, max);
}

linkForceContext::linkForceContext(const triple &_p1, const triple &_p2,
                                   const triple &_pc, const triple &_f2,
                                   const triple &_n2, const triple &_vDot,
                                   const triple &_omega,
                                   const triple &_omegaDot, double _m,
                                   const matrix &I) {
  p1 = _p1;
  p2 = _p2;
  pc = _pc;
  f2 = _f2;
  n2 = _n2;
  vDot = _vDot;
  omega = _omega;
  omegaDot = _omegaDot;
  m = _m;

  x = p2 - p1;
  l = abs(x);
  linv = 1.0 / l;
  x *= linv;
  xCrossF2 = x ^ f2;
  inertialSlime = (I * omegaDot + (omega ^ (I * omega)));

  y = x ^ triple(0, 0, 1);
  if (abs(y) < 0.1) y = x ^ triple(0, 1, 0);
  y.normalize();
  z = x ^ y;
  z.normalize();

#ifdef DEBUG
  logPrintf(" x = %g %g %g\n", x(0), x(1), x(2));
  logPrintf(" y = %g %g %g\n", y(0), y(1), y(2));
  logPrintf(" z = %g %g %g\n", z(0), z(1), z(2));
#endif
}

triple linkForceContext::vsDot(double d) {
  triple p = pcs(d) - p1;
  return vDot + (omegaDot ^ p) + (omega ^ (omega ^ p));
}

triple linkForceContext::dvsDot(double d) {
  triple p = dpcs();
  return (omegaDot ^ p) + (omega ^ (omega ^ p));
}

void linkForceContext::computeForce(double d, triple *f, triple *df) {
  double _ms = ms(d);
  triple _vsDot = vsDot(d);

  if (f) {
    *f = f2 + _ms * _vsDot;
  }

  if (df) {
    *df = _ms * dvsDot(d) + dms() * _vsDot;
  }
}

void linkForceContext::computeMoment(double d, triple *n, triple *dn) {
  double h = 1.0 - d * linv;
  triple _pcs = pcs(d);
  double _ms = ms(d);
  triple _vsDot = vsDot(d);

  // intermediate terms used for forces & derivatives
  triple leverArm = _pcs - (p1 + x * d);
  triple lCrossVsDot = leverArm ^ _vsDot;

  if (n) {
    *n = n2 + (l - d) * xCrossF2 + h * inertialSlime + lCrossVsDot * _ms;
  }

  if (dn) {
    *dn = -xCrossF2 - linv * inertialSlime + dms() * lCrossVsDot +
          _ms * ((leverArm ^ dvsDot(d)) + ((dpcs() - x) ^ _vsDot));
  }
}

double linkForceContext::findMaxForce(double d1, double d2, const triple &dir,
                                      double &max) {
  triple f, df;
  double f1, df1, f2, df2;

  computeForce(d1, &f, &df);
  f1 = f * dir;
  df1 = df * dir;

  computeForce(d2, &f, &df);
  f2 = f * dir;
  df2 = df * dir;

  return findParabolaMax(d1, d2, f1, f2, df1, df2, max);
}

static matrix P(3, 3);

double linkForceContext::findMaxShearForce(double d1, double d2, triple &max) {
  triple fv1, dfv1, fv2, dfv2;
  double f1, df1, f2, df2, temp;

  makeProjectionMatrixFromTriple(x, P);

  // first, compute force & derivative at d1
  computeForce(d1, &fv1, &dfv1);
  fv1 = P * fv1;
  dfv1 = P * dfv1;

  f1 = abs(fv1);
  df1 = fv1 * dfv1 / f1;

  // compute force & derivative at d2
  computeForce(d2, &fv2, &dfv2);
  fv2 = P * fv2;
  dfv2 = P * dfv2;

  f2 = abs(fv2);
  df2 = fv2 * dfv2 / f2;

  double dmax = findParabolaMax(d1, d2, f1, f2, df1, df2, temp);

  if (dmax == d1) {
    max = fv1;
    return d1;
  } else if (dmax == d2) {
    max = fv2;
    return d2;
  }

  computeForce(dmax, &max);
  max = P * max;

  return dmax;
}

double linkForceContext::findMaxAxialForce(double d1, double d2, double &max) {
  return findMaxForce(d1, d2, x, max);
}

#if 0
const double cubicCoefficients[] = {
  2, -2,  1,  1,
  -3,  3, -2, -1,
  0,  0,  1,  0,
  1,  0,  0,  0 
};
#endif

double linkForceContext::findMaxMoment(double d1, double d2, const triple &dir,
                                       double &max) {
  triple n, dn;
  double n1, dn1, n2, dn2;

  computeMoment(d1, &n, &dn);
  n1 = n * dir;
  dn1 = dn * dir;

  computeMoment(d2, &n, &dn);
  n2 = n * dir;
  dn2 = dn * dir;

  return findCubicMax(d1, d2, n1, n2, dn1, dn2, max);
}

double linkForceContext::findMaxBendingMoment(double d1, double d2,
                                              triple &max) {
  triple nv1, dnv1, nv2, dnv2;
  double n1, dn1, n2, dn2, temp;

  makeProjectionMatrixFromTriple(x, P);

  // first, compute force & derivative at d1
  computeMoment(d1, &nv1, &dnv1);
  nv1 = P * nv1;
  dnv1 = P * dnv1;

  n1 = abs(nv1);
  dn1 = nv1 * dnv1 / n1;

  // compute force & derivative at d2
  computeMoment(d2, &nv2, &dnv2);
  nv2 = P * nv2;
  dnv2 = P * dnv2;

  n2 = abs(nv2);
  dn2 = nv2 * dnv2 / n2;

  double dmax = findCubicMax(d1, d2, n1, n2, dn1, dn2, temp);

  if (dmax == d1) {
    max = nv1;
    return d1;
  } else if (dmax == d2) {
    max = nv2;
    return d2;
  }

  computeMoment(dmax, &max);
  max = P * max;

  return dmax;
}

void linkForceContext::findMaxBendingMoments(double d1, double d2, double &maxY,
                                             double &maxZ, double &dY,
                                             double &dZ) {
  triple nv1, dnv1, nv2, dnv2;
  double n1, dn1, n2, dn2, temp;

  //////////////////////////////
  // compute max Y moment
  //////////////////////////////

  // first, compute Y moment & derivative at d1
  computeMoment(d1, &nv1, &dnv1);

  n1 = y * nv1;
  dn1 = y * dnv1;

  // compute moment & derivative at d2
  computeMoment(d2, &nv2, &dnv2);

  n2 = y * nv2;
  dn2 = y * dnv2;

  dY = findCubicMax(d1, d2, n1, n2, dn1, dn2, temp);

  if (dY == d1) {
    maxY = n1;
  } else if (dY == d2) {
    maxY = n2;
  } else {
    computeMoment(dY, &nv2);
    maxY = nv2 * y;
  }

  //////////////////////////////
  // compute max Z moment
  //////////////////////////////

  // first, compute Z moment & derivative at d1
  computeMoment(d1, &nv1, &dnv1);

  n1 = z * nv1;
  dn1 = z * dnv1;

  // compute moment & derivative at d2
  computeMoment(d2, &nv2, &dnv2);

  n2 = z * nv2;
  dn2 = z * dnv2;

  dZ = findCubicMax(d1, d2, n1, n2, dn1, dn2, temp);

  if (dZ == d1) {
    maxZ = n1;
  } else if (dZ == d2) {
    maxZ = n2;
  } else {
    computeMoment(dZ, &nv2);
    maxZ = nv2 * z;
  }
}

double linkForceContext::findMaxTwistingMoment(double d1, double d2,
                                               double &max) {
  return findMaxMoment(d1, d2, x, max);
}

static inline double evaluatePoly(double a, double b, double c, double d,
                                  double x) {
  return (((a * x + b) * x + c) * x + d);
}

static void computeDeflection(double scale, double a, double b, double c,
                              double d, double &trans, double &rot,
                              double stiffness) {
  // logPrintf("coef: %g %g %g %g\n", a, b, c, d);

  a *= 0.25;
  b /= 3;
  c *= 0.5;

  // logPrintf("coef: %g %g %g %g\n", a, b, c, d);

  rot = a + b + c + d;

  rot /= (scale * stiffness);
#ifdef DEBUG
  logPrintf("   integral: %g\n", rot);
#endif
  a *= 0.2;
  b *= 0.25;
  c /= 3;
  d *= 0.5;

  // logPrintf("coef: %g %g %g %g\n", a, b, c, d);

  trans = a + b + c + d;

  trans /= (scale * scale * stiffness);
#ifdef DEBUG
  logPrintf("   integral: %g\n", trans);
#endif
}

//////////////////////////////////////////////////////////////////////
//
// linkForceContext::computeDeflection
//
//////////////////////////////////////////////////////////////////////
void linkForceContext::computeDeflection(double d1, double d2, double Iy,
                                         double Iz, double J, double A,
                                         double E, double G, triple &trans,
                                         quaternion &rot) {
  triple N1, dN1;
  triple N2, dN2;
  double n1, dn1, n2, dn2;

  double c[4];  // coefficients of cubic poly
  double thetay, dy;
  double thetaz, dz;
  double thetax, dx;
  double scale, offset;

  if (d1 == d2) {
    trans = 0;
    rot = 0;
    return;
  }

  if (d2 < d1) {
    double dtemp = d1;
    d1 = d2;
    d2 = dtemp;
  }

  //////////////////////////////////////////////////////////////////////
  // first, compute elongation/shortening in x direction
  //////////////////////////////////////////////////////////////////////

  computeForce(d1, &N1, &dN1);
  computeForce(d2, &N2, &dN2);

  n1 = N1 * x;
  dn1 = dN1 * x;

  n2 = N2 * x;
  dn2 = dN2 * x;

  // fit parabola to forces

  c[0] = 0.5 * (dn2 - dn1) / (d2 - d1);
  c[1] = dn1 - 2 * c[0] * d1;
  c[2] = n1 - (c[0] * d1 + c[1]) * d1;

  /*
  logPrintf("x force: coefs = %g %g %g\n", c[0], c[1], c[2]);

  logPrintf("  f(d1) = %g:%g  f(d2) = %g:%g\n",
         c[0]*d1*d1 + c[1]*d1 + c[2], n1,
         c[0]*d2*d2 + c[1]*d2 + c[2], n2);
         */

  // integrate
  dx = ((d2 * c[0] / 3 + c[1] * 0.5) * d2 + c[2]) * d2 -
       ((d1 * c[0] / 3 + c[1] * 0.5) * d1 + c[2]) * d1;

  /*logPrintf("  integral: %g\n", dx);*/

  dx /= (A * E);
  /*logPrintf("  deflection: %g\n", dx);*/

  computeMoment(d1, &N1, &dN1);
  computeMoment(d2, &N2, &dN2);

  //////////////////////////////////////////////////////////////////////
  // compute deflections due to x bending moment
  //////////////////////////////////////////////////////////////////////

  n1 = N1 * x;
  dn1 = dN1 * x;

  n2 = N2 * x;
  dn2 = dN2 * x;

#ifdef DEBUG
  logPrintf("x: n1 = %g, dn1 = %g\n", n1, dn1);
  logPrintf("   n2 = %g, dn2 = %g\n", n2, dn2);
#endif

  computeCubicCoefficients(d1, d2, n1, n2, dn1, dn2, c, scale, offset);

  // note: the value of dx computed by computeDeflection is not
  // useful, but the variable dx is used later.
  ::computeDeflection(scale, c[0], c[1], c[2], c[3], dx, thetax, J * G);

  //////////////////////////////////////////////////////////////////////
  // compute deflections due to y bending moment
  //////////////////////////////////////////////////////////////////////

  n1 = N1 * y;
  dn1 = dN1 * y;

  n2 = N2 * y;
  dn2 = dN2 * y;

#ifdef DEBUG
  logPrintf("y: n1 = %g, dn1 = %g\n", n1, dn1);
  logPrintf("   n2 = %g, dn2 = %g\n", n2, dn2);
#endif

  computeCubicCoefficients(d1, d2, n1, n2, dn1, dn2, c, scale, offset);
  ::computeDeflection(scale, c[0], c[1], c[2], c[3], dy, thetay, E * Iy);

  //////////////////////////////////////////////////////////////////////
  // z direction
  //////////////////////////////////////////////////////////////////////

  n1 = N1 * z;
  dn1 = dN1 * z;

  n2 = N2 * z;
  dn2 = dN2 * z;

#ifdef DEBUG
  logPrintf("z: n1 = %g, dn1 = %g\n", n1, dn1);
  logPrintf("   n2 = %g, dn2 = %g\n", n2, dn2);
#endif

  computeCubicCoefficients(d1, d2, n1, n2, dn1, dn2, c, scale, offset);
  ::computeDeflection(scale, c[0], c[1], c[2], c[3], dz, thetaz, E * Iz);

  //////////////////////////////////////////////////////////////////////
  // sum effects
  //////////////////////////////////////////////////////////////////////

  // note that dy is *due to* moments about y, thus resulting in deflections
  // in z (similar for dz)
  trans = -x * dx - y * dz + z * dy;

  rot = quaternion(cos(thetaz / 2), sin(thetaz / 2) * z) *
        quaternion(cos(thetay / 2), sin(thetay / 2) * y) *
        quaternion(cos(thetax / 2), sin(thetax / 2) * x);

#ifdef DEBUG
  logPrintf("trans: %g %g %g\n", trans(0), trans(1), trans(2));
  logPrintf(" rot: %g %g %g %g\n", rot.r, rot.i, rot.j, rot.k);
#endif
}
