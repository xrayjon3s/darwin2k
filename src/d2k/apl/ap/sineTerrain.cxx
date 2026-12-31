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
//   $Id: terrain.cxx,v 1.4 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: terrain.cxx,v $
//   Revision 1.4  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <math.h>
#include <sineTerrain.h>

double sineProfile::height(double x) const {
  return amplitude * sin(2 * M_PI * x / wavelength);
}

double sineProfile::slope(double x) const {
  const double k = 2 * M_PI / wavelength;
  return amplitude * k * cos(k * x);
}

double sineProfile::curvature(double x) const {
  const double k = 2 * M_PI / wavelength;
  return -amplitude * k * k * sin(k * x);
}

void sineProfile::wheelCenter(double x, double radius, double &wx, double &wz,
                              double *dx, double *dz) const {
  // The center is at a right angle to the ground, which has the angle phi.
  const double s = slope(x);
  const double phi = atan(s);
  wx = x - radius * sin(phi);
  wz = height(x) + radius * cos(phi);

  const double dPhi = curvature(x) / (1 + s * s);
  if (dx) *dx = 1 - radius * cos(phi) * dPhi;
  if (dz) *dz = s - radius * sin(phi) * dPhi;
}

double sineProfile::findFollower(double front, double dist,
                                 double radius) const {
  double fx, fz;
  wheelCenter(front, radius, fx, fz);

  // Find the root of f(x) = |center(x) - center(front)|^2 - dist^2. It's
  // positive at lo and negative at hi: a wheel's center is less than its radius
  // away from the point that touches the ground.
  double lo = front - dist - 2 * radius;
  double hi = front;
  double x = front - dist;
  for (int i = 0; i < 100; i++) {
    double wx, wz, dx, dz;
    wheelCenter(x, radius, wx, wz, &dx, &dz);
    const double f =
        (wx - fx) * (wx - fx) + (wz - fz) * (wz - fz) - dist * dist;
    const double df = 2 * ((wx - fx) * dx + (wz - fz) * dz);
    if (f > 0) {
      lo = x;
    } else {
      hi = x;
    }

    // use Newton's method while it stays in the interval, and bisection if not
    double next = df < 0 ? x - f / df : lo;
    if (next <= lo || next >= hi) next = 0.5 * (lo + hi);
    if (fabs(next - x) < 1e-12 * (1 + fabs(x))) return next;
    x = next;
  }
  return x;
}

terrainVehicle::terrainVehicle(chassisType Type, const sineProfile &Left,
                               const sineProfile &Right, double Wheelbase,
                               double WheelSep, double WheelRadius)
    : type(Type),
      left(Left),
      right(Right),
      wheelbase(Wheelbase),
      wheelSep(WheelSep),
      wheelRadius(WheelRadius) {
  reset();
}

void terrainVehicle::reset(void) {
  xLeft = xRight = 0;
  updatePose();
}

void terrainVehicle::move(double dist) {
  xLeft += dist * cos(atan(left.slope(xLeft)));
  xRight += dist * cos(atan(right.slope(xRight)));
  updatePose();
}

static double limitedAsin(double x) { return asin(fmin(1, fmax(-1, x))); }

void terrainVehicle::updatePose(void) {
  // the centers of the wheels on each side, from front to rear
  double x[2][3], z[2][3];
  const int numAxles = type == ROCKER_BOGIE ? 3 : 2;
  const double axleDist = wheelbase / (numAxles - 1);
  for (int side = 0; side < 2; side++) {
    const sineProfile &ground = side ? right : left;
    double contact = side ? xRight : xLeft;
    for (int i = 0; i < numAxles; i++) {
      if (i > 0) contact = ground.findFollower(contact, axleDist, wheelRadius);
      ground.wheelCenter(contact, wheelRadius, x[side][i], z[side][i]);
    }
  }

  switch (type) {
    case CONVENTIONAL: {
      const double pitchL = atan2(z[0][0] - z[0][1], x[0][0] - x[0][1]);
      const double pitchR = atan2(z[1][0] - z[1][1], x[1][0] - x[1][1]);
      pitch = fabs(pitchL) > fabs(pitchR) ? pitchL : pitchR;
      roll = limitedAsin((z[0][1] - z[1][1]) / wheelSep);
      break;
    }

    case NOMAD:
      pitch = limitedAsin((z[0][0] + z[1][0] - z[0][1] - z[1][1]) /
                          (2 * wheelbase));
      roll = limitedAsin((z[0][1] - z[1][1]) / wheelSep);
      break;

    case ROCKER_BOGIE: {
      const double sumL = z[0][0] + z[0][1] + z[0][2];
      const double sumR = z[1][0] + z[1][1] + z[1][2];
      const double rear = (z[0][2] + z[1][2]) / 2;
      // the body is above the middle wheels, half a wheelbase before the rear
      pitch = limitedAsin(((sumL + sumR) / 6 - rear) / (wheelbase / 2));
      roll = limitedAsin((sumL - sumR) / (3 * wheelSep));
      break;
    }
  }
}
