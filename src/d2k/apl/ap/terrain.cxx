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

/*
 * Deepak Bapna
 * Antenna Pointing- System Dependence
 * Feb 2, 1997
 *
 * 2/2/97 This program is to compare various locomotion configuration for
 * terrain disturbances. Terrain is assumed to be sinusoidal. Only kinematics
 * is considered to get the vehicle pitch. Using the sinusoidal shows
 * the affects vehicle velocity.
 *
 * Once the 2-D case works properly, we can extend it to 3-D by generating two
 * sinusoidals- one for left wheels and one for right wheels.
 *
 */

#include <globals.h>

#include <configuration.h>
#include <bases.h>
#include <apTypes.h>

/*
 * Deepak Bapna
 * 16-861: Assignment2
 * Feb 10, 94
 * Newton Raphson Method: Adapted (and modified) from NRC
 */

#define JMAX 20

typedef void (*rnFunc)(double, double *, double *, double, double);

/* The terrain is defined as y = amp*sin(2*M_PI*x/lambda) */
/* these global variables are used in several calculations, but are
   copies from the left & right values below */
static int type;
static double amp = 2.5;
static double lambda = 10.0;
static double wheelbase = 1.5;
static double radius = 0.25;
static double width = 1.5;
static double accuracy = 0.005;

static double ampR = 2.5;
static double lambdaR = 10.0;
static double wheelbaseR = 1.5;
static double radiusR = 0.25;

static double ampL = 2.5;
static double lambdaL = 10.0;
static double wheelbaseL = 1.5;
static double radiusL = 0.25;

enum { Left, Right };

void setParameterSide(int which) {
  if (which == Left) {
    amp = ampL;
    lambda = lambdaL;
    wheelbase = wheelbaseL;
    radius = radiusL;
  } else {
    amp = ampR;
    lambda = lambdaR;
    wheelbase = wheelbaseR;
    radius = radiusR;
  }
}

//////////////////////////////////////////////////////////////////////
//
//
//
//////////////////////////////////////////////////////////////////////
double rtnewt(rnFunc funcd, double x1, double x2, double xacc, double x3,
              double y3) {
  int j;
  double df, dx, f, rtn;

  rtn = 0.5 * (x1 + x2);
  for (j = 1; j <= JMAX; j++) {
    (*funcd)(rtn, &f, &df, x3, y3);
    dx = f / df;
    rtn -= dx;
    if ((x1 - rtn) * (rtn - x2) < 0.0) {
      fprintf(stderr, "Jumped out of brackets in RTNEWT.\n");
      exit(-1);
    }

    if (fabs(dx) < xacc) {
      /* printf("No. of step required:   ");
         printf("%d\n",j); */
      return rtn;
    }
  }
  fprintf(stderr, "Exceeded JMAX in rtnewt().\n");
  return 1e10;
}

//////////////////////////////////////////////////////////////////////
//
//   Given the contact point of the front wheel, this calculates
//   the position of the back wheel.  (conventional chassis)
//
//////////////////////////////////////////////////////////////////////
void equation(double x, double *f, double *df, double x1, double y1) {
  double phiPrime;
  double x11, y11, x21, y21, phi1, phi2;

  phi1 = atan2(2.0 * M_PI * amp / lambda * cos(2.0 * M_PI * x1 / lambda), 1.0);
  x11 = x1 - radius * sin(phi1);
  y11 = y1 + radius * cos(phi1);

  phi2 = atan2(2.0 * M_PI * amp / lambda * cos(2.0 * M_PI * x / lambda), 1.0);
  x21 = x - radius * sin(phi2);
  y21 = amp * sin(2.0 * M_PI * x / lambda) + radius * sin(phi2);

  phiPrime = -4.0 * M_PI * M_PI * amp * sin(2.0 * M_PI * x / lambda) /
             (lambda * lambda);
  phiPrime =
      phiPrime /
      (1 + (2.0 * M_PI * amp * cos(2.0 * M_PI * x / lambda) / lambda) *
               (2.0 * M_PI * amp * cos(2.0 * M_PI * x / lambda) / lambda));

  *f = x21 * x21 - 2.0 * x21 * x11 - 2.0 * y21 * y11 + y21 * y21 -
       wheelbase * wheelbase + x11 * x11 + y11 * y11;

  *df = 2 * (x21 - x11) * (1.0 - radius * cos(phi2) * phiPrime) +
        2 * (y21 - y11) *
            (2.0 * M_PI * amp * cos(2.0 * M_PI * x / lambda) / lambda -
             radius * sin(phi2) * phiPrime);
}

void setTerrainParameters(int Type, double AmpL, double LambdaL, double AmpR,
                          double LambdaR, double Wheelbase, double Radius,
                          double Width) {
  type = Type;

  ampL = AmpL;
  lambdaL = LambdaL;

  ampR = AmpR;
  lambdaR = LambdaR;

  wheelbaseL = wheelbaseR = Wheelbase;
  radiusL = radiusR = Radius;
  width = Width;
}

//////////////////////////////////////////////////////////////////////
//
// computeVehiclePose1 - computes vehicle pose for conventional &
//   Nomad-type chassis
//
//////////////////////////////////////////////////////////////////////
void computeVehiclePose1(double &xf_left, double &xf_right, double &roll,
                         double &pitch, double &yaw, double velocity,
                         double dt) {
  double phi1, phi2;

  double xb_left, xb_right;
  double zf_left, zf_right;

  double zb_left, zb_right;

  phi1 = atan2(
      2.0 * M_PI * ampL / lambdaL * cos(2.0 * M_PI * xf_left / lambdaL), 1.0);
  xf_left = xf_left + velocity * dt * cos(phi1);
  zf_left = ampL * sin(2.0 * M_PI * xf_left / lambdaL);

  phi2 = atan2(
      2.0 * M_PI * ampR / lambdaR * cos(2.0 * M_PI * xf_right / lambdaR), 1.0);
  xf_right = xf_right + velocity * dt * cos(phi2);
  zf_right = ampR * sin(2.0 * M_PI * xf_right / lambdaR);

  //////////////////////////////////////////////////////////////////////
  //
  // compute left back contact
  //
  //////////////////////////////////////////////////////////////////////
  setParameterSide(Left);
  xb_left = rtnewt(equation, xf_left, xf_left - 2.0 * wheelbase, accuracy,
                   xf_left, zf_left);
  zb_left = ampL * sin(2.0 * M_PI * xb_left / lambdaL);

  //////////////////////////////////////////////////////////////////////
  //
  // compute right back contact
  //
  //////////////////////////////////////////////////////////////////////
  setParameterSide(Right);
  xb_right = rtnewt(equation, xf_right, xf_right - 2.0 * wheelbase, accuracy,
                    xf_right, zf_right);
  zb_right = ampR * sin(2.0 * M_PI * xb_right / lambdaR);

  if (type == antennaChassis::conventional) {
    // Compute the new angles for left and right links (links
    // connecting left wheels and right wheels respectively)

    double pitchL = atan2(zf_left - zb_left, xf_right - xb_right);
    double pitchR = atan2(zf_right - zb_right, xf_right - xb_right);

    if (fabs(pitchL) > fabs(pitchR))
      pitch = pitchL;
    else
      pitch = pitchR;
    roll = asin((zb_left - zb_right) / width);
  } else if (type == antennaChassis::nomad) {
    // compute roll and pitch for a conventional Nomad-type
    // Chassis (pitch articulated)

    pitch = asin((zf_left + zf_right - zb_left - zb_right) / (2 * wheelbase));
    roll = asin((zb_left - zb_right) / width);
  }
}

//////////////////////////////////////////////////////////////////////
//
// computeVehiclePose2 - computes vehicle pose for rocker-bogie
//
//////////////////////////////////////////////////////////////////////
void computeVehiclePose2(double &xf_left, double &xf_right, double &roll,
                         double &pitch, double &yaw, double velocity,
                         double dt) {
  double phi1, phi2;
  double xc_left, xc_right;
  double xb_left, xb_right;

  double zf_left, zf_right;
  double zc_left, zc_right;
  double zb_left, zb_right;

  phi1 = atan2(
      2.0 * M_PI * ampL / lambdaL * cos(2.0 * M_PI * xf_left / lambdaL), 1.0);
  xf_left = xf_left + velocity * dt * cos(phi1);
  zf_left = ampL * sin(2.0 * M_PI * xf_left / lambdaL);

  phi2 = atan2(
      2.0 * M_PI * ampR / lambdaR * cos(2.0 * M_PI * xf_right / lambdaR), 1.0);
  xf_right = xf_right + velocity * dt * cos(phi2);
  zf_right = ampR * sin(2.0 * M_PI * xf_right / lambdaR);

  setParameterSide(Left);
  wheelbase = wheelbase / 2;
  xc_left = rtnewt(equation, xf_left, xf_left - 2.0 * wheelbase, accuracy,
                   xf_left, zf_left);
  zc_left = ampL * sin(2.0 * M_PI * xc_left / lambdaL);
  xb_left = rtnewt(equation, xc_left, xc_left - 2.0 * wheelbase, accuracy,
                   xc_left, zc_left);
  zb_left = ampL * sin(2.0 * M_PI * xb_left / lambdaL);

  setParameterSide(Right);
  radius = radius / 2;
  wheelbase = wheelbase / 2;
  xc_right = rtnewt(equation, xf_right, xf_right - 2.0 * wheelbase, accuracy,
                    xf_right, zf_right);
  zc_right = ampR * sin(2.0 * M_PI * xc_right / lambdaR);

  xb_right = rtnewt(equation, xc_right, xc_right - 2.0 * wheelbase, accuracy,
                    xc_right, zc_right);
  zb_right = ampR * sin(2.0 * M_PI * xb_right / lambdaR);
  pitch = asin(
      2.0 *
      ((zf_left + zc_left + zb_left + zf_right + zc_right + zb_right) / 6.0 -
       (zb_left + zb_right) / 2.0) /
      wheelbase);
  roll = asin((zf_left + zc_left + zb_left - zf_right - zc_right - zb_right) /
              (3.0 * width));
}

void computeVehiclePose(double &xl, double &xr, double &roll, double &pitch,
                        double &yaw, double &rollDot, double &pitchDot,
                        double &yawDot, double velocity, double dt) {
  double pitchOld, rollOld;

  yaw += dt * yawDot;
  if (yaw < 0)
    yaw += 2.0 * M_PI;
  else if (yaw > 2.0 * M_PI)
    yaw -= 2.0 * M_PI;

  pitchOld = pitch;
  rollOld = roll;

  if (type == antennaChassis::rockerBogie) {
    computeVehiclePose2(xl, xr, roll, pitch, yaw, velocity, dt);
  } else {
    computeVehiclePose1(xl, xr, roll, pitch, yaw, velocity, dt);
  }

  pitchDot = (pitch - pitchOld) / dt;
  rollDot = (roll - rollOld) / dt;
}
