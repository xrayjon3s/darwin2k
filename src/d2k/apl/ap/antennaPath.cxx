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
//   $Id: antennaPath.cxx,v 1.4 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: antennaPath.cxx,v $
//   Revision 1.4  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <Eigen/QR>
#include <globals.h>
#include <dyno.h>
#include <antennaPath.h>
#include <configuration.h>
#include <paramParser.h>

DEFINE_CLASS_ID(antennaPath);

antennaPath::antennaPath(void) {
  az = el = 0;
  omega = 4 * M_PI;
  maxOmegaDot = 4 * M_PI;
  setNumPoints(1, 1);
  tol[0] = 0.005;
  vTol[0] = 0.001;
  angleTol[0] = 0.5 * M_PI / 180.0;
  waypt[0] = 0;

  // the position doesn't matter
  numTranslationsIgnored = 3;
  ignoreTranslation[0] = triple(1, 0, 0);
  ignoreTranslation[1] = triple(0, 1, 0);
  ignoreTranslation[2] = triple(0, 0, 1);
  numRotationsIgnored = 1;
  updateTarget();
}

int antennaPath::readParams(paramParser *p) {
  // path::readParams() reads waypoints
  const int retval = genericPath::readParams(p);
  p->GET_QUANTITY(az, "rad");
  p->GET_QUANTITY(el, "rad");
  p->QGET_QUANTITY(omega, "rad_per_s");
  p->getQuantity("angleTol", "rad", angleTol[0], 1);
  updateTarget();
  return retval;
}

triple antennaPath::direction(const quaternion &q) {
  return q * triple(0, 0, 1) * ~q;
}

void antennaPath::updateTarget(void) {
  // az and el are relative to the x axis, but the tool points along its z axis;
  // first rotate z to x
  const quaternion rot(cos(M_PI / 4), sin(M_PI / 4) * triple(0, 1, 0));
  const quaternion elRot(cos(el / 2), -sin(el / 2) * triple(0, 1, 0));
  const quaternion azRot(cos(az / 2), sin(az / 2) * triple(0, 0, 1));
  orientation[0] = azRot * elRot * rot;

  // rotations around the direction of the target don't matter, either
  ignoreRotation[0] = direction(orientation[0]);
  computeProjectionMatrix();
}

triple antennaPath::computeRotation(const triple &z1, const triple &z2,
                                    const matrix3 &axes) {
  // v1 and v2 span all axes with a rotation from z1 to z2
  triple v1 = z1 ^ z2;
  triple v2 = z1 + z2;
  if (abs(v2) > 1e-3) {
    if (abs(v1) < 1e-12) return 0;  // they're the same
    v1 = normalize(v1);
    v2 = normalize(v2);
  } else {
    // opposite directions: use any axis that is perpendicular to z1
    v1 =
        normalize(z1 ^ (fabs(z1(0)) < 0.7 ? triple(1, 0, 0) : triple(0, 1, 0)));
    v2 = normalize(z1 ^ v1);
  }

  // use the possible axis that's nearest to v1, the one with the smallest angle
  triple axis = axes * v1;
  if (abs(axis) < 0.01) axis = axes * v2;
  if (abs(axis) < 1e-12) return 0;
  axis = normalize(axis);

  // the angle between z1 and z2, seen along the axis
  const triple vx = z1 - (z1 * axis) * axis;
  if (abs(vx) < 1e-6) return 0;  // the axis can't move z1
  const triple vy = axis ^ vx;
  return atan2(z2 * vy, z2 * vx) * axis;
}

vector antennaPath::computeVel(double dt, quaternion *outputFrame) {
  currentPt = targetPt = 0;
  if (abs(computeOrientationError(endPt->qworld)) <= angleTol[0]) {
    reachedStart = 1;
    reachedEnd = 1;
  }

  // The projection onto the angular velocities that the joints can make, which
  // are the columns of the lower half of the Jacobian.
  const Eigen::MatrixXd J =
      d2kMath::base(*cfg->J).middleRows(endPt->rowOffset + 3, 3);
  Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(J);
  qr.setThreshold(1e-3);
  const Eigen::MatrixXd Q =
      Eigen::MatrixXd(qr.householderQ()).leftCols(qr.rank());
  const Eigen::Matrix3d product = Q * Q.transpose();
  matrix3 axes;
  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 3; c++) axes(r, c) = product(r, c);
  }
  triple rot = computeRotation(direction(endPt->qworld),
                               direction(orientation[0]), axes);

  // The controller reaches the velocity that is commanded now after a time
  // step, so correcting all of the error in one step would never settle; this
  // is critically damped.
  rot /= 4 * dt;
  if (abs(rot) > omega) rot = omega * normalize(rot);
  if (outputFrame) rot = ~*outputFrame * rot * *outputFrame;

  vector dx(6);
  dx = 0;
  for (int i = 0; i < 3; i++) dx(i + 3) = rot(i);
  return dx;
}
