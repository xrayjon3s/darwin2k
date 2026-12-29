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

#include <globals.h>

#include <mathClasses.h>
#include <antennaPath.h>
#include <svdSupport.h>
#include <configuration.h>

//
// computes a rotation that transforms z1 into z2, and whose rotation
// axis lies in the space spanned by Pj (which has the span of the Jacobian)
//
triple antennaPath::computeRotation(triple &z1, triple &z2) {
  triple v1, v2;

  //
  // first, compute v1 and v2, vector spanning all possible rotation
  // axes that will rotate z1 to z2
  //
  if (abs(z1 + z2) > 1e-3) {
    v1 = normalize(z1 ^ z2);
    v2 = normalize(z1 + z2);
  } else {
    v1 = normalize(z1 ^ (z1 + triple(1, 1, 1)));
    if (abs(v1) < 0.01) v1 = normalize(z1 ^ (z1 + triple(1, -1, -1)));
    v2 = normalize(z1 ^ v1);
  }

  /*
  cout << "z1: " << z1 << endl;
  cout << "z2: " << z2 << endl;
  cout << "v1: " << v1 << endl;
  cout << "v2: " << v2 << endl;
  */

  //
  // project v1 onto j1 & j2 to get rotation axis
  //
  triple axis = Pj * v1;
  if (abs(axis) < 0.01) {
    //
    // use v2 instead for better accuracy
    //
    axis = Pj * v2;
  }

  // cout << "axis: " << axis << endl;

  //
  // now, compute rotation angle
  //
  double temp = abs(axis);
  if (temp > 1e-12) {
    axis *= 1.0 / temp;
  } else {
    return triple(0);
  }

  // remove component of z1 along the axis; this serves as the x
  // axis for the rotation
  triple vx = z1 - (z1 * axis) * axis;
  if (abs(vx) < 1e-3) {
    // rotation axis == z1, so just use some other vector that's
    // perpendicular to z1
    vx = v1;
  }

  vx = normalize(vx);
  triple vy = axis ^ vx;

  double dx = z2 * vx;
  double dy = z2 * vy;

  double angle = atan2(dy, dx);

  // cout << "angle " << simTime << " " << angle << endl;

  return axis * angle;
}

triple antennaPath::computeRotation(quaternion &q, quaternion &qd) {
  triple z1, z2;

  z1 = q * triple(0, 0, 1) * ~q;
  z2 = qd * triple(0, 0, 1) * ~qd;

  if (J.nrows() != 3 || J.ncols() != cfg->J->ncols()) {
    J.resize(3, cfg->J->ncols());
  }

  int r, c;

  for (r = 0; r < 3; r++) {
    for (c = 0; c < J.ncols(); c++) {
      J(r, c) = (*cfg->J)(r + endPt->rowOffset + 3, c);
    }
  }

  if (pseudoInverse((~J) * J, JtJinv)) {
    Pj = J * JtJinv * (~J);
    return computeRotation(z1, z2);
  }

  return triple(0);
}

vector antennaPath::computeVel(double dt) {
  triple qdisp(0, 0, 0), pos;
  triple j1, j2;
  int i;
  quaternion q;

  vector dx(6);

  pos = endPt->xworld;
  q = endPt->qworld;
  // endPt->tool->getWorldCoords(pos, q);

  if (targetPt < 0) targetPt = 0;
  qdisp = computeRotation(q, orientation[targetPt]);

  if (abs(makeRotationProjection(qdisp)) <= angleTol) {
    reachedFirstPt = 1;
    if (currentPt < np - 1) {
      currentPt++;
    } else
      reachedEndPt = 1;
  }

  qdisp /= dt;

  double temp = abs(qdisp);

  if (temp > omega) {
    qdisp = omega * qdisp / temp;
  }

  // cout << "qdisp: " << qdisp << endl;

  for (i = 0; i < 3; i++) {
    dx(i) = 0;
    dx(i + 3) = qdisp(i);
  }

  return dx;
}
