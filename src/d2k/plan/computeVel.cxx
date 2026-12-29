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
//   $Id: computeVel.cxx,v 1.3 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: computeVel.cxx,v $
//   Revision 1.3  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

vector path::computeVel(double vel, double omega, double dt) {
  triple qdisp(0, 0, 0), disp;
  quaternion q;
  triple pos;
  int i;

  vector dx(6);

  pos = endPt->xworld;
  q = endPt->qworld;
  // endPt->tool->getWorldCoords(pos, q);

  getClosestPoint(pos);
  getTargetPoint(pos, q);

  lastTarget = targetPt;

  disp = waypt[targetPt] - pos;

  if (vel > 0) {
    if (targetPt < np - 1 && !stopAtPoint[targetPt]) {
      // still have more targets to go to, so use max velocity.
      disp = vel * normalize(disp);
    } else {
      // go at full speed until within a distance of ld from the waypoint.
      double dist = abs(makeProjection(disp));
      if (dist - vel * dt > ld || dist / dt > vel) {
        disp = vel * normalize(disp);
      } else {
        if (targetPt == np - 1) reachedEndPt = 1;
        disp /= dt;
      }
    }
  }

  qdisp = computeOmega(q, orientation[targetPt], dt);

  double temp = abs(qdisp);
  if (temp > omega) {
    qdisp = omega * qdisp / temp;
  }

  for (i = 0; i < 3; i++) {
    dx(i) = disp(i);
    dx(i + 3) = qdisp(i);
  }

  return dx;
}
