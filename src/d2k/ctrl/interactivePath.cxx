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
//   $Id: interactivePath.cxx,v 1.4 2002/01/25 23:27:11 xrayjones Exp $
//
// Change history:
//   $Log: interactivePath.cxx,v $
//   Revision 1.4  2002/01/25 23:27:11  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.3  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <ctrlLocal.h>
#pragma hdrstop

#include <path.h>
#include <interactivePath.h>

DEFINE_CLASS_ID(interactivePath);

int interactivePath::init(std::vector<configuration *> *cfgs) {
  if (!path::init(cfgs)) {
    logError("interactivePath::init");
    logPrintf("  path::init() failed\n");
    return 0;
  }
  reachedStart = 0;
  reachedEnd = 0;

  double tempTol = tol[0];
  double tempvTol = vTol[0];
  double tempAngleTol = angleTol[0];

  setNumPoints(1, 1);

  tol[0] = tempTol;
  vTol[0] = tempvTol;
  angleTol[0] = tempAngleTol;
  targetPt = 0;
  waypt[0] = 0;
  orientation[0] = 0;

  return 1;
}

int interactivePath::getTargetPoint(const triple &pos, const quaternion &q,
                                    triple &targetPos, quaternion &targetQ) {
  if (!reachedStart) {
    if (!endPt) {
      logError("interactivePath::getTargetPoint");
      logPrintf("  no end effector assigned\n");
      return 0;
    }
    waypt[0] = endPt->xworld;
    orientation[0] = endPt->qworld;
  }

  targetPos = waypt[0];
  targetQ = orientation[0];

  reachedStart = 1;
  reachedEnd = 0;
  targetPt = 0;
  currentPt = 0;

  return 1;
}

int interactivePath::relativeMove(const triple &offset) {
  if (!endPt) {
    logError("interactivePath::relativeMove");
    logPrintf("  no end effector assigned\n");
    return 0;
  }

  waypt[0] = endPt->xworld;
  orientation[0] = endPt->qworld;
  stopAtPoint[0] = 1;

  waypt[0] += offset;
  targetPt = 0;
  return 1;
}
