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
//////////////////////////////////////////////////////////////////////

#include <ctrlLocal.h> 
#pragma hdrstop

#include <path.h>
#include <interactivePath.h>

DEFINE_CLASS_ID(interactivePath);

int interactivePath::init(configuration *cfg) {
  if (!path::init(cfg)) {
    logError("interactivePath::init");
    logPrintf("  path::init() failed\n");
    return 0;
  }
  reachedEnd = 0;

  double tempTol = tol[0];
  double tempvTol = vTol[0];
  double tempAngleTol = angleTol[0];

  setNumPoints(1, 1);

  tol[0] = tempTol;
  vTol[0] = tempvTol;
  angleTol[0] = tempAngleTol;

  if (!endPt) {
    logError("interactivePath::init");
    logPrintf("  no end effector assigned\n");
    return 0;
  }

  waypt[0] = endPt->xworld;
  orientation[0] = endPt->qworld;
  stopAtPoint[0] = 1;

  return 1;
}

int interactivePath::getTargetPoint(const triple &pos, const quaternion &q,
				    triple &targetPos, quaternion &targetQ) {
  targetPos = waypt[0];
  targetQ = orientation[0];

  reachedStart = 1;
  reachedEnd = 0;
  targetPt = 0;
  currentPt = 0;

  return 1;
}

int interactivePath::relativeMove(const triple &offset) {
  waypt[0] += offset;
  targetPt = 0;
  return 1;
}

