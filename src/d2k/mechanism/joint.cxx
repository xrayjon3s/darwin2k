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

#include <mechLocal.h>
#pragma hdrstop

#include <collision.h>


//////////////////////////////////////////////////////////////////////
//
//  joint class functions
//
//////////////////////////////////////////////////////////////////////

// creates a new joint.  l1 should be the parent of l2.
/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
joint::joint(joint::jointType t, connection *cn,
	     link &l1, link &l2,
	     tmatrix &m1, tmatrix &m2) {
  c = cn;
  max = cn->max;
  min = cn->min;
  id = cn->id;
  ch = NULL;
  jointIndex = -1;

  mod = (dofModule *)cn->mod;

  type = t;
  l[0] = &l1;
  l[1] = &l2;
  bframe[0] = m1;
  bframe[1] = m2;
  val = 0;
  dval = 0;
  torque = 0;

  if (l[1]->parent != l[0]) {
    logError("joint::joint");
    logPrintf("Error: joint %d (%p) has links reversed (%d -> %d)\n",
	   l[0]->id, l[0], l[0]->id, l[1]->id);
    exit(-1);
  }
  l[1]->parentJoint = this;

  useLimits = cn->useLimits;

  matrixCurrent = false;

#ifdef DEBUG
  logPrintf("joint %d [%c]  min: %.4lf  max: %.4lf\n",
	 id, type == joint::REVOLUTE ? 'R' : 'T', min, max);
#endif
  locked = 0;
  dependent = 0;
  passive = 0;
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void joint::init(void) {
#ifdef DEBUG
  logPrintf("joint %d [%c]  min: %.4lf  max: %.4lf\n",
	 id, type == joint::REVOLUTE ? 'R' : 'T', min, max);
  fflush(stdout);
#endif
}
/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
joint::~joint(void) {
}

triple getVectorFromTmatrix(tmatrix m, int which) {
  triple t;

  t(0) = m[0][which];
  t(1) = m[1][which];
  t(2) = m[2][which];

  return t;
}

// assumes that matrix already represents a pure translation (possibly zero)
// along the z axis for the prismatic case, or a pure rotation about z for
// the revolute case.
void joint::updateMatrix(void) {
  if (matrixCurrent) return;

  if (type == PRISMATIC) {
    xform[2][3] = val;
  } else {
    double cv, sv;
    cv = cos(val);
    sv = sin(val);
    xform[0][0] = cv;
    xform[0][1] = -sv;    
    xform[1][0] = sv;
    xform[1][1] = cv;
  }
  matrixCurrent = true;
}

void joint::update(void) {
  triple x1, x2, y1;

  matrixCurrent = false;
  if (type == PRISMATIC) {
    // compute displacement vector
  } else {
  }

  logError("joint::update");
}

void joint::swapLinks(void) {
  link *ltemp;
  tmatrix mtemp;
  double dtemp;
  
  dtemp = min; min = -max; max = -dtemp;
  ltemp = l[0]; l[0] = l[1]; l[1] = ltemp;
  mtemp = bframe[0]; bframe[0] = bframe[1]; bframe[1] = mtemp;

  /*
  logPrintf("swapLinks: new order = %d->%d\n", l[1]->id, l[0]->id);
  logPrintf("           new limit = %.4lf -> %.4lf\n", min, max);
  */

  if (l[1]->parent != l[0]) {
    logError("joint::swapLinks");
    logPrintf("Found messed up links in swapLinks(): %p -> %p\n",
	   l[0], l[1]);
    *(int *)0 = 69;
  }
  l[1]->parentJoint = this;
}

