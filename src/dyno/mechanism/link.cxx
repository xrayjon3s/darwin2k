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
//   $Id: link.cxx,v 1.35 2002/02/12 06:56:40 xrayjones Exp $
//
// Change history:
//   $Log: link.cxx,v $
//   Revision 1.35  2002/02/12 06:56:40  xrayjones
//   Woo!  Basic Featherstone stuff is working
//
//   Revision 1.34  2002/02/11 05:56:37  xrayjones
//   Working on Featherstone stuff
//
//   Revision 1.33  2002/02/11 01:14:18  xrayjones
//   Adding stuff for Featherstone dynamics algorithm
//
//   Revision 1.32  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <dynoLocal.h>
#pragma hdrstop

#include <time.h>
#include <dynoSvals.h>
#include <dynoSvOps.h>

DEFINE_CLASS_ID(link);
DEFINE_ALLOCATION_LIST(linkForceRecord);

const int linkMinCells = 5;


//////////////////////////////////////////////////////////////////////
// 
// void fastSymMultiplyT(double *result, const double *a, const double *b) 
//  result = a*transpose(b)
//  assumes matrices are 3x3
// 
//////////////////////////////////////////////////////////////////////
static void fastSymMultiplyT(double *result, const double *a, const double *b) {
#if 0
  for (int i = 0; i < 3; i++) {
    result[0] = a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
    result[1] = a[0]*b[3] + a[1]*b[4] + a[2]*b[5];
    result[2] = a[0]*b[6] + a[1]*b[7] + a[2]*b[8];
    a += 3;
    result += 3;
  }
#else
  result[0] = a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
  result[1] = a[0]*b[3] + a[1]*b[4] + a[2]*b[5];
  result[2] = a[0]*b[6] + a[1]*b[7] + a[2]*b[8];
  result[3] = a[3]*b[0] + a[4]*b[1] + a[5]*b[2];
  result[4] = a[3]*b[3] + a[4]*b[4] + a[5]*b[5];
  result[5] = a[3]*b[6] + a[4]*b[7] + a[5]*b[8];
  result[6] = a[6]*b[0] + a[7]*b[1] + a[8]*b[2];
  result[7] = a[6]*b[3] + a[7]*b[4] + a[8]*b[5];
  result[8] = a[6]*b[6] + a[7]*b[7] + a[8]*b[8];
#endif	
}

//////////////////////////////////////////////////////////////////////
// 
// void fastSymMultiply(double *result, const double *a, const double *b)
//   result = a*b
//   assumes matrices are 3x3
//   NOTE: assumes result is symmetric (which is true since we're
//   just using this for inertia matrices)
// 
//////////////////////////////////////////////////////////////////////
static void fastSymMultiply(double *result, const double *a, const double *b) {
#if 0
  for (int i = 0; i < 3; i++) {
    result[0] = a[0]*b[0] + a[1]*b[3] + a[2]*b[6];
    result[1] = a[0]*b[1] + a[1]*b[4] + a[2]*b[7];
    result[2] = a[0]*b[2] + a[1]*b[5] + a[2]*b[8];
    a += 3;
    result += 3;
  }
#else
    result[0] = a[0]*b[0] + a[1]*b[3] + a[2]*b[6];
    result[1] = a[0]*b[1] + a[1]*b[4] + a[2]*b[7];
    result[2] = a[0]*b[2] + a[1]*b[5] + a[2]*b[8];
    //result[3] = a[3]*b[0] + a[4]*b[3] + a[5]*b[6];
    result[3] = result[1];
    result[4] = a[3]*b[1] + a[4]*b[4] + a[5]*b[7];
    result[5] = a[3]*b[2] + a[4]*b[5] + a[5]*b[8];
    //result[6] = a[6]*b[0] + a[7]*b[3] + a[8]*b[6];
    //result[7] = a[6]*b[1] + a[7]*b[4] + a[8]*b[7];
    result[6] = result[2];
    result[7] = result[5];
    result[8] = a[6]*b[2] + a[7]*b[5] + a[8]*b[8];
#endif
}

//////////////////////////////////////////////////////////////////////
// 
// void computeWorldspaceInertia(const matrix &r, matrix &I, 
//                               const matrix &Ibody)
//  assumes matrices are 3x3
// 
//////////////////////////////////////////////////////////////////////
void computeWorldspaceInertia(const matrix &r, matrix &I, 
			      const matrix &Ibody) {
  static double temp[9];

  fastSymMultiplyT(temp, Ibody.elem(), r.elem());
  fastSymMultiply(I.elem(), r.elem(), temp);
}



//////////////////////////////////////////////////////////////////////
//
// link class functions
//
//////////////////////////////////////////////////////////////////////

/////////////////////////////////////////////////////////////////////////////
//
// link::link(void)
//
/////////////////////////////////////////////////////////////////////////////
link::link(void) {
  parent = NULL;
  parentJoint = NULL;
  parts = new ptrList(3);
  joints = new ptrList(2);
  children = new ptrList(2);
  msegs = new ptrList(2);
  mpolyList = new ptrList(3); 
  frecs = new ptrList(10);
  dpolyList = NULL;
  bpolyList = NULL;
  idx = -1;

  I.resize(3, 3);
  r.resize(3, 3);
  Ibody.resize(3, 3);
  Iinv.resize(3, 3);
  IbodyInv.resize(3, 3);

  mass = 0;
  com = 0;
  I = 0;
  Q = 0;
  r = matrix(Q);
  Ibody = 0;
  cdb = NULL;
  Zsa.resize(6); 
  Isa.resize(6, 6);
  sa.resize(6);
  csa.resize(6);
  Zsa = 0;
  sa = 0;
  csa = 0;

  FS = NS = vDotS = vcDotS = omegaDotS = NULL;
}

int allocCount = 0;

/////////////////////////////////////////////////////////////////////////////
//
// link::~link(void)
// note: deletes parts belonging to the link
//
/////////////////////////////////////////////////////////////////////////////
link::~link(void) {
  int i;

  // this will delete force records
  clearForceAccumulators();
  delete frecs;

  // delete parts
  for (i = 0; i < parts->n; i++) {
    getPart(i)->l = NULL;
    delete getPart(i);
  }

  for (i = 0; i < msegs->n; i++) {
    delete getOwnerSegment(i);
  }
  delete msegs;

  if (bpolyList) delete bpolyList;
  if (dpolyList) delete dpolyList;

  delete mpolyList;
  delete parts;
  delete joints;
  delete children;
}

//////////////////////////////////////////////////////////////////////
// 
// void link::clearForceAccumulators(void);
// 
//////////////////////////////////////////////////////////////////////
void link::clearForceAccumulators(void) {
  int i;

  for (i = 0; i < frecs->n; i++) {
    delete getForceRecord(i);
  }
  frecs->clear();

  for (i = 0; i < numParts(); i++) {
    getPart(i)->frecs = NULL;
  }

  Fext = 0;
  Next = 0;
}


//////////////////////////////////////////////////////////////////////
//
// link::addMPoly(mpoly *poly, int whichType)
//
//////////////////////////////////////////////////////////////////////
int link::addMPoly(mpoly *mp, mpolyType whichType) {
  switch(whichType) {
  case DEFAULT:
    mpolyList->addPtr(mp);
    break;

  case BOUNDING:
    if (!bpolyList) bpolyList = new ptrList(10);
    bpolyList->addPtr(mp);
    break;

  case DISPLAY:
    if (!dpolyList) dpolyList = new ptrList(10);
    dpolyList->addPtr(mp);
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// link::addMPoly(mpoly *poly, tmatrix &m, mpolyType whichType)
//   transforms poly's coords by m and adds poly
//   NOTE: this function doesn't make a copy of poly
//
//////////////////////////////////////////////////////////////////////
int link::addMPoly(mpoly *poly, const tmatrix &m, mpolyType whichType) {
  poly->transform(m);
  addMPoly(poly, whichType);

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// void link::createGeometryFromParts(void)
//
//////////////////////////////////////////////////////////////////////
void link::createGeometryFromParts(void) {
  int i, j;
  int makeBoundingPolys = 0;
  int makeDisplayPolys = 0;
  

  for (i = 0; i < parts->n; i++) {
    part *p = getPart(i);

    if (p->mpolyList) {
      for (j = 0; j < p->mpolyList->n; j++) {
	mpoly *mp = p->getMPoly(j);
	p->l->addMPoly(mp, p->toLink);
      }
    }

    // if any of the parts have bounding or display models,
    // create bounding or display models for the entire link
    makeBoundingPolys |= (p->bpolyList ? 1 : 0);
    makeDisplayPolys |= (p->dpolyList ? 1 : 0);
  }

  if (makeBoundingPolys) {
    for (i = 0; i < parts->n; i++) {
      part *p = getPart(i);

      if (p->bpolyList) {
	  
	// if bpolyList is non-NULL, use the polyhedrons in it.  
	// otherwise, the part doesn't appear in the low-detail model
	// NOTE: the last argument of '1' means it's a low-detail poly
	for (j = 0; j < p->bpolyList->n; j++) {
	  p->l->addMPoly(p->getBPoly(j), p->toLink, BOUNDING);
	}
      } else {
	// no low-detail model, so use normal one.
	// note that each mpoly has already been transformed
	// to be in link coordinates (in the first loop in this
	// function)
	
	if (p->mpolyList) {
	  for (j = 0; j < p->mpolyList->n; j++) {
	    mpoly *mp = p->getMPoly(j);
	    p->l->addMPoly(mp, BOUNDING);
	  }
	}
      }
    }
  }

  if (makeDisplayPolys) {
    for (i = 0; i < parts->n; i++) {
      part *p = getPart(i);

      if (p->dpolyList) {
	  
	// if dpolyList is non-NULL, use the polyhedrons in it.  
	// otherwise, the part doesn't appear in the low-detail model
	// NOTE: the last argument of '1' means it's a low-detail poly
	for (j = 0; j < p->dpolyList->n; j++) {
	  p->l->addMPoly(p->getDPoly(j), p->toLink, DISPLAY);
	}
      } else {
	// no low-detail model, so use normal one.
	// note that each mpoly has already been transformed
	// to be in link coordinates (in the first loop in this
	// function)
	
	if (p->mpolyList) {
	  for (j = 0; j < p->mpolyList->n; j++) {
	    mpoly *mp = p->getMPoly(j);
	    p->l->addMPoly(mp, DISPLAY);
	  }
	}
      }
    }
  }
}

//////////////////////////////////////////////////////////////////////
// 
// void finalizeInertials(double mass, triple &com, matrix &Ibody)
// 
//////////////////////////////////////////////////////////////////////
static void finalizeInertials(double mass, triple &com, matrix &Ibody) {
  // compute the new com
  com /= mass;

  // whip out that Parallel Axis Theorem to fix things up now
  // that we know the com
  Ibody(0, 0) -= mass*(com(1)*com(1) + com(2)*com(2));
  Ibody(1, 1) -= mass*(com(0)*com(0) + com(2)*com(2));
  Ibody(2, 2) -= mass*(com(0)*com(0) + com(1)*com(1));

  Ibody(0, 1) += mass*com(0)*com(1);
  Ibody(0, 2) += mass*com(0)*com(2);
  Ibody(1, 2) += mass*com(1)*com(2);

  Ibody(1, 0) = Ibody(0, 1);
  Ibody(2, 0) = Ibody(0, 2);
  Ibody(2, 1) = Ibody(1, 2);

}

//////////////////////////////////////////////////////////////////////
// 
// int link::computeInertialsVolInt(void)
//   computes mass & inertia matrices
// 
//////////////////////////////////////////////////////////////////////
int link::computeInertialsVolInt(void) {
  int i;
  matrix polyI(3, 3);
  triple polyCom;
  double polyMass;

  Ibody = 0;
  com = 0;
  mass = 0;

  for (i = 0; i < parts->n; i++) {
    part *p = getPart(i);
    p->mass = 0;
    p->com = 0;
    p->Ibody = 0;
  }

  // compute poly inertial props relative to (0, 0, 0) and sum them
  for (i = 0; i < mpolyList->n; i++) {
    mpoly *mp = (mpoly *)(mpolyList->list[i]);
    ::computeInertialsVolInt(mp, polyMass, polyCom, polyI, 0);
    mass += polyMass;
    com += polyCom*polyMass;
    Ibody += polyI;

    if (mp->p) {
      mp->p->mass += polyMass;
      mp->p->com += polyCom*polyMass;
      mp->p->Ibody += polyI;
    }
  }

  finalizeInertials(mass, com, Ibody);

  for (i = 0; i < parts->n; i++) {
    part *p = getPart(i);
    if (p->mpolyList && p->mpolyList->n > 0) {
      finalizeInertials(p->mass, p->com, p->Ibody);
    }
  }

  if (!inverse(IbodyInv, Ibody)) {
    logError("couldn't invert Ibody in link::computeInertials.");
    LPRINT_MATRIX(Ibody);
    IbodyInv.makeIdentity();
    IbodyInv *= 1e6;
    if (mass < 1e-6) mass = 1e-6;
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
// 
// int link::processPolyGeometry(void)
// 
//////////////////////////////////////////////////////////////////////
int link::processPolyGeometry(void) {
  int i;

  for (i = 0; i < numPolys(); i++) {
    getMPoly(i)->process();
  }

  computeInertialsVolInt();
#if 0
  logPrintf("Inertials from volInt:\n");
  logPrintf("mass: %.3f\n", mass);
  PRINT_TRIPLE(com);
  PRINT_MATRIX(Ibody);
  PRINT_MATRIX(IbodyInv);

  computeInertials();
  logPrintf("Inertials from sampling:\n");
  logPrintf("mass: %.3f\n", mass);
  PRINT_TRIPLE(com);
  PRINT_MATRIX(Ibody);
  PRINT_MATRIX(IbodyInv);
#endif
  if (bpolyList) {
    for (int i = 0; i < bpolyList->n; i++) {
      getBPoly(i)->process();
    }
  }

  if (dpolyList) {
    for (int i = 0; i < dpolyList->n; i++) {
      getDPoly(i)->process();
    }
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
// 
// linkForceRecord *link::addForceRecord(const triple &f, const triple &pt, 
//                  	        const triple &N, part *p = NULL,
//                      	    int isDistributedForce)
// 
//////////////////////////////////////////////////////////////////////
linkForceRecord *link::addForceRecord(const triple &f, const triple &pt, 
				      const triple &N, part *p,
				      int isDistributedForce) {
  linkForceRecord *rec;

  if (isDistributedForce) {
    // evenly distributed force among parts, weighted by mass
    
    int i;

    for (i = 0; i < numParts(); i++) {
      rec = new linkForceRecord;
      p = getPart(i);
      double ratio = p->mass/mass;

      rec->f = f*ratio;
      rec->pt = T(p->com);
      rec->n = N*ratio;
      rec->p = p;

      frecs->addPtr(rec);
      rec->next = p->frecs;
      p->frecs = rec;
    }
  } else {
    // force is applied to one part
    rec = new linkForceRecord;

    /// arbitrarily apply the force to part 0 if no part was specified
    if (!p) p = getPart(0);

    rec->f = f;
    rec->pt = pt;
    rec->n = N;
    rec->p = p;

    rec->next = p->frecs;
    p->frecs = rec;

    frecs->addPtr(rec);
  }

  return rec;
}


//////////////////////////////////////////////////////////////////////
// 
// int link::computeConnectionForces(void)
// 
//////////////////////////////////////////////////////////////////////
int link::computeConnectionForces(void) {
  int i;
  int retval = 1;

  part *rootPart = getPart(0);
  if (!rootPart) return 1;

  if (rootPart->root) rootPart = rootPart->root;

  if (!vcDotS) {
    logError("link::computeConnectionForces");
    logPrintf("	 dynamic equations not yet allocated\n");
    return 0;
  }

  // compute link acceleration 
  triple vcDot(0), omegaDot(0);
  if (vcDotS->isSet()) vcDot = vcDotS->collapse(*mech->systemAcc);
  if (omegaDotS->isSet()) omegaDot = omegaDotS->collapse(*mech->systemAcc);
  triple dummy;
  
  // compute connector forces recursively
  retval = rootPart->computeConnectionForces(vcDot, omegaDot, dummy);

  if (!retval) {
    logError("link::computeConnectionForces");
    logPrintf("	 part::computeConnectionForces() failed\n");
  }

  return retval;
}

/////////////////////////////////////////////////////////////////////////////
//
// void link::updateParentTransform(void)
//
/////////////////////////////////////////////////////////////////////////////
void link::updateParentTransform(void) {
  int i;
  joint *j;

  if (!parent) { 
  } else {
    if (!parentJoint) {
      logWarning("link::updateParentTransform");
      logPrintf("  parentJoint not set.\n");
      fflush(stdout);
      for (i = 0; i < joints->n; i++) {
	j = getJoint(i);
	if (j->l0 == parent) {
	  parentJoint = j;
	  break;
	} else if (j->l1 == parent) {
	  logError("link::updateParentTransform");
	  logPrintf("  joint %d (%p) has links reversed (%d ->%d)\n",
		    j->offset, j, idx, parent->idx);
	  logPrintf("  (%p -> %p)\n", this, parent);
	  fflush(stdout);
	  exit(-1);
	}
      }
      if (!parentJoint) {
	logError("link::updateParentTransform");
	logPrintf("  couldn't find parentJoint for link %d (%p).\n", 
	       idx, this);
	logPrintf("  parent = %d (%p)\n", parent->idx, parent);
	fflush(stdout);
	exit(-1);
      }
    }
    toParent = parentJoint->bframe0*parentJoint->xform*
      tmatrix::inverse(parentJoint->bframe1); 
  }
}

/////////////////////////////////////////////////////////////////////////////
//
// void link::setOriginPose(tmatrix &t)
//
/////////////////////////////////////////////////////////////////////////////
void link::setOriginPose(tmatrix &t) {
  Q = t;
  r = t;
  x = r*com;
  x(0) += t(0, 3);
  x(1) += t(1, 3);
  x(2) += t(2, 3);
  computeWorldspaceInertia(r, I, Ibody);
  computeWorldspaceInertia(r, Iinv, IbodyInv);
  if (mech && mech->verboseLevel >= SO_SUPER_ULTRA_MEGA_TURBO_SPEW) {
    logPrintf("link %d:\n", idx);
    PRINT_QUATERNION(Q);
    PRINT_MATRIX(r);
    PRINT_MATRIX(I);
    PRINT_MATRIX(Ibody);
  }
}

/////////////////////////////////////////////////////////////////////////////
//
// void link::getOriginPose(tmatrix &t)
//
/////////////////////////////////////////////////////////////////////////////
void link::getOriginPose(tmatrix &t) {
  triple offset = x - r*com;
  composeTmatrix(t, r, offset);
}

static inline unsigned long keyFromPart(part *p) {
  return ((unsigned long)p) >> 2;
}

void link::recursePartGraph(part *p, ownerSegment *ms, ptrHash *visited) { 
  if (!ms) {
    ms = new ownerSegment(p->owner);
    msegs->addPtr(ms);
  }

  for (int i = 0; i < p->connectors->n; i++) {
    connector *c = p->getConnector(i);


    connector *c2 = c->getOtherConnector();
    if (!c2) continue;

    part *p2 = c->getOtherPart();

    if (p2->owner != p->owner) {
      // connected to another owner, so record this connection

      ms->connectors.addPtr(c);
      if (p2->l == this && !visited->addPtr(p2, keyFromPart(p2))) { 
	// only recurse to other part if it's part of this link and
	// we haven't visited it.
	recursePartGraph(p2, NULL, visited);
      }
    } else if (p2->l != this) {
      ms->connectors.addPtr(c);
    } else if (!visited->addPtr(p2, keyFromPart(p2))) {
      // connected to another part w/ same owner & same link, so just recurse
      recursePartGraph(p2, ms, visited);
    }
  }
}

//////////////////////////////////////////////////////////////////////
// 
// void link::groupOwnerSegments(void)
// 
//////////////////////////////////////////////////////////////////////
void link::groupOwnerSegments(void) {
  ptrHash visited(7);

  visited.addPtr(getPart(0), keyFromPart(getPart(0)));
  recursePartGraph(getPart(0), NULL, &visited);

  for (int i = 0; i < msegs->n; i++) {
    ownerSegment *ms = getOwnerSegment(i);
    // FINISH (?)
    /*
    for (int j = 0; j < ms->connectors.n; j++) {
      connector *c = ms->getConnector(j);
    }	
    */
  }
  fflush(stdout);
}

//////////////////////////////////////////////////////////////////////
// 
// int link::rotatePartTree(part *newParent)
// 
//////////////////////////////////////////////////////////////////////
int link::rotatePartTree(part *newParent) {
  part *oldParent;
  int i;

#if (DYNO_GRAPH_DEBUG >= 2) 
  logPrintf("rotating tree: new parent = %p (%s)\n", newParent, 
	    newParent->name);
#endif

  if (newParent->l != this) {
    logError("link::rotatePartTree");
    logPrintf("  part %p(%s)'s link is incorrectly set to %p (should be %p)\n",
	      newParent, newParent->name, newParent->l, this);
    return 0;
  }

  oldParent = newParent->parent;
  if (!oldParent) {
    return 1;
  }

  oldParent->children->removePtr(newParent);

  if (oldParent->parent) {
    if (!rotatePartTree(oldParent)) return 0;
  }
  oldParent->parentConnector = NULL;

  oldParent->parent = newParent;
  newParent->children->addPtr(oldParent);
  return 1;
}

//////////////////////////////////////////////////////////////////////
// 
// int link::fixConnections(part *p)
// 
//////////////////////////////////////////////////////////////////////
int link::fixConnections(part *p) {
  int i;


#if (DYNO_GRAPH_DEBUG >= 2)
  logPrintf("link %d: fixing connections for part %p (%s)\n", idx,
	    p, p->name);
  logPrintf("  parent = %p (%s)\n", p->parent, 
	    p->parent ? p->parent->name : "nil");
  if (p->parent == p) {
    logError("link::fixConnections");
    logPrintf("  part %p (%s)'s parent is itself\n", p, p->name);
    return 0;
  }

#endif

  for (i = 0; i < p->numConnectors(); i++) {
    connector *c = p->getConnector(i);
    connection *cn = c->getConnection();
    if (!cn || cn->isJoint()) continue;

    part *otherPart = c->getOtherPart();

    if (c->p != p) {
      logError("link::fixConnections");
      logPrintf("  connector %d->p = %p (%s) (should be %p(%s))\n",
		c, c->p, c->p->name, p, p->name);
    }

    if (otherPart == p) {
      logError("link::fixConnections");
      logPrintf("  part %p (%s) connector %d is screwed up\n", 
		p, p->name, i);
      return 0;
    }

#if (DYNO_GRAPH_DEBUG >= 2)
    logPrintf("otherPart->l = %p (%d)  this = %p (%d)\n",
	      otherPart->l, otherPart->l->idx, this, idx);

    logPrintf("connector %d: otherPart = %p (%s)\n",
	      i, otherPart, otherPart->name);
    logPrintf("  otherPart->parent = %p (%s)\n",
	      otherPart->parent, 
	      otherPart->parent ? otherPart->parent->name : "(nil)"); 
    if (otherPart->l != this) {
      logError("link::fixConnections");
      logPrintf("  connection %p is not a joint, but part %p (%s)\n",
		cn, otherPart, otherPart->name);
      logPrintf("  belongs to link %p (should be %p)\n", otherPart->l, this);
      return 0;
    }

    if (!otherPart) {
      logError("link::fixConnections");
      logPrintf("  otherPart is NULL even though connection isn't\n");
      return 0;
    }
#endif

    if (otherPart->parent == p) {
      if (p->parent == otherPart) {
	logError("link::fixConnections");
	logPrintf(" parts %p (%s) and %p (%s) have mutual parent pointers\n",
		  p, p->name, otherPart, otherPart->name);
	return 0;
      }

      // otherPart is a child of p; make sure that cn->c0 is c
      
      if (cn->c0 != c) {
	cn->swapConnectors();

	if (cn->isJoint()) {
	  joint *jt = (joint *)cn;
	  jt->l0 = cn->c0->p->l;
	  jt->l1 = cn->c1->p->l;
	}
      }

      connector *otherConnector = c->getOtherConnector();
#if (DYNO_GRAPH_DEBUG >= 1)

      if (otherPart->parentConnector && 
	  otherPart->parentConnector != otherConnector) {
	logError("link::fixConnections");
	logPrintf("  link %d, part %d (%s) already has a parentConnector %p\n",
		  idx, otherPart, otherPart->name,
		  otherPart->parentConnector);
	logPrintf("  should be to %p (%s) or nil\n", p, p->name);
	return 0;
      }
#endif
      otherPart->parentConnector = otherConnector;
      logPrintf("setting %p (%s) parentConnector to %p (-> %p (%s))\n",
		otherPart, otherPart->name,
		otherConnector,
		otherConnector->getOtherPart(),
		otherConnector->getOtherPart()->name);
      if (!fixConnections(otherPart)) {
	return 0;
      }
    } 
#if DEBUG
    else if (p->parent == otherPart) {
      // this should be fixed already; just check
      if (cn->c1 != c) {
	logError("link::fixConnections");
	logPrintf("  parent = %p (%s), but connection is reversed\n",
		  parent->name);
      }
    }
#endif	
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
// 
// int link::setRootPart(part *newRoot)
// 
//////////////////////////////////////////////////////////////////////
int link::setRootPart(part *newRoot) {
  int i, j;

  logPrintf("link %d: setting new root to %p (%s)\n",
	    idx, newRoot, newRoot->name);

  if (!rotatePartTree(newRoot)) {
    logError("link::setRootPart");
    logPrintf("  rotateTree() failed for part %p (%s)\n", newRoot,
	      newRoot->name);
    return 0;
  }
  newRoot->parent = NULL;

  for (i = 0; i < numParts(); i++) {
    getPart(i)->root = newRoot;
    getPart(i)->parentConnector = NULL;
  }

  if (!fixConnections(newRoot)) {
    logError("link::setRootPart");
    logPrintf("  fixConnections() failed\n");
    return 0;
  }
  
  return 1;
}


//////////////////////////////////////////////////////////////////////
// dynamics methos
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// int link::allocateEquations(int size) - allocate equations
//
//////////////////////////////////////////////////////////////////////
int link::allocateEquations(int size) {
  if (FS) {
    logError("link::allocateEquations");
    logPrintf("  svals are already non-NULL.\n");
    return 0;
  }

  FS = new svTripleResult(size);
  NS = new svTripleResult(size);
  vcDotS = new svTripleResult(size);
  vDotS = new svTripleResult(size);
  omegaDotS = new svTripleResult(size);

  FS->name = "FS";
  NS->name = "NS";
  vcDotS->name = "vcDotS";
  vDotS->name = "vDotS";
  omegaDotS->name = "omegaDotS";

  FS->ref();
  NS->ref();
  vcDotS->ref();
  vDotS->ref();
  omegaDotS->ref();

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int link::freeEquations(void)
//
//////////////////////////////////////////////////////////////////////
int link::freeEquations(void) {
  if (FS) FS->unref();
  if (NS) NS->unref();
  if (vcDotS) vcDotS->unref();
  if (vDotS) vDotS->unref();
  if (omegaDotS) omegaDotS->unref();

  FS = NS = vcDotS = vDotS = omegaDotS = NULL;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int link::createEquations(void)
//
//////////////////////////////////////////////////////////////////////
int link::createEquations(void) {
  int i;
  int retval = 1;

  if (!FS) {
    if (!allocateEquations(mech->systemDOFs)) {
      logError("link::createEquations");
      logPrintf("  allocateEquations failed\n");
      return 0;
    }
  }

  if (mech->verboseLevel >= SO_ULTRASPEW) {
    logPrintf("link::createEquations: link %d\n", idx);
  }

  if (vcDotS->isSet()) *FS = (*vcDotS * mass) - Fext;
  if (omegaDotS->isSet()) *NS = (I * (*omegaDotS) + inertialGunk) - Next;

  for (i = 0; i < joints->n; i++) {
    joint *jt = getJoint(i);
    if (jt->l0 == this) {
      if (mech->verboseLevel >= SO_ULTRASPEW) {
	logPrintf("  link %d calling jt%d->createEquations\n", 
		  idx, getJoint(i)->idx);
      }
      if (!jt->createEquations()) {
	retval = 0; 
	break;
      }
      if (!parentJoint) {
	// this is a mobile root link; we need to add reaction
	// forces from joints
	if (FS->isSet()) *FS += *jt->f;
	if (NS->isSet()) *NS += *jt->n + (jt->p ^ *jt->f);
      }
    }
  }


  if (!retval) {
    logError("link::createEquations");
    logPrintf("  joint::createEquations() failed\n");
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int link::resizeEquations(void)
//
//////////////////////////////////////////////////////////////////////
int link::resizeEquations(int newSize) {
  if (!FS) {
    logError("link::resizeEquations");
    logPrintf("  equations haven't been allocated (or have been mangled)\n");
    return 0;
  }

  if (FS->n != newSize+1) FS->resize(newSize+1);
  if (NS->n != newSize+1) NS->resize(newSize+1);
  if (vcDotS->n != newSize+1) vcDotS->resize(newSize+1);
  if (vDotS->n != newSize+1) vDotS->resize(newSize+1);
  if (omegaDotS->n != newSize+1) omegaDotS->resize(newSize+1);

  return 1;
}

int link::setDynamicValues(int omegaOnly) {
  int i;
  int retval = 1;

  // FIXME
  /*
  if (!omegaOnly) {
    inertialGunk = omega ^ (I*omega);
  }
  */

  inertialGunk = omega ^ (I*omega);

  for (i = 0; i < joints->n; i++) {
    if (getJoint(i)->l0 == this) {
      retval &= getJoint(i)->setDynamicValues(omegaOnly);
    }
  }

  return retval;
}

int link::printDynamics(int printValue) const {
  int i;

  logPrintf("link %d: \n", idx);
  PRINT_TRIPLE(x);
  PRINT_TRIPLE(v);
  PRINT_TRIPLE(omega);
  vDotS->print(printValue);
  vcDotS->print(printValue);
  omegaDotS->print(printValue);
  FS->print(printValue);
  NS->print(printValue);
  PRINT_TRIPLE(inertialGunk);
  PRINT_TRIPLE(Fext);
  PRINT_TRIPLE(Next);
  if (printValue) {
    PRINT_MATRIX(I);
    logPrintf("mass: %g\n", mass);
  }

  logPrintf("connected to %d joint(s): ", joints->n);
  for (i = 0; i < joints->n; i++) {
    logPrintf("%d ", getJoint(i)->idx);
  }
  logPrintf("\n");

  for (i = 0; i < joints->n; i++) {
    if (getJoint(i)->l0 == this) {
      getJoint(i)->printDynamics(printValue);
    }
  }
  return 1;
}

void link::printDynamicsFlags(void) const {
  int i;

  logPrintf("link %d: \n", idx);
  vDotS->printFlags();
  vcDotS->printFlags();
  omegaDotS->printFlags();
  FS->printFlags();
  NS->printFlags();

  logPrintf("connected to %d joint(s): ", joints->n);
  for (i = 0; i < joints->n; i++) {
    logPrintf("%d ", getJoint(i)->idx);
  }
  logPrintf("\n");

  for (i = 0; i < joints->n; i++) {
    if (getJoint(i)->l0 == this) {
      getJoint(i)->printDynamicsFlags();
    }
  }
}

int link::computeDynamicsF(void) {
  int retval = 1;
  int i;

  //logPrintf("link %d:\n", idx);

  // FIXME - need to add in joint friction torque
  Zsa.setSV(-Fext, (omega ^ (I*omega)) - Next);
  if (parentJoint) {
    retval &= parentJoint->computeCoriolisForceAndSA(csa);
  } else {
    csa = 0;
  }

  Isa = 0;
  Isa.setBlock(I, 3, 0);
  Isa(0, 3) = mass;
  Isa(1, 4) = mass;
  Isa(2, 5) = mass;

  /*
  PRINT_VECTOR(Zsa);
  PRINT_VECTOR(csa);
  PRINT_MATRIX(Isa);
  */

  for (i = 0; i < children->n; i++) {
    retval &= getChild(i)->computeDynamicsF();
  }

  return retval;
}



//////////////////////////////////////////////////////////////////////
// old inertial stuff
//////////////////////////////////////////////////////////////////////


#if OLD_LINK_INERTIALS
class intersection {
public:
  double x, y, z;
  mpoly *mp;
  intersection *next;

  intersection(double X, double Y, double Z, mpoly *MP) {
    x = X;
    y = Y;
    z = Z;
    mp = MP;
  }
};

static intersection *freeIntersectionList = NULL;

static intersection *newIntersection(double X, double Y, double Z, 
				     mpoly *MP) {
  if (freeIntersectionList) {
    intersection *i = freeIntersectionList;
    freeIntersectionList = freeIntersectionList->next;
    i->x = X;
    i->y = Y;
    i->z = Z;
    i->mp = MP;
    return i;
  }
  intersection *i = new intersection(X, Y, Z, MP);
  return i;
}

static void deleteIntersection(intersection *i) {
  i->next = freeIntersectionList;
  freeIntersectionList = i;
}

int computePolyGridSize(ptrList *mpolyList,
			int ncells[2],
			triple &min, triple &max,
			double cellDim[2]) {
  int j;
  
  if (mpolyList->n == 0) {
    bzero(ncells, 2*sizeof(int));
    min = 0;
    max = 0;
    cellDim[0] = cellDim[1] = 0;
    return 0;
  }

  for (j = 0; j < mpolyList->n; j++) {
    mpoly *mp = (mpoly *)(mpolyList->list[j]);

    if (j == 0) {
      min = mp->min;
      max = mp->max;
      continue;
    }

    if (mp->min(0) < min(0)) min(0) = mp->min(0);
    if (mp->min(1) < min(1)) min(1) = mp->min(1);
    if (mp->min(2) < min(2)) min(2) = mp->min(2);

    if (mp->max(0) > max(0)) max(0) = mp->max(0);
    if (mp->max(1) > max(1)) max(1) = mp->max(1);
    if (mp->max(2) > max(2)) max(2) = mp->max(2);
  }
  
  double area = (max(1)-min(1))*(max(0)-min(0));
  double cellDensity = linkNumCells/area;
  cellDensity = sqrt(cellDensity);
  ncells[0] = (int)((max(0)-min(0))*cellDensity);
  ncells[1] = (int)((max(1)-min(1))*cellDensity);
  //logPrintf("ncells: %d %d\n", ncells[0], ncells[1]);
  if (ncells[0] < linkMinCells) ncells[0] = linkMinCells;
  if (ncells[1] < linkMinCells) ncells[1] = linkMinCells;
  cellDim[0] = (max(0)-min(0))/ncells[0];
  cellDim[1] = (max(1)-min(1))/ncells[1];
  //logPrintf("ncells: %d %d\n", ncells[0], ncells[1]);
  //logPrintf("cellDim: %f %f\n", cellDim[0], cellDim[1]);

  return 1;
}

int intersectionCmpFunc(const void *pt1, const void *pt2) {
  const intersection **p1 = (const intersection **)pt1;
  const intersection **p2 = (const intersection **)pt2;

  if ((*p1)->z < (*p2)->z) return -1;
  else if ((*p1)->z > (*p2)->z) return 1;
  return 0;
}

int link::computeIntersections(ptrList *mpolyList, ptrList *intersections,
			       double x, double y) {
  int i, j;

  intersections->n = 0;

  // first, compute intersection of line through (x, y) and polyhedra
  // faces
  for (i = 0; i < mpolyList->n; i++) {
    int polyIntersections = 0;

    mpoly *mp = (mpoly *)(mpolyList->list[i]);
    // note: already assured (by caller) that x is within range of mpoly
    if (y >= mp->min(1) && y < mp->max(1)) {
      for (j = 0; j < mp->nfaces; j++) {
	double z;
	polyhedronFace *f = &mp->faces[j];

	if (x >= f->min(0) && y >= f->min(1) &&
	    x < f->max(0) && y < f->max(1) && 
	    f->computeIntersection(x, y, &z)) {
	  intersection *i = newIntersection(x, y, z, mp);
	  intersections->addPtr(i);
	  polyIntersections++;
	}
      }
      if (polyIntersections & 1) {
	for (j = 0; j < polyIntersections; j++) {
	  intersection *ip = (intersection *)
	    (intersections->list[intersections->n - j - 1]);
	  delete ip;
	}
	intersections->n -= polyIntersections;
      }
    }
  }

  //logPrintf("  intersections: %d\n", myIntersections.n);

  if (intersections->n == 0) return 0;
  
  if ((intersections->n & 1) != 0) {
    logError("computeIntersections");
    logPrintf("odd number of intersections %d pt = (%.6f, %.6f)!\n",
	      intersections->n, x, y);
    return 0;
  }

  //
  // now sort the list according to increasing Z
  intersections->sort(intersectionCmpFunc);

  static ptrList insidePolys(20);
  int inside = 0;
  int numIntersections = intersections->n;

  insidePolys.n = 0;

  for (i = 0; i < intersections->n; i++) {
    intersection *ip = (intersection *)(intersections->list[i]);

    if (!inside) {
      // now inside; keep track of which poly we're in
      insidePolys.addPtr(ip->mp);
      inside = 1;
    } else {
      // already inside; need to see if we're inside *another* poly,
      // leaving a poly but still inside (e.g. overlapping polyhedra),
      // or leaving the last poly
      if (insidePolys.isPresent(ip->mp)) {
	// already inside ip->mp; we are leaving it now, 
	// so remove it from the lsit
	insidePolys.removePtr(ip->mp);
	if (insidePolys.n == 0) {
	  // that was the last poly; we're outside now
	  inside = 0;
	} else {
	  // still inside; this is an internal point, so remove it
	  deleteIntersection(ip);
	  numIntersections--;
	  intersections->list[i] = NULL;
	}
      } else {
	// entering another poly; don't need this point
	insidePolys.addPtr(ip->mp);
	intersections->list[i] = NULL;
	deleteIntersection(ip);
	numIntersections--;
      }
    }
  }

  j = 0;
  for (i = 0; j < numIntersections; i++) {
    if (intersections->list[i]) {
      if (j < i) {
	intersections->list[j] = intersections->list[i];
      }
      j++;
    }
  }
  intersections->n = numIntersections;

  if ((numIntersections & 1) != 0) {
    logError("computeIntersections");
    logPrintf("odd number of intersections %d after fixing list!\n",
	      intersections->n);
    return 0;
  }

  
  return 1;
}

int link::computeInertials(void) {
  int ncells[2];
  double cellDim[2], cellArea;
  triple min, max;
  double x, y;
  int xi, yi;
  ptrList intersections(10);
  ptrList currentPolys(mpolyList->n);
  int i;

  bzero(Ibody.elem(), 9*sizeof(double));
  com = 0;
  mass = 0;

  computePolyGridSize(mpolyList, ncells, min, max, cellDim);
  cellArea = cellDim[0]*cellDim[1];
  
  x = min(0)+cellDim[0]/2;
  for (xi = 0; xi < ncells[0]; xi++, x += cellDim[0]) {
    y = min(1)+cellDim[1]/2;

    currentPolys.n = 0;
    for (i = 0; i < mpolyList->n; i++) {
      mpoly *mp = getMPoly(i);
      if (mp->max(0) <= x || mp->min(0) > x) continue;
      currentPolys.addPtr(mp);
    }

    for (yi = 0; yi < ncells[1]; yi++, y += cellDim[1]) {
      // compute intersections for (x, y), and integrate
      // inertial gunk inside poly
      //logPrintf("(%.3f %.3f)\n", x, y);
      if (computeIntersections(&currentPolys, &intersections, x, y)) { 
	// found some intersections; integrate interials between
	// intersections

	for (i = 0; i < intersections.n; ) {
	  intersection *i1 = (intersection *)(intersections.list[i++]);
	  intersection *i2 = (intersection *)(intersections.list[i++]);
	  /*
	  //logPrintf("  intersection: %.3f %.3f\n", i1->z, i2->z);
	  logPrintf("LINE: %.3f %.3f %.3f %.3f %.3f %.3f\n",
		    i1->x, i1->y, i1->z,
		    i2->x, i2->y, i2->z);
		    */

	  double mpl = cellArea * i1->mp->density;
	  double dz = (i2->z - i1->z)*mpl;
	  double dz2 = (sq(i2->z) - sq(i1->z))*mpl*0.5;
	  double dz3 = (pow(i2->z, 3) - pow(i1->z, 3))*mpl/3.0;
	  
	  mass += (i2->z - i1->z)*mpl;

	  com(0) += x*dz;
	  com(1) += y*dz;
	  com(2) += dz2;
	  
	  Ibody(0, 0) += dz*y*y + dz3;
	  Ibody(1, 1) += dz*x*x + dz3;
	  Ibody(2, 2) += (x*x + y*y)*dz;
	  
	  Ibody(0, 1) -= x*y*dz;
	  Ibody(0, 2) -= x*dz2;
	  Ibody(1, 2) -= y*dz2;

	  deleteIntersection(i1);
	  deleteIntersection(i2);
	}	  
      }
      intersections.clear();
    }
  }

  com /= mass;

  // whip out that Parallel Axis Theorem to fix things up now
  // that we know the com
  Ibody(0, 0) -= mass*(com(1)*com(1) + com(2)*com(2));
  Ibody(1, 1) -= mass*(com(0)*com(0) + com(2)*com(2));
  Ibody(2, 2) -= mass*(com(0)*com(0) + com(1)*com(1));

  Ibody(0, 1) += mass*com(0)*com(1);
  Ibody(0, 2) += mass*com(0)*com(2);
  Ibody(1, 2) += mass*com(1)*com(2);

  Ibody(1, 0) = Ibody(0, 1);
  Ibody(2, 0) = Ibody(0, 2);
  Ibody(2, 1) = Ibody(1, 2);

  if (!inverse(IbodyInv, Ibody)) {
    logError("couldn't invert Ibody in link::computeInertials.");
    LPRINT_MATRIX(Ibody);
    IbodyInv.makeIdentity();
    IbodyInv *= 1e6;
    if (mass < 1e-6) mass = 1e-6;
  }

  return 1;

}
#endif

