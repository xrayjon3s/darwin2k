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
//   $Id: link.cxx,v 1.43 2003/02/12 01:04:45 xrayjones Exp $
//
// Change history:
//   $Log: link.cxx,v $
//   Revision 1.43  2003/02/12 01:04:45  xrayjones
//   Added dependent include files
//
//   Revision 1.42  2002/03/17 00:02:34  xrayjones
//   Fixed memory bugs
//
//   Revision 1.41  2002/03/08 03:17:15  xrayjones
//   Featherstone stuff
//
//   Revision 1.40  2002/02/24 03:46:40  xrayjones
//   Adding featherstone constraint stuff
//
//   Revision 1.39  2002/02/23 23:16:19  xrayjones
//   Got matrix slice stuff working
//
//   Revision 1.38  2002/02/21 17:02:23  xrayjones
//   Adding stuff for featherston+constraints
//
//   Revision 1.37  2002/02/20 02:31:23  xrayjones
//   Updated
//
//   Revision 1.36  2002/02/17 05:14:53  xrayjones
//   Featherstone speedups
//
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
#include <dynoConstraint.h>
#include <slices.h>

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
  result[0] = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  result[1] = a[0] * b[3] + a[1] * b[4] + a[2] * b[5];
  result[2] = a[0] * b[6] + a[1] * b[7] + a[2] * b[8];
  result[3] = a[3] * b[0] + a[4] * b[1] + a[5] * b[2];
  result[4] = a[3] * b[3] + a[4] * b[4] + a[5] * b[5];
  result[5] = a[3] * b[6] + a[4] * b[7] + a[5] * b[8];
  result[6] = a[6] * b[0] + a[7] * b[1] + a[8] * b[2];
  result[7] = a[6] * b[3] + a[7] * b[4] + a[8] * b[5];
  result[8] = a[6] * b[6] + a[7] * b[7] + a[8] * b[8];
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
  result[0] = a[0] * b[0] + a[1] * b[3] + a[2] * b[6];
  result[1] = a[0] * b[1] + a[1] * b[4] + a[2] * b[7];
  result[2] = a[0] * b[2] + a[1] * b[5] + a[2] * b[8];
  // result[3] = a[3]*b[0] + a[4]*b[3] + a[5]*b[6];
  result[3] = result[1];
  result[4] = a[3] * b[1] + a[4] * b[4] + a[5] * b[7];
  result[5] = a[3] * b[2] + a[4] * b[5] + a[5] * b[8];
  // result[6] = a[6]*b[0] + a[7]*b[3] + a[8]*b[6];
  // result[7] = a[6]*b[1] + a[7]*b[4] + a[8]*b[7];
  result[6] = result[2];
  result[7] = result[5];
  result[8] = a[6] * b[2] + a[7] * b[5] + a[8] * b[8];
#endif
}

//////////////////////////////////////////////////////////////////////
//
// void computeWorldspaceInertia(const matrix &r, matrix &I,
//                               const matrix &Ibody)
//  assumes matrices are 3x3
//
//////////////////////////////////////////////////////////////////////
void computeWorldspaceInertia(const matrix &r, matrix &I, const matrix &Ibody) {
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
  parts = new std::vector<part *>;
  joints = new std::vector<joint *>;
  children = new std::vector<link *>;
  msegs = new std::vector<ownerSegment *>;
  mpolyList = new std::vector<mpoly *>;
  frecs = new std::vector<linkForceRecord *>;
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
  sI.resize(6);
  Ic.resize(6);
  ZIc.resize(6);
  fromParent.resize(6, 6);

  fromParent = 1;
  Isa = 0;
  Zsa = 0;
  sa = 0;
  csa = 0;
  Ic = 0;
  sI = 0;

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
  int j;

  // this will delete force records
  clearForceAccumulators();
  delete frecs;

  // delete parts
  for (i = 0; i < isize(*parts); i++) {
    getPart(i)->l = NULL;
    delete getPart(i);
  }

  for (i = 0; i < isize(constraints); i++) {
    for (j = 0; j < isize(getConstraint(i)->links); j++) {
      if (getConstraint(i)->links[j] == this) {
        removeAt(getConstraint(i)->links, j);
        j--;
      }
    }
  }

  for (i = 0; i < isize(*msegs); i++) {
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

  for (i = 0; i < isize(*frecs); i++) {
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
  switch (whichType) {
    case DEFAULT:
      mpolyList->push_back(mp);
      break;

    case BOUNDING:
      if (!bpolyList) bpolyList = new std::vector<mpoly *>;
      bpolyList->push_back(mp);
      break;

    case DISPLAY:
      if (!dpolyList) dpolyList = new std::vector<mpoly *>;
      dpolyList->push_back(mp);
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

  for (i = 0; i < isize(*parts); i++) {
    part *p = getPart(i);

    if (p->mpolyList) {
      for (j = 0; j < isize(*p->mpolyList); j++) {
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
    for (i = 0; i < isize(*parts); i++) {
      part *p = getPart(i);

      if (p->bpolyList) {
        // if bpolyList is non-NULL, use the polyhedrons in it.
        // otherwise, the part doesn't appear in the low-detail model
        // NOTE: the last argument of '1' means it's a low-detail poly
        for (j = 0; j < isize(*p->bpolyList); j++) {
          p->l->addMPoly(p->getBPoly(j), p->toLink, BOUNDING);
        }
      } else {
        // no low-detail model, so use normal one.
        // note that each mpoly has already been transformed
        // to be in link coordinates (in the first loop in this
        // function)

        if (p->mpolyList) {
          for (j = 0; j < isize(*p->mpolyList); j++) {
            mpoly *mp = p->getMPoly(j);
            p->l->addMPoly(mp, BOUNDING);
          }
        }
      }
    }
  }

  if (makeDisplayPolys) {
    for (i = 0; i < isize(*parts); i++) {
      part *p = getPart(i);

      if (p->dpolyList) {
        // if dpolyList is non-NULL, use the polyhedrons in it.
        // otherwise, the part doesn't appear in the low-detail model
        // NOTE: the last argument of '1' means it's a low-detail poly
        for (j = 0; j < isize(*p->dpolyList); j++) {
          p->l->addMPoly(p->getDPoly(j), p->toLink, DISPLAY);
        }
      } else {
        // no low-detail model, so use normal one.
        // note that each mpoly has already been transformed
        // to be in link coordinates (in the first loop in this
        // function)

        if (p->mpolyList) {
          for (j = 0; j < isize(*p->mpolyList); j++) {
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
  Ibody(0, 0) -= mass * (com(1) * com(1) + com(2) * com(2));
  Ibody(1, 1) -= mass * (com(0) * com(0) + com(2) * com(2));
  Ibody(2, 2) -= mass * (com(0) * com(0) + com(1) * com(1));

  Ibody(0, 1) += mass * com(0) * com(1);
  Ibody(0, 2) += mass * com(0) * com(2);
  Ibody(1, 2) += mass * com(1) * com(2);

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

  for (i = 0; i < isize(*parts); i++) {
    part *p = getPart(i);
    p->mass = 0;
    p->com = 0;
    p->Ibody = 0;
  }

  // compute poly inertial props relative to (0, 0, 0) and sum them
  for (i = 0; i < isize(*mpolyList); i++) {
    mpoly *mp = (*mpolyList)[i];
    ::computeInertialsVolInt(mp, polyMass, polyCom, polyI, 0);
    mass += polyMass;
    com += polyCom * polyMass;
    Ibody += polyI;

    if (mp->p) {
      mp->p->mass += polyMass;
      mp->p->com += polyCom * polyMass;
      mp->p->Ibody += polyI;
    }
  }

  finalizeInertials(mass, com, Ibody);

  for (i = 0; i < isize(*parts); i++) {
    part *p = getPart(i);
    if (p->mpolyList && isize(*p->mpolyList) > 0) {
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
    for (int i = 0; i < isize(*bpolyList); i++) {
      getBPoly(i)->process();
    }
  }

  if (dpolyList) {
    for (int i = 0; i < isize(*dpolyList); i++) {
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
      double ratio = p->mass / mass;

      rec->f = f * ratio;
      rec->pt = T(p->com);
      rec->n = N * ratio;
      rec->p = p;

      frecs->push_back(rec);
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

    frecs->push_back(rec);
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
      for (i = 0; i < isize(*joints); i++) {
        j = getJoint(i);
        if (j->l0 == parent) {
          parentJoint = j;
          break;
        } else if (j->l1 == parent) {
          logError("link::updateParentTransform");
          logPrintf("  joint %d (%p) has links reversed (%d ->%d)\n", j->offset,
                    j, idx, parent->idx);
          logPrintf("  (%p -> %p)\n", this, parent);
          fflush(stdout);
          exit(-1);
        }
      }
      if (!parentJoint) {
        logError("link::updateParentTransform");
        logPrintf("  couldn't find parentJoint for link %d (%p).\n", idx, this);
        logPrintf("  parent = %d (%p)\n", parent->idx, parent);
        fflush(stdout);
        exit(-1);
      }
    }
    toParent = parentJoint->bframe0 * parentJoint->xform *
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
  x = r * com;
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
  triple offset = x - r * com;
  composeTmatrix(t, r, offset);
}

void link::recursePartGraph(part *p, ownerSegment *ms,
                            std::unordered_set<part *> *visited) {
  if (!ms) {
    ms = new ownerSegment(p->owner);
    msegs->push_back(ms);
  }

  for (int i = 0; i < isize(*p->connectors); i++) {
    connector *c = p->getConnector(i);

    connector *c2 = c->getOtherConnector();
    if (!c2) continue;

    part *p2 = c->getOtherPart();

    if (p2->owner != p->owner) {
      // connected to another owner, so record this connection

      ms->connectors.push_back(c);
      if (p2->l == this && visited->insert(p2).second) {
        // only recurse to other part if it's part of this link and
        // we haven't visited it.
        recursePartGraph(p2, NULL, visited);
      }
    } else if (p2->l != this) {
      ms->connectors.push_back(c);
    } else if (visited->insert(p2).second) {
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
  std::unordered_set<part *> visited = {getPart(0)};
  recursePartGraph(getPart(0), NULL, &visited);

  for (int i = 0; i < isize(*msegs); i++) {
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

  removeValue(*oldParent->children, newParent);

  if (oldParent->parent) {
    if (!rotatePartTree(oldParent)) return 0;
  }
  oldParent->parentConnector = NULL;

  oldParent->parent = newParent;
  newParent->children->push_back(oldParent);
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
  logPrintf("link %d: fixing connections for part %p (%s)\n", idx, p, p->name);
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
      logPrintf("  connector %d->p = %p (%s) (should be %p(%s))\n", c, c->p,
                c->p->name, p, p->name);
    }

    if (otherPart == p) {
      logError("link::fixConnections");
      logPrintf("  part %p (%s) connector %d is screwed up\n", p, p->name, i);
      return 0;
    }

#if (DYNO_GRAPH_DEBUG >= 2)
    logPrintf("otherPart->l = %p (%d)  this = %p (%d)\n", otherPart->l,
              otherPart->l->idx, this, idx);

    logPrintf("connector %d: otherPart = %p (%s)\n", i, otherPart,
              otherPart->name);
    logPrintf("  otherPart->parent = %p (%s)\n", otherPart->parent,
              otherPart->parent ? otherPart->parent->name : "(nil)");
    if (otherPart->l != this) {
      logError("link::fixConnections");
      logPrintf("  connection %p is not a joint, but part %p (%s)\n", cn,
                otherPart, otherPart->name);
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
        logPrintf(" parts %p (%s) and %p (%s) have mutual parent pointers\n", p,
                  p->name, otherPart, otherPart->name);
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
                  idx, otherPart, otherPart->name, otherPart->parentConnector);
        logPrintf("  should be to %p (%s) or nil\n", p, p->name);
        return 0;
      }
#endif
      otherPart->parentConnector = otherConnector;
      logPrintf("setting %p (%s) parentConnector to %p (-> %p (%s))\n",
                otherPart, otherPart->name, otherConnector,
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

  logPrintf("link %d: setting new root to %p (%s)\n", idx, newRoot,
            newRoot->name);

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
  if (omegaDotS->isSet()) *NS = (I * (*omegaDotS) + omegaIomega) - Next;

  for (i = 0; i < isize(*joints); i++) {
    joint *jt = getJoint(i);
    if (jt->l0 == this) {
      if (mech->verboseLevel >= SO_ULTRASPEW) {
        logPrintf("  link %d calling jt%d->createEquations\n", idx,
                  getJoint(i)->idx);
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

  if (FS->n != newSize + 1) FS->resize(newSize + 1);
  if (NS->n != newSize + 1) NS->resize(newSize + 1);
  if (vcDotS->n != newSize + 1) vcDotS->resize(newSize + 1);
  if (vDotS->n != newSize + 1) vDotS->resize(newSize + 1);
  if (omegaDotS->n != newSize + 1) omegaDotS->resize(newSize + 1);

  return 1;
}

int link::setDynamicValues(int omegaOnly) {
  int i;
  int retval = 1;

  omegaIomega = omega ^ (I * omega);

  for (i = 0; i < isize(*joints); i++) {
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
  PRINT_TRIPLE(omegaIomega);
  PRINT_TRIPLE(Fext);
  PRINT_TRIPLE(Next);
  if (printValue) {
    PRINT_MATRIX(I);
    logPrintf("mass: %g\n", mass);
  }

  logPrintf("connected to %d joint(s): ", isize(*joints));
  for (i = 0; i < isize(*joints); i++) {
    logPrintf("%d ", getJoint(i)->idx);
  }
  logPrintf("\n");

  for (i = 0; i < isize(*joints); i++) {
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

  logPrintf("connected to %d joint(s): ", isize(*joints));
  for (i = 0; i < isize(*joints); i++) {
    logPrintf("%d ", getJoint(i)->idx);
  }
  logPrintf("\n");

  for (i = 0; i < isize(*joints); i++) {
    if (getJoint(i)->l0 == this) {
      getJoint(i)->printDynamicsFlags();
    }
  }
}

static matrix D(6, 6);

int link::computeDynamicsF(void) {
  int retval = 1;
  int i;

  Zsa.setSV(-Fext, omegaIomega - Next);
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

  for (i = 0; i < isize(*children); i++) {
    retval &= getChild(i)->computeDynamicsF();
  }

  return retval;
}
