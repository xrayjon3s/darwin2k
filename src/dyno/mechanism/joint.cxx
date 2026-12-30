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
//   $Id: joint.cxx,v 1.50 2003/02/12 01:04:45 xrayjones Exp $
//
// Change history:
//   $Log: joint.cxx,v $
//   Revision 1.50  2003/02/12 01:04:45  xrayjones
//   Added dependent include files
//
//   Revision 1.49  2002/02/28 15:33:36  xrayjones
//   Featherstone constraint stuff
//
//   Revision 1.48  2002/02/17 05:14:53  xrayjones
//   Featherstone speedups
//
//   Revision 1.47  2002/02/12 06:56:40  xrayjones
//   Woo!  Basic Featherstone stuff is working
//
//   Revision 1.46  2002/02/11 05:56:37  xrayjones
//   Working on Featherstone stuff
//
//   Revision 1.45  2002/02/11 01:14:18  xrayjones
//   Adding stuff for Featherstone dynamics algorithm
//
//   Revision 1.44  2002/01/28 03:44:54  xrayjones
//   Working on getting ff code working again
//
//   Revision 1.43  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <dynoLocal.h>
#pragma hdrstop
#include <dynoSvals.h>

/////////////////////////////////////////////////////////////////////////////
//
// connection class functions
//
/////////////////////////////////////////////////////////////////////////////

/////////////////////////////////////////////////////////////////////////////
//
// Constructor.  Creates a connection between the specified connectors,
// and updates the connectors' parts' lists of free & used connectors
// accordingly.
//
/////////////////////////////////////////////////////////////////////////////
connection::connection(connector *C0, connector *C1, int ID, synObject *Owner) {
  processed = 0;
  c0 = C0;
  c1 = C1;
  id = ID;
  owner = Owner;
  fc = 0;
  nc = 0;
}

int connection::canConnect(connector *c0, connector *c1) {
  if (!c0 || !c1) {
    logError("connection::connection");
    logPrintf("  null connector in connection::connection.\n");
    return 0;
  } else if (c0->c || c1->c) {
    logError("connection::connection");
    logPrintf("  connector already has connection.\n");
    if (c0->c) {
      logPrintf("c0->id = %d  c0->p = %s c0->c = %p c0->otherPart = %s\n",
                c0->id, c0->p ? c0->p->name : "(null)", c0->getConnection(),
                c0->getOtherPart() ? c0->getOtherPart()->name : "(null)");
    } else {
      logPrintf("c0->id = %d  c0->p = %s\n", c0->id,
                c0->p ? c0->p->name : "(null)");
    }

    if (c1->c) {
      logPrintf("c1->id = %d  c1->p = %s c1->c = %p  c1->otherPart = %s\n",
                c1->id, c1->p ? c1->p->name : "(null)", c1->getConnection(),
                c1->getOtherPart()->name);
    } else {
      logPrintf("c1->id = %d  c1->p = %s\n", c1->id,
                c1->p ? c1->p->name : "(null)");
    }
    return 0;
  }
  return 1;
}

void connection::setConnection(std::shared_ptr<connection> c) {
  c->c0->c = c;
  c->c1->c = c;
}

connection *connection::create(connector *c0, connector *c1, int id, int &error,
                               synObject *owner) {
  error = !canConnect(c0, c1);
  if (error) return NULL;
  auto *c = new connection(c0, c1, id, owner);
  setConnection(std::shared_ptr<connection>(c));
  return c;
}

//////////////////////////////////////////////////////////////////////
//
//  joint class functions
//
//////////////////////////////////////////////////////////////////////

/////////////////////////////////////////////////////////////////////////////
//
// creates a new joint.  l1 should be the parent of l2.
//
/////////////////////////////////////////////////////////////////////////////
joint *joint::create(connector *c0, connector *c1, int id, jointType t,
                     int &error, synObject *owner, svalCreationCallback cb) {
  error = !canConnect(c0, c1);
  if (error) return NULL;
  auto jt = std::make_shared<joint>(c0, c1, id, t, owner, cb);
  setConnection(jt);
  return jt.get();
}

joint::joint(connector *C0, connector *C1, int ID, joint::jointType t,
             synObject *Owner, svalCreationCallback cb)
    : connection(C0, C1, ID, Owner) {
  type = t;
  svCallback = cb;
  sense = 1;

  if (t == REVOLUTE || t == PRISMATIC)
    _dim = 1;
  else if (t == FIXED)
    _dim = 0;
  else if (t == PLANAR)
    _dim = 3;
  else
    _dim = -1;  // should get set by derived class

  mech = NULL;
  l0 = l1 = NULL;
  torqueS = NULL;
  accS = NULL;
  f = NULL;
  n = NULL;

  ////////////////////////////////////////
  // resize/allocate dimension-dependent
  // members
  ////////////////////////////////////////

  offset = -1;
  idx = -1;
  ownerIdx = ID;

  pos = 0;
  vel = 0;
  prevVel = 0;
  vtol = 0;

  checkSignChanges = 0;

  s = 0;
  st = 0;

  matrixCurrent = 0;
  allocate();
}

int joint::allocate(void) {
  int i;
  int temp = dim();

  if (dim() > 0) {
    limits.assign(temp, 0);
    locked.assign(temp, 0);
    axis.assign(temp, triple());

    min.resize(dim());
    max.resize(dim());
    pos.resize(dim());
    vel.resize(dim());
    prevVel.resize(dim());
    vtol.resize(dim());
    friction.resize(dim());
    dryFriction.resize(dim());
    viscousFriction.resize(dim());
    inertia.resize(dim());

    min = 0;
    max = 0;
    pos = 0;
    vel = 0;
    prevVel = 0;
    vtol = 0;

    for (i = 0; i < dim(); i++) {
      inertia(i) = -1;
      dryFriction(i) = -1;
      viscousFriction(i) = -1;
      friction(i) = 0;

      vtol(i) = dynoJointVelTol;
    }
  }

  return 1;
}

int joint::init(mechanism *Mech) {
  int i;

  ////////////////////////////////////////
  // set members from parameters
  ////////////////////////////////////////

  l0 = c0->p->l;
  l1 = c1->p->l;

  if (!l0 || !l1) {
    logError("joint::init");
    logPrintf("  One or more links are null: l0 = %p  l1 = %p\n", l0, l1);
    return 0;
  }
  if (!Mech) {
    logError("joint::init");
    logPrintf("  mechanism is NULL\n");
    return 0;
  }
  mech = Mech;

  if (l0->parent == l1) {
    swapConnectors();
    l0 = c0->p->l;
    l1 = c1->p->l;
    sense = 1 - sense;
  } else if (l1->parent != l0) {
    logError("joint::init");
    logPrintf("  can't determine link order.\n");
    logPrintf("  l0 = %p  l1 = %p\n", l0, l1);
    logPrintf("  l0->parent = %p  l1->parent = %p\n", l0->parent, l1->parent);
    return 0;
  }

  bframe0 = c0->p->toLink * c0->frame;
  bframe1 = c1->p->toLink * c1->frame;

  l1->parentJoint = this;

  return 1;
}

/////////////////////////////////////////////////////////////////////////////
//
// joint::~joint(void)
//
/////////////////////////////////////////////////////////////////////////////
joint::~joint(void) { freeEquations(); }

triple getVectorFromTmatrix(tmatrix m, int which) {
  triple t;

  t(0) = m[0][which];
  t(1) = m[1][which];
  t(2) = m[2][which];

  return t;
}

int joint::updateWorldState(void) {
  origin = l1->T(getVectorFromTmatrix(bframe1, 3));

  switch (type) {
    case FIXED:
      break;
    case REVOLUTE:
    case PRISMATIC:
      axis[0] = l1->r * getVectorFromTmatrix(bframe1, 2);
      if (sense != 1) axis[0] = -axis[0];
      break;
    case PLANAR:
      axis[0] = l1->r * getVectorFromTmatrix(bframe1, 0);
      axis[1] = l1->r * getVectorFromTmatrix(bframe1, 1);
      axis[2] = l1->r * getVectorFromTmatrix(bframe1, 2);
      if (sense != 1) {
        axis[0] = -axis[0];
        axis[1] = -axis[1];
        axis[2] = -axis[2];
      }
      break;
  }
  return 1;
}

int joint::enforceLimits(int &limited) {
  int i;
  limited = 0;

  for (i = 0; i < dim(); i++) {
    if (useLimits(i)) {
      if (pos(i) < min(i)) {
        pos(i) = min(i);
        limited++;
      } else if (pos(i) > max(i)) {
        pos(i) = max(i);
        limited++;
      }
    }
  }

  return 1;
}

// assumes that matrix already represents a pure translation (possibly zero)
// along the z axis for the prismatic case, or a pure rotation about z for
// the revolute case.
int joint::updateMatrix(void) {
  double cv, sv;

  if (matrixCurrent) return 1;

  switch (type) {
    case PRISMATIC:
      xform[2][3] = sense ? pos(0) : -pos(0);
      break;

    case REVOLUTE:
      if (sense == 1) {
        cv = cos(pos(0));
        sv = sin(pos(0));
      } else {
        cv = cos(-pos(0));
        sv = sin(-pos(0));
      }
      xform[0][0] = cv;
      xform[0][1] = -sv;
      xform[1][0] = sv;
      xform[1][1] = cv;
      break;

    case PLANAR:
      if (sense == 1) {
        cv = cos(pos(2));
        sv = sin(pos(2));
        xform[0][3] = pos(0);
        xform[1][3] = pos(1);
      } else {
        cv = cos(-pos(2));
        sv = sin(-pos(2));
        xform[0][3] = -pos(0);
        xform[1][3] = -pos(1);
      }
      xform[0][0] = cv;
      xform[0][1] = -sv;
      xform[1][0] = sv;
      xform[1][1] = cv;
      break;

    case FIXED:
      // do nothing; xform should always remain identity
      break;

    default:
      logError("joint::updateMatrix");
      logPrintf("  Don't know what to do about type %d!\n", type);
      logPrintf("  (This method should be provided by the derived class.)\n");
      return 0;
  }
  matrixCurrent = 1;

  return 1;
}

int joint::swapLinks(void) {
  link *ltemp;
  tmatrix mtemp;
  int foundError = 0;

  swapConnectors();
  mtemp = bframe0;
  bframe0 = bframe1;
  bframe1 = mtemp;

  l0 = c0->p->l;
  l1 = c1->p->l;

  sense = 1 - sense;

  if (!l0 && !l1) return 1;

  if (sense) {
    // l1->parent should be l0; c0->p->l should be l0, c1->p->l should be l1
    if (l1->parent != l0 || c0->p->l != l0 || c1->p->l != l1) foundError = 1;
  } else {
    // l1->parent should be l0; c0->p->l should be l0, c1->p->l should be l1
    if (l1->parent != l0 || c0->p->l != l0 || c1->p->l != l1) foundError = 1;
  }
  if (foundError) {
    logError("joint::swapLinks");
    logPrintf("  found inconsistency\n");
    logPrintf("  sense = %d, c0->p->l = %p  l0 = %p\n", sense, c0->p->l, l0);
    logPrintf("              c1->p->l = %p  l1 = %p\n", c1->p->l, l1);
    logPrintf("  l0->parent = %p  l1->parent = %p\n", l0->parent, l1->parent);
    return 0;
  }
#if DEBUG
  logPrintf("swapLinks: new order = %d->%d\n", l1->id, l0->id);
  logPrintf("           new limit = %.4lf -> %.4lf\n", min, max);
#endif

  if (l1->parent != l0) {
    logError("joint::swapLinks");
    logPrintf("Found messed up links in swapLinks(): %p -> %p\n", l0, l1);
    return 0;
  }
  l1->parentJoint = this;
  return 1;
}

int joint::setDynamicValues(int omegaOnly) {
  int i;

  if (!omegaOnly) {
    if (l0->parentJoint) {
      p = origin - l0->parentJoint->origin;
    } else {
      p = origin - l0->x;
    }
    pc = l1->x - origin;
  }

  switch (type) {
    case FIXED:
      l1->omega = l0->omega;
      l1->v = l0->v + ((l0->omega) ^ (l1->x - l0->x));
      if (!omegaOnly) {
        vDotTerms = l0->omega ^ (l0->omega ^ p);
      }
      // omegaDotTerms aren't used
      break;

    case REVOLUTE:

      omegaDotTerms = vel(0) * axis[0];
      l1->omega = l0->omega + omegaDotTerms;
      vcDotTerms = l1->omega ^ pc;
      l1->v = l0->v + (l0->omega ^ (origin - l0->x)) + vcDotTerms;

      if (!omegaOnly) {
        vDotTerms = l0->omega ^ p;
        omegaDotTerms = l0->omega ^ omegaDotTerms;
        vDotTerms = l0->omega ^ vDotTerms;
        vcDotTerms = l1->omega ^ vcDotTerms;
      }

      break;

    case PRISMATIC:
      l1->omega = l0->omega;
      l1->v = l0->v + vel(0) * axis[0] + (l0->omega ^ (l1->x - l0->x));
      if (!omegaOnly) {
        vDotTerms = (l0->omega ^ (l0->omega ^ p)) +
                    2 * (l1->omega ^ (vel(0) * axis[0]));
        vcDotTerms = l1->omega ^ pc;
        vcDotTerms = l1->omega ^ vcDotTerms;
      }
      break;

    default:
      break;
  }

  for (i = 0; i < dim(); i++) {
    friction(i) = 0;
    if (fabs(vel(i)) < vtol(i)) continue;
    if (dryFriction(i) > 0) {
      friction(i) += copysign(dryFriction(i), vel(i));
    }
    if (viscousFriction(i) > 0) {
      friction(i) += viscousFriction(i) * vel(i);
    }
  }

  if (mech->verboseLevel >= SO_DEBUG) {
    logPrintf("\n*** joint %d::setDynamicValues:\n", idx);
    PRINT_TRIPLE(p);
    PRINT_TRIPLE(pc);
    PRINT_TRIPLE(origin);
    PRINT_TRIPLE(l1->x);
    PRINT_TRIPLE(l1->omega);
    PRINT_TRIPLE(vDotTerms);
    PRINT_TRIPLE(vcDotTerms);
  }

  return l1->setDynamicValues(omegaOnly);
}

int joint::allocateEquations(int size) {
  if (torqueS || accS) {
    logError("joint::allocateEquations");
    logPrintf("  equations have already been allocated\n");
    return 0;
  }

  switch (type) {
    case FIXED:
      break;

    case PRISMATIC:
    case REVOLUTE:
      torqueS = new svScalarResult *[1];
      accS = new svScalar *[1];

      torqueS[0] = new svScalarResult(size);
      accS[0] = new svScalar(size);
      torqueS[0]->ref();
      accS[0]->ref();
      accS[0]->name = "accS[0]";
      torqueS[0]->name = "torqueS[0]";
      break;

    case PLANAR:
      torqueS = new svScalarResult *[3];
      accS = new svScalar *[3];

      for (int i = 0; i < 3; i++) {
        torqueS[i] = new svScalarResult(size);
        accS[i] = new svScalar(size);
        torqueS[i]->ref();
        accS[i]->ref();
      }
      accS[0]->name = "accS[0]";
      accS[1]->name = "accS[1]";
      accS[2]->name = "accS[2]";
      torqueS[0]->name = "torqueS[0]";
      torqueS[1]->name = "torqueS[1]";
      torqueS[2]->name = "torqueS[2]";
  }

  f = new svTripleResult(size);
  n = new svTripleResult(size);

  f->ref();
  n->ref();
  f->name = "f";
  n->name = "n";

  return 1;
}

int joint::freeEquations(void) {
  switch (type) {
    case FIXED:
      break;

    case PRISMATIC:
    case REVOLUTE:
      if (torqueS) {
        torqueS[0]->unref();
        delete[] torqueS;
      }
      if (accS) {
        accS[0]->unref();
        delete[] accS;
      }
      break;

    case PLANAR:
      if (torqueS) {
        torqueS[0]->unref();
        torqueS[1]->unref();
        torqueS[2]->unref();
        delete[] torqueS;
      }
      if (accS) {
        accS[0]->unref();
        accS[1]->unref();
        accS[2]->unref();
        delete[] accS;
      }
  }

  torqueS = NULL;
  accS = NULL;

  if (f) f->unref();
  if (n) n->unref();
  f = n = NULL;

  return 1;
}

int joint::setOffset(int newOffset) {
  offset = newOffset;

  switch (type) {
    case FIXED:
      break;

    case REVOLUTE:
    case PRISMATIC:
      if (accS && accS[0]) {
        accS[0]->clear();
        accS[0]->flags[offset + 1] = 1;
        accS[0]->v[offset + 1] = 1;
        accS[0]->updateFlags();
      }
      break;

    case PLANAR:
      if (accS) {
        for (int i = 0; i < 3; i++) {
          if (accS[i]) {
            accS[i]->clear();
            accS[i]->flags[offset + i + 1] = 1;
            accS[i]->v[offset + i + 1] = 1;
            accS[i]->updateFlags();
          }
        }
      }
      break;
    default:
      break;
  }
  return 1;
}

int joint::createEquations(void) {
  int i;
  int retval = 1;
  int l0fixed = 0;

  if (mech->verboseLevel >= SO_ULTRASPEW) {
    logPrintf("joint::createEquations: idx = %d offset = %d\n", idx, offset);
  }

  switch (type) {
    case FIXED:
      if (l0->omegaDotS->isSet()) {
        *l1->omegaDotS = *l0->omegaDotS;
        *l1->vDotS = (*l0->omegaDotS ^ p) + vDotTerms;
        if (l0->vDotS->isSet()) *l1->vDotS += *l0->vDotS;

      } else if (l0->vDotS->isSet()) {
        *l1->vDotS = (*l0->vDotS + vDotTerms);
      }

      break;

    case REVOLUTE:
      accS[0]->flags[offset + 1] = 1;
      accS[0]->v[offset + 1] = 1;
      accS[0]->updateFlags();

      *l1->omegaDotS = (*accS[0] * axis[0] + omegaDotTerms);

      if (l0->omegaDotS->isSet()) {
        *l1->omegaDotS += *l0->omegaDotS;
        *l1->vDotS = (*l0->omegaDotS ^ p) + vDotTerms;
        if (l0->vDotS->isSet()) *l1->vDotS += *l0->vDotS;
      } else if (l0->vDotS->isSet()) {
        *l1->vDotS = *l0->vDotS + vDotTerms;
      }

      break;

    case PRISMATIC:
      accS[0]->flags[offset + 1] = 1;
      accS[0]->v[offset + 1] = 1;
      accS[0]->updateFlags();

      *l1->vDotS = (axis[0] * (*accS[0])) + vDotTerms;

      if (l0->omegaDotS->isSet()) {
        *l1->omegaDotS = *l0->omegaDotS;
        *l1->vDotS += (*l0->omegaDotS ^ p);
      }
      if (l0->vDotS->isSet()) {
        *l1->vDotS += *l0->vDotS;
      }

      break;

    case PLANAR:
      accS[0]->flags[offset + 1] = 1;
      accS[1]->flags[offset + 2] = 1;
      accS[2]->flags[offset + 3] = 1;

      accS[0]->updateFlags();
      accS[1]->updateFlags();
      accS[2]->updateFlags();

      accS[0]->v[offset + 1] = 1;
      accS[1]->v[offset + 2] = 1;
      accS[2]->v[offset + 3] = 1;

      *l1->omegaDotS = ((*accS[2] * axis[2]) + omegaDotTerms);
      *l1->vDotS = (axis[0] * (*accS[0])) + vDotTerms;
      *l1->vDotS += (axis[1] * (*accS[1]));

      if (l0->omegaDotS->isSet()) {
        *l1->omegaDotS += *l0->omegaDotS;
        *l1->vDotS += (*l0->omegaDotS ^ p);
      }
      if (l0->vDotS->isSet()) *l1->vDotS += *l0->vDotS;
      break;

    default:
      logError("joint::createEquations");
      logPrintf("  don't know what to do with joint type %d\n", type);
      logPrintf("  (this method should be overridden by derived classes)\n");
      return 0;
  }

  if (l1->omegaDotS->isSet()) {
    if (l1->vDotS->isSet()) {
      *l1->vcDotS = ((*l1->omegaDotS) ^ pc);
      *l1->vcDotS += (*l1->vDotS + vcDotTerms);
    } else {
      // the joint is on a fixed base
      *l1->vcDotS = ((*l1->omegaDotS) ^ pc) + vcDotTerms;
    }
  } else if (l1->vDotS->isSet())
    *l1->vcDotS += *l1->vDotS;

  if (mech->verboseLevel >= SO_DEBUG) {
    logPrintf("  calling link%d->createEquations \n", l1->idx);
  }

  if (!l1->createEquations()) {
    logError("joint::createEquations");
    logPrintf("  link::createEquations failed (offset=%d)\n", offset);
  }

  if (l1->NS->isSet()) *n = *l1->NS;
  if (l1->FS->isSet()) {
    *f = *l1->FS;
    *n += (pc ^ *l1->FS);
  }

  for (i = 0; i < isize(l1->joints); i++) {
    joint *jt = l1->getJoint(i);
    if (jt->l0 == l1) {
      *f += *(jt->f);
      *n += *(jt->n);
      *n += jt->p ^ *(jt->f);
    }
  }

  switch (type) {
    case FIXED:
      break;

    case REVOLUTE:
      if (inertia(0) > 0) {
        if (dryFriction(0) > 0 || viscousFriction(0) > 0) {
          *torqueS[0] = *n * axis[0] + *accS[0] * inertia(0) + friction(0);
        } else {
          *torqueS[0] = *n * axis[0] + *accS[0] * inertia(0);
        }
      } else {
        if (dryFriction(0) > 0 || viscousFriction(0) > 0) {
          *torqueS[0] = *n * axis[0] + friction(0);
        } else {
          *torqueS[0] = *n * axis[0];
        }
      }
      break;

    case PRISMATIC:
      if (inertia(0) > 0) {
        if (dryFriction(0) > 0 || viscousFriction(0) > 0) {
          *torqueS[0] = *f * axis[0] + *accS[0] * inertia(0) + friction(0);
        } else {
          *torqueS[0] = *f * axis[0] + *accS[0] * inertia(0);
        }
      } else {
        if (dryFriction(0) > 0 || viscousFriction(0) > 0) {
          *torqueS[0] = *f * axis[0] + friction(0);
        } else {
          *torqueS[0] = *f * axis[0];
        }
      }
      break;

    case PLANAR:

      for (i = 0; i < 2; i++) {
        if (inertia(i) > 0) {
          if (dryFriction(i) > 0 || viscousFriction(i) > 0) {
            *torqueS[i] = *f * axis[i] + *accS[i] * inertia(i) + friction(i);
          } else {
            *torqueS[i] = *f * axis[i] + *accS[i] * inertia(i);
          }
        } else {
          if (dryFriction(i) > 0 || viscousFriction(i) > 0) {
            *torqueS[i] = *f * axis[i] + friction(i);
          } else {
            *torqueS[i] = *f * axis[i];
          }
        }
      }

      if (inertia(2) > 0) {
        if (dryFriction(2) > 0 || viscousFriction(2) > 0) {
          *torqueS[2] = *n * axis[2] + *accS[2] + friction(2);
        } else {
          *torqueS[2] = *n * axis[2] + *accS[2];
        }
      } else {
        if (dryFriction(2) > 0 || viscousFriction(2) > 0) {
          *torqueS[2] = *n * axis[2] + friction(2);
        } else {
          *torqueS[2] = *n * axis[2];
        }
      }
      break;
  }

  return retval;
}

int joint::resizeEquations(int newSize) {
  switch (type) {
    case FIXED:
      break;

    case REVOLUTE:
      torqueS[0]->resize(newSize + 1);
      break;

    case PRISMATIC:
      torqueS[0]->resize(newSize + 1);
      n->resize(newSize + 1);
      break;

    case PLANAR:
      torqueS[0]->resize(newSize + 1);
      torqueS[1]->resize(newSize + 1);
      torqueS[2]->resize(newSize + 1);
      break;

    default:
      logError("joint::resizeEquations");
      logPrintf("  don't know what to do with joint type %d\n", type);
      logPrintf("  (this method should be overridden by derived classes)\n");
      return 0;
  }

  if (f->n != newSize + 1) f->resize(newSize + 1);
  if (n->n != newSize + 1) n->resize(newSize + 1);

  return 1;
}

int joint::setDirtyFlags(void) {
  switch (type) {
    case FIXED:
      break;

    case REVOLUTE:
      torqueS[0]->setDirtyFlag();
      break;

    case PRISMATIC:
      torqueS[0]->setDirtyFlag();
      n->setDirtyFlag();
      break;

    case PLANAR:
      torqueS[0]->setDirtyFlag();
      torqueS[1]->setDirtyFlag();
      torqueS[2]->setDirtyFlag();
      break;

    default:
      logError("joint::setDirtyFlags");
      logPrintf("  don't know what to do with joint type %d\n", type);
      logPrintf("  (this method should be overridden by derived classes)\n");
      return 0;
  }

  return 1;
}

int joint::updateFlags(void) {
  int retval = 1;

  switch (type) {
    case FIXED:
      break;

    case REVOLUTE:
      if (torqueS[0]->dirty) retval &= torqueS[0]->updateFlags();
      break;

    case PRISMATIC:
      if (torqueS[0]->dirty) retval &= torqueS[0]->updateFlags();
      if (n->dirty) retval &= n->updateFlags();
      break;

    case PLANAR:
      if (torqueS[0]->dirty) retval &= torqueS[0]->updateFlags();
      if (torqueS[1]->dirty) retval &= torqueS[1]->updateFlags();
      if (torqueS[2]->dirty) retval &= torqueS[2]->updateFlags();
      break;

    default:
      logError("joint::updateFlags");
      logPrintf("  don't know what to do with joint type %d\n", type);
      logPrintf("  (this method should be overridden by derived classes)\n");
      retval = 0;
  }

  return retval;
}

int joint::evaluateEquations(int onlyConst) {
  switch (type) {
    case FIXED:
      break;

    case REVOLUTE:
    case PRISMATIC:
      if (!isLocked(0)) torqueS[0]->eval(onlyConst);
      break;

    case PLANAR:
      if (!isLocked(0)) torqueS[0]->eval(onlyConst);
      if (!isLocked(1)) torqueS[1]->eval(onlyConst);
      if (!isLocked(2)) torqueS[2]->eval(onlyConst);
      break;

    default:
      logError("joint::eval");
      logPrintf("  don't know what to do with joint type %d\n", type);
      logPrintf("  (this method should be overridden by derived classes)\n");
      return 0;
  }

  return 1;
}

int joint::computeAppliedForce(int jdim, double jointForce, int whichLink,
                               triple &f, triple &n, triple &pt) {
  if (whichLink == 0) {
    pt = l0->T(getVectorFromTmatrix(bframe0, 3));
  } else {
    pt = origin;
  }

  switch (type) {
    case FIXED:
      f = 0;
      n = 0;
      break;

    case PRISMATIC:
      if (whichLink == 0)
        f = jointForce * axis[0];
      else
        f = (-jointForce) * axis[0];
      n = 0;
      break;

    case REVOLUTE:
      if (whichLink == 0)
        n = jointForce * axis[0];
      else
        n = (-jointForce) * axis[0];
      f = 0;
      break;

    case PLANAR:
      switch (jdim) {
        case 0:
        case 1:
          if (whichLink == 0)
            f = jointForce * axis[jdim];
          else
            f = (-jointForce) * axis[jdim];
          n = 0;

          break;
        case 2:
          if (whichLink == 0)
            n = jointForce * axis[0];
          else
            n = (-jointForce) * axis[0];
          f = 0;
          break;

        default:
          logError("joint::computeAppliedForce");
          logPrintf("  bad jdim %d\n", jdim);
          return 0;
      }
  }

  return 1;
}

const double *joint::getCoefficients(int i) {
#if DYNO_DEBUG
  if (i < 0 || i >= dim()) {
    logError("joint::getCoefficients");
    logPrintf("  dimension %d out of range (max = %d)\n", i, dim() - 1);
    fflush(logFP);
    return NULL;
  }
#endif

  switch (type) {
    case FIXED:
      return NULL;

    case REVOLUTE:
    case PRISMATIC:
      return torqueS[0]->v;

    case PLANAR:
      return torqueS[i]->v;

    default:
      logError("joint::getCoefficients");
      logPrintf("  don't know what to do with joint type %d\n", type);
      logPrintf("  (this method should be overridden by derived classes)\n");
  }

  return NULL;
}

const char *typeNames[] = {"FIXED", "PRISMATIC", "REVOLUTE", "PLANAR", "OTHER"};

const char *joint::typeName(void) const {
  if (type > OTHER) {
    return typeNames[OTHER];
  }
  return typeNames[type];
}

void joint::printDynamics(int printValue) const {
  logPrintf("joint: idx = %d  offset = %d type = %s\n", idx, offset,
            typeName());
  PRINT_TRIPLE(origin);
  PRINT_TRIPLE(axis[0]);
  PRINT_VECTOR(vel);
  PRINT_TRIPLE(l0->v);
  PRINT_TRIPLE(l1->v);
  PRINT_TRIPLE(pc);
  PRINT_TRIPLE(p);

  switch (type) {
    case REVOLUTE:
    case PRISMATIC:
      accS[0]->print(printValue);
      torqueS[0]->print(printValue);
      break;

    case PLANAR:
      accS[0]->print(printValue);
      accS[1]->print(printValue);
      accS[2]->print(printValue);
      torqueS[0]->print(printValue);
      torqueS[1]->print(printValue);
      torqueS[2]->print(printValue);
      break;
  }

  f->print(printValue);
  n->print(printValue);

  l1->printDynamics(printValue);
}

void joint::printDynamicsFlags(void) const {
  logPrintf("joint: idx = %d  offset = %d type = %s\n", idx, offset,
            typeName());

  switch (type) {
    case REVOLUTE:
    case PRISMATIC:
      accS[0]->printFlags();
      torqueS[0]->printFlags();
      break;

    case PLANAR:
      accS[0]->printFlags();
      accS[1]->printFlags();
      accS[2]->printFlags();
      torqueS[0]->printFlags();
      torqueS[1]->printFlags();
      torqueS[2]->printFlags();
      break;
  }

  f->printFlags();
  n->printFlags();

  l1->printDynamicsFlags();
}

int joint::setLock(int jdim, int newStatus) {
  if (jdim < 0 || jdim >= dim()) {
    logError("joint::setLock");
    logPrintf("  bad jdim %d (should be 0..%d)\n", jdim, dim() - 1);
    return 0;
  }
  if (newStatus) newStatus = 1;
  if (locked.empty()) locked.assign(dim(), 0);
  locked[jdim] = newStatus;

  if (accS && accS[jdim]) {
    accS[jdim]->v[offset + jdim + 1] = 1 - newStatus;
  }

  if (mech && !mech->setLock(offset + jdim, newStatus ? 1 : 0)) {
    logError("joint::setLock");
    logPrintf("  mechanism::setLock failed\n");
    logPrintf("  jt %p %d, offset = %d jdim = %d, val = %d\n", this, idx,
              offset, jdim, newStatus);
  }
  return 1;
}

int joint::computeJacobian(const triple &worldPt, matrix &J, int rowOffset,
                           int columnOffset) {
  triple dq, dx;
  int i;

  if (!locked.empty()) {
    for (i = 0; i < dim(); i++) {
      if (isLocked(i)) {
        putColumnIntoJacobian(J, rowOffset, columnOffset, 0, 0);
      }
    }
  }

  switch (type) {
    case FIXED:
      return 1;

    case PRISMATIC:
      if (isLocked(0)) return 1;
      putColumnIntoJacobian(J, rowOffset, columnOffset, axis[0], 0);
      return 1;

    case REVOLUTE:
      if (isLocked(0)) return 1;
      dx = (axis[0] ^ (worldPt - origin));
      putColumnIntoJacobian(J, rowOffset, columnOffset, dx, axis[0]);
      return 1;

    case PLANAR:
      dx = (axis[2] ^ (worldPt - origin));
      if (!isLocked(0)) {
        putColumnIntoJacobian(J, rowOffset, columnOffset, axis[0], 0);
      }

      if (!isLocked(1)) {
        putColumnIntoJacobian(J, rowOffset, columnOffset + 1, axis[1], 0);
      }

      if (!isLocked(2)) {
        putColumnIntoJacobian(J, rowOffset, columnOffset + 2, dx, axis[2]);
      }
      return 1;
  }

  logError("joint::computeJacobian");
  logPrintf("  don't know how to deal with joint type %d\n", type);

  return 0;
}

int joint::computeCoriolisForceAndSA(vector6 &c) {
  triple omegaCrossR = l0->omega ^ (l0->omega ^ (l1->x - l0->x));

  if (type == FIXED || isLocked(0)) {
    s = 0;
    st = 0;
    c.setSV(0, omegaCrossR);
    return 1;
  } else {
    triple vi(vel(0) * axis[0]);

    if (type == REVOLUTE) {
      triple di = (l1->x - origin);
#if 0
      PRINT_TRIPLE(vi);
      PRINT_TRIPLE(di);
      PRINT_TRIPLE(omegaCrossR);
#endif

      triple viCrossDi(axis[0] ^ di);
      s.setSV(axis[0], viCrossDi);
      s.getSVTranspose(st);
#if 0
      PRINT_VECTOR(s);
      PRINT_VECTOR(st);
#endif

      viCrossDi *= vel(0);
      c.setSV(l0->omega ^ vi,
              omegaCrossR + 2 * (l0->omega ^ viCrossDi) + (vi ^ (viCrossDi)));
      return 1;
    } else if (type == PRISMATIC) {
      c.setSV(0, omegaCrossR + 2 * (l0->omega ^ vi));
      s.setSV(0, axis[0]);
      s.getSVTranspose(st);
      return 1;
    } else if (type == PLANAR) {
      logError("joint::computeCoriolisForce");
      logPrintf("  planar joints not yet supported\n");
      return 0;
    }
  }
  logError("joint::computeCoriolisForce");
  logPrintf("  derived classes must provide this method\n");
  return 0;
}
