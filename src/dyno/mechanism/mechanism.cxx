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
//   $Id: mechanism.cxx,v 1.100 2003/02/12 01:04:46 xrayjones Exp $
//
// Change history:
//   $Log: mechanism.cxx,v $
//   Revision 1.100  2003/02/12 01:04:46  xrayjones
//   Added dependent include files
//
//   Revision 1.99  2002/03/20 16:49:33  xrayjones
//   Bug fixes
//
//   Revision 1.98  2002/03/19 16:59:00  xrayjones
//   Fixing rigidClosure bugs
//
//   Revision 1.97  2002/03/19 05:32:43  xrayjones
//   misc changes
//
//   Revision 1.96  2002/03/17 20:31:59  xrayjones
//   Featherstone stuff seems to be working (really! I mean it this time!)
//
//   Revision 1.94  2002/03/17 00:02:34  xrayjones
//   Fixed memory bugs
//
//   Revision 1.93  2002/03/14 17:14:33  xrayjones
//   Misc stuff
//
//   Revision 1.92  2002/03/08 03:17:15  xrayjones
//   Featherstone stuff
//
//   Revision 1.91  2002/03/05 17:18:14  xrayjones
//   Fixed bug
//
//   Revision 1.90  2002/03/05 17:13:10  xrayjones
//   Misc
//
//   Revision 1.89  2002/03/05 04:03:22  xrayjones
//   Featherstone constraints seem to be working.  Woo!
//
//   Revision 1.88  2002/03/04 15:44:20  xrayjones
//   Featherstone stuff
//
//   Revision 1.87  2002/03/02 21:53:09  xrayjones
//   Fixing more featherstone bugs
//
//   Revision 1.86  2002/03/02 19:15:47  xrayjones
//   Impulse /constraint stuff
//
//   Revision 1.85  2002/03/02 18:41:44  xrayjones
//   Fixed some featherstone constraint/impulse bugs
//
//   Revision 1.84  2002/03/02 17:31:24  xrayjones
//   Fixing impulse stuff for featherstone dynamics
//
//   Revision 1.83  2002/02/28 17:08:02  xrayjones
//   Actuator inertias working w/ featherstone
//
//   Revision 1.82  2002/02/28 17:00:46  xrayjones
//   Fixing bugs
//
//   Revision 1.81  2002/02/28 16:51:02  xrayjones
//   Adding actuator inertia for featherstone dynamics
//
//   Revision 1.80  2002/02/28 02:06:22  xrayjones
//   Featherstone fixes
//
//   Revision 1.79  2002/02/27 23:49:36  xrayjones
//   Fixing bugs
//
//   Revision 1.78  2002/02/27 06:11:22  xrayjones
//   argh
//
//   Revision 1.77  2002/02/24 03:46:40  xrayjones
//   Adding featherstone constraint stuff
//
//   Revision 1.76  2002/02/21 17:02:23  xrayjones
//   Adding stuff for featherston+constraints
//
//   Revision 1.75  2002/02/20 02:31:23  xrayjones
//   Updated
//
//   Revision 1.74  2002/02/17 05:14:53  xrayjones
//   Featherstone speedups
//
//   Revision 1.73  2002/02/12 06:56:40  xrayjones
//   Woo!  Basic Featherstone stuff is working
//
//   Revision 1.72  2002/02/11 05:56:37  xrayjones
//   Working on Featherstone stuff
//
//   Revision 1.71  2002/02/11 01:14:18  xrayjones
//   Adding stuff for Featherstone dynamics algorithm
//
//   Revision 1.70  2002/01/28 06:24:11  xrayjones
//   More fixes for free-flyer demo
//
//   Revision 1.69  2001/12/13 18:26:38  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <dynoLocal.h>
#pragma hdrstop
#include <dynoConstraint.h>
#include <svd.h>

static int dynamicsCount = 0;

//////////////////////////////////////////////////////////////////////
//
// mechanism class functions
//
//////////////////////////////////////////////////////////////////////

/////////////////////////////////////////////////////////////////////////////
//
// mechanism::mechanism(void)
//
/////////////////////////////////////////////////////////////////////////////
mechanism::mechanism(void) {
  root = NULL;
  parent = NULL;
  offset = 0;
  numDOFs = -1;
  stateSize = 0;
  systemStateSize = 0;
  systemDOFs = 0;
  verboseLevel = mechVerboseLevel;
  dynamicVerboseLevel = ::dynamicVerboseLevel;
  baseType = FIXED_BASE;
  systemVarsAllocated = 0;
  _numLocked = 0;
  _numSystemLocked = 0;
  usedCS = 0;
  recordLinkForces = 0;
  cdim = 0;

  systemVel = NULL;
  systemAcc = NULL;
  xDotDot = NULL;
  omegaDot = NULL;
  Ts = NULL;
  Ms = Minvs = NULL;
  Vs = NULL;

  locked = lockedS = NULL;

  links = new std::vector<link *>;
  joints = new std::vector<joint *>;
  children = new std::vector<mechanism *>;
  bconstraints = new std::vector<constraint *>;
  uconstraints = new std::vector<constraint *>;
  myConstraints = new std::vector<constraint *>;

  constraintsActive = 0;
  tryFeatherstone = useFeatherstone;

  dynamicsDirty = 1;

  as = NULL;
  cs = NULL;
  ds = NULL;
}

/////////////////////////////////////////////////////////////////////////////
//
// mechanism::~mechanism(void)
//
/////////////////////////////////////////////////////////////////////////////
mechanism::~mechanism(void) {
  int i;

  freeEquations();

  for (i = isize(*bconstraints) - 1; i >= 0; i--) {
    constraint *c = getBConstraint(i);
    if (c->inSystem) c->removeFromSystem();
    delete c;
  }

  for (i = isize(*uconstraints) - 1; i >= 0; i--) {
    constraint *c = getUConstraint(i);
    if (c->inSystem) c->removeFromSystem();
    delete c;
  }

  // note: joints are connectors, and are thus deleted by the parts
  // they're connected to
  for (i = 0; i < isize(*links); i++) {
    delete getLink(i);
  }

  delete links;
  delete joints;
  delete children;
  delete bconstraints;
  delete uconstraints;
  delete myConstraints;

  if (cs) delete cs;
  if (as) delete as;

  freeMatrices();
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::countDOFs(void)
//
//////////////////////////////////////////////////////////////////////
int mechanism::countDOFs(void) {
  int i;
  int retval = 1;

  systemStateSize = 0;

  if (!root) {
    numDOFs = 0;
    stateSize = 0;
  }

  switch (baseType) {
    case FIXED_BASE:
      rootDOFs = 0;
      break;

    case PLANAR_BASE:
      rootDOFs = 3;
      break;

    case FREE_BASE:
      rootDOFs = 6;
      break;
  }

  numDOFs = rootDOFs;

  for (i = 0; i < isize(*joints); i++) {
    numDOFs += getJoint(i)->dim();
  }

  stateSize = numDOFs;
  if (baseType == FREE_BASE) {
    // need extra state entry for quaternion
    stateSize++;
  }

  systemStateSize = stateSize;
  systemDOFs = numDOFs;

  for (i = 0; i < isize(*children); i++) {
    if (!getChild(i)->countDOFs()) {
      logError("mechanism::countDOFs");
      logPrintf("  countDOFs failed for child %d\n", i);
      retval = 0;
    }
    if (getChild(i)->offset != systemDOFs) {
      retval = 2;
    }
    systemDOFs += getChild(i)->numDOFs;
    systemStateSize += getChild(i)->stateSize;
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::allocateMatrices(void)
//
//////////////////////////////////////////////////////////////////////
int mechanism::allocateMatrices(void) {
  int i;

  if (numDOFs < 0) {
    if (!countDOFs()) {
      logError("mechanism::allocateMatrices");
      logPrintf("  countDOFs failed.\n");
      return 0;
    }
  }

  M.resize(numDOFs, numDOFs);
  Minv.resize(numDOFs, numDOFs);
  T.resize(numDOFs);
  acc.resize(numDOFs);
  vel.resize(numDOFs);
  V.resize(numDOFs);

  T = V = acc = vel = 0;
  M = 0;

  if (parent) {
    systemVel = parent->systemVel;
    systemAcc = parent->systemAcc;
  } else {
    if (numChildren() > 0) {
      // need to allocate Ms, Ts, etc.

      if (systemVarsAllocated) {
        // already allocated system variables; just resize
#if DYNO_USE_CHECKS
        if (!systemAcc || !Ms || !Ts || !Vs || !Minvs) {
          logError("mechanism::allocateMatrices");
          logPrintf("  systemVarsAllocated is 1, but some system\n");
          logPrintf("  variables are NULL:\n");
          logPrintf("  systemAcc = %p\n", systemAcc);
          logPrintf("  Ms = %p Ts = %p Vs = %p Minvs = %p", Ms, Ts, Vs, Minvs);
          return 0;
        }
#endif
        Ms->resize(systemDOFs, systemDOFs);
        Minvs->resize(systemDOFs, systemDOFs);
        Vs->resize(systemDOFs);
        Ts->resize(systemDOFs);
        systemAcc->resize(systemDOFs);
        systemVel->resize(systemDOFs);
      } else {
        // haven't allocated them yet; do it now
        Ms = new matrix(systemDOFs, systemDOFs);
        Minvs = new matrix(systemDOFs, systemDOFs);
        Vs = new vector(systemDOFs);
        Ts = new vector(systemDOFs);
        systemAcc = new vector(systemDOFs);
        systemVel = new vector(systemDOFs);
      }
      systemVarsAllocated = 1;
      *Ms = 0;
      *Minvs = 0;
      *Vs = 0;
      *Ts = 0;
      *systemAcc = 0;
      *systemVel = 0;
    } else {
      // no children; just set pointers appropriately
      Ms = &M;
      Minvs = &Minv;
      Ts = &T;
      Vs = &V;
      systemAcc = &acc;
      systemVel = &vel;
    }
  }

  for (i = 0; i < numChildren(); i++) {
    getChild(i)->allocateMatrices();
  }

  // FINISH - do locked stuff

  updateSystemVelFromMech();

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::updateLock(void)
//
//////////////////////////////////////////////////////////////////////
int mechanism::updateLock(void) {
  int i, j;

  if (numDOFs < 0) {
    if (!countDOFs()) {
      logError("mechanism::updateLock");
      logPrintf("  countDOFs failed\n");
      return 0;
    }
  }

  inverseIsCurrent = 0;

  if (!locked) {
    _numLocked = 0;
    for (i = 0; i < numJoints(); i++) {
      joint *jt = getJoint(i);

      for (j = 0; j < jt->dim(); j++) {
        if (jt->isLocked(j)) {
          if (!locked) {
            locked = new int[numDOFs];
            bzero(locked, numDOFs * sizeof(int));
          }
          locked[jt->offset + j] = 1;
          _numLocked++;
        }
      }
    }
    if (_numLocked && parent) {
      // we've changed our lock values; notify the parent mech
      parent->updateLock();
    }
  }

  if (!parent && numChildren() > 0) {
    if (!lockedS) {
      int needLockedS = 0;

      if (_numLocked > 0) {
        needLockedS = 1;
        if (!locked) {
          logError("mechanism::updateLock");
          logPrintf("  numLocked = %d, but locked is NULL\n", _numLocked);
          return 0;
        }
      } else {
        for (i = 0; i < numChildren(); i++) {
          mechanism *child = getChild(i);
          if (child->numLocked() > 0) {
            needLockedS = 1;
            break;
          }
        }
      }

      if (needLockedS) {
        // haven't allocated lockedS yet, but we need it
        lockedS = new int[systemDOFs];
        bzero(lockedS, systemDOFs * sizeof(int));
      }
    }
    if (locked) bcopy(locked, lockedS, numDOFs * sizeof(int));

    _numSystemLocked = _numLocked;

    // copy locked[] for each child mech
    for (i = 0; i < numChildren(); i++) {
      mechanism *child = getChild(i);
      child->inverseIsCurrent = 0;
      if (child->numLocked() > 0) {
        bcopy(child->locked, lockedS + child->offset,
              child->numDOFs * sizeof(int));
        _numSystemLocked += child->_numLocked;
      }
    }
  }

  if (!parent) {
    if (_numLocked && !lockedS) {
      if (!locked) {
        logError("mechanism::updateLock");
        logPrintf("  locked is NULL, but _numLocked = %d\n", _numLocked);
        return 0;
      }
      lockedS = locked;
    }
  }

#if DYNO_USE_CHECKS
  int temp = 0;

  if (lockedS && !parent && lockedS != locked) {
    for (i = 0; i < systemDOFs; i++) {
      if (lockedS[i]) temp++;
    }
    if (temp != _numSystemLocked) {
      logError("mechanism::setLock");
      logPrintf("  _numSystemLocked = %d, but counted %d\n", _numSystemLocked,
                temp);
      return 0;
    }
  } else if (!lockedS && _numSystemLocked != 0) {
    logError("mechanism::setLock");
    logPrintf("  _numSystemLocked = %d, but lockedS is NULL\n",
              _numSystemLocked);
    return 0;
  }

  temp = 0;
  if (locked) {
    for (i = 0; i < numDOFs; i++) {
      if (locked[i]) temp++;
    }
  }
  if (temp != _numLocked) {
    logError("mechanism::setLock");
    logPrintf("  _numLocked = %d, but counted %d\n", _numLocked, temp);
    return 0;
  }
#endif

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::setLock(int sysOffset, int val)
//
//////////////////////////////////////////////////////////////////////
int mechanism::setLock(int sysOffset, int val) {
  inverseIsCurrent = 0;
  if (numDOFs < 0) {
    if (!allocateMatrices()) {
      logError("mechanism::setLock");
      logPrintf("  allocateMatrices failed\n");
      return 0;
    }
  }
  if (sysOffset >= offset && sysOffset < offset + numDOFs) {
    // the indicated DOF is part of this mechanism, rather than a
    // child mechanism
    if (val) {
      if (!locked) {
        locked = new int[numDOFs];
        bzero(locked, numDOFs * sizeof(int));
      }
      if (locked[sysOffset - offset]) return 1;  // no change
      locked[sysOffset - offset] = 1;
      _numLocked++;
    } else {
      if (!locked || !locked[sysOffset - offset]) return 1;  // no change
      locked[sysOffset - offset] = 0;
      _numLocked--;
    }
    if (parent) {
      // need to notify parent as well
      parent->setLock(sysOffset, val);
    }
  } else {
    // the indicated DOF is either for a child, or could be wrong
    if (numChildren() == 0) {
      logError("mechanism::setLock");
      logPrintf("  dof out of range: %d  (should be 0..%d)\n", sysOffset,
                numDOFs - 1);
      return 0;
    }
    if (sysOffset > systemDOFs) {
      logError("mechanism::setLock");
      logPrintf("  dof out of range for system: %d (should be 0..%d)\n",
                sysOffset, systemDOFs - 1);
      return 0;
    }
  }

  if (!parent) {
    if (numChildren() > 0) {
      if (!lockedS) {
        if (!updateLock()) {
          logError("mechanism::setLock");
          logPrintf("  updateLock failed\n");
          return 0;
        }
        return 1;
      }
    } else if (!lockedS)
      lockedS = locked;

    if (val && !lockedS[sysOffset]) {
      lockedS[sysOffset] = 1;
      _numSystemLocked++;
    } else if (!val && lockedS[sysOffset]) {
      lockedS[sysOffset] = 0;
      _numSystemLocked--;
    }
    // the count was updated above if the arrays are the same
    if (lockedS == locked) _numSystemLocked = _numLocked;
  }

  return 1;
}

/////////////////////////////////////////////////////////////////////////////
//
// mechanism::nameLinks(void)
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::nameLinks(void) {
  int i;

  for (i = 0; i < isize(*links); i++) {
    char *temp = new char[20];
    sprintf(temp, "link%d", i);
    getLink(i)->name = temp;
  }
}

/////////////////////////////////////////////////////////////////////////////
//
// void mechanism::print(link *l)
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::print(link *l) {
  int i;
  if (l == NULL) l = root;

  logPrintf("id: %d\n", l->idx);
  if (l->parent) {
    logPrintf("  parent: %d\n", l->parent->idx);
    if (!l->parentJoint) {
      logPrintf("  no parentJoint!\n");
    } else if (l->parentJoint->l0 != l->parent) {
      logPrintf("  bad parentJoint!\n");
    }
  } else {
    logPrintf("  <root node>\n");
  }
  logPrintf("  children: ");
  for (i = 0; i < isize(*l->children); i++) {
    logPrintf("%d ", l->getChild(i)->idx);
  }
  logPrintf("\n");
  for (i = 0; i < isize(*l->children); i++) {
    print(l->getChild(i));
  }
}

/////////////////////////////////////////////////////////////////////////////
//
// int mechanism::findRoot(void)
//
/////////////////////////////////////////////////////////////////////////////
int mechanism::findRoot(void) {
  int i;
  root = NULL;
  for (i = 0; i < isize(*links); i++) {
    if (!getLink(i)->parent) {
      if (!root) {
        root = getLink(i);
      } else {
        logError("mechanism::findRoot");
        logPrintf("  found multiple links with no parents\n");
        return 0;
      }
    }
  }
  return 1;
}

/////////////////////////////////////////////////////////////////////////////
//
// void mechanism::setRoot(link *m)
//
/////////////////////////////////////////////////////////////////////////////
int mechanism::setRoot(link *m) {
  if (!rotateTree2(m)) {
    logError("mechanism::setRoot");
    logPrintf("  rotateTree2 failed\n");
    return 0;
  }
  root = m;
  m->parent = NULL;
  m->parentJoint = NULL;
  return 1;
}

/////////////////////////////////////////////////////////////////////////////
//
// bool linkCmp(const link *l1, const link *l2)
//
/////////////////////////////////////////////////////////////////////////////
static bool linkCmp(const link *l1, const link *l2) {
  return l1->idx < l2->idx;
}

/////////////////////////////////////////////////////////////////////////////
//
// bool jointCmp(const joint *j1, const joint *j2)
//
/////////////////////////////////////////////////////////////////////////////
static bool jointCmp(const joint *j1, const joint *j2) {
  return j1->idx < j2->idx;
}

typedef struct linkNodeStruct {
  struct linkNodeStruct *next;
  link *l;
} linkNode;

/////////////////////////////////////////////////////////////////////////////
//
// void mechanism::renumberLinksAndJoints(void)
//
/////////////////////////////////////////////////////////////////////////////
int mechanism::renumberLinksAndJoints(void) {
  linkNode *head, *tail, *dead;
  link *l, *l2;
  int lcount;
  int jcount;
  int i, j;
  int retval = 1;

  head = new linkNode;
  head->next = NULL;
  head->l = root;
  tail = head;

  lcount = 0;
  jcount = 0;

  for (i = 0; i < isize(*links); i++) {
    l = getLink(i);
    if (verboseLevel >= SO_INFO) {
      logPrintf("%p    parent = %p\n", l, l->parent);
    }
    for (j = 0; j < isize(*l->children); j++) {
      l2 = l->getChild(j);
      if (verboseLevel >= SO_INFO) {
        logPrintf("  %p   parent = %p\n", l2, l2->parent);
        fflush(stdout);
      }
    }
    l->idx = -1;
  }

  // do a breadth-first traversal of the mechanism graph to order links
  while (head) {
    l = head->l;
    if (verboseLevel >= SO_INFO) {
      logPrintf(" %d ", lcount);
      fflush(stdout);
    }
    l->idx = lcount++;

    for (i = 0; i < isize(*l->joints); i++) {
      if (l->getJoint(i)->l0 == l) l->getJoint(i)->idx = jcount++;
    }

    for (i = 0; i < isize(*l->children); i++) {
      l2 = l->getChild(i);
      if (l2->idx >= 0) {
        logPrintf("\n");
        logError("mechanism::renumberLinksAndJoints");
        logPrintf("  Cycle detected: %p.\n", l2);
        retval = 0;
      } else {
        tail->next = new linkNode;
        tail = tail->next;
        tail->next = NULL;
        tail->l = l2;
      }
    }
    dead = head;
    head = head->next;
    delete dead;
  }
  if (verboseLevel >= SO_INFO) {
    logPrintf("\n\n");
  }

  std::stable_sort(joints->begin(), joints->end(), jointCmp);
  std::stable_sort(links->begin(), links->end(), linkCmp);

  if (verboseLevel >= SO_INFO) {
    for (i = 0; i < isize(*links); i++) {
      l = getLink(i);
      if (!l->parent)
        logPrintf("root: %p, id = %d\n", l, l->idx);
      else {
        logPrintf("      %p, id = %d  parent = %p\n", l, l->idx, l->parent);
      }
      fflush(logFP);
    }
  }
  return retval;
}

/////////////////////////////////////////////////////////////////////////////
//
// int mechanism::rotateTree2(link *newParent)
//
/////////////////////////////////////////////////////////////////////////////
int mechanism::rotateTree2(link *newParent) {
  link *oldParent;
  int i;

#if (DYNO_GRAPH_DEBUG >= 2)
  logPrintf("rotating %d (%p)\n", newParent->idx, newParent);
  fflush(stdout);
#endif

  oldParent = newParent->parent;
  if (!oldParent) {
#if (DYNO_GRAPH_DEBUG >= 2)
    logPrintf("At end of tree.\n");
#endif
    return 1;
  }
  for (i = 0; i < isize(*oldParent->children); i++) {
    if ((*oldParent->children)[i] == newParent) {
      removeAt(*oldParent->children, i);
      break;
    }
  }
  if (oldParent->parent) {
    if (!rotateTree2(oldParent)) return 0;
  }
  oldParent->parent = newParent;
  if (newParent->parentJoint) {
    newParent->parentJoint->swapLinks();
  }
  newParent->children->push_back(oldParent);
  return 1;
}

/////////////////////////////////////////////////////////////////////////////
//
// int mechanism::setPoseFromJoints(void)
//
/////////////////////////////////////////////////////////////////////////////
int mechanism::setPoseFromJoints(void) {
  int i;
  int limited = 0;

  if (!dynamicsDirty) dynamicsDirty = 1;

  if (ds && ds->getMode() == dynamicSystem::KINEMATIC) {
    // enforce joint limits
    for (i = 0; i < isize(*joints); i++) {
      getJoint(i)->enforceLimits(limited);
    }
  }
  for (i = 0; i < isize(*joints); i++) {
    getJoint(i)->matrixCurrent = 0;
    getJoint(i)->updateMatrix();
  }

  return setPoseDFS(root);
}

/////////////////////////////////////////////////////////////////////////////
//
// int mechanism::setPoseFromJoints(const quaternion &q, const triple &t)
//
/////////////////////////////////////////////////////////////////////////////
int mechanism::setPoseFromJoints(const quaternion &q, const triple &t) {
  root->Q = q;
  if (baseType == PLANAR_BASE) {
    root->Q.i = root->Q.j = 0;
    root->Q.normalize();
  }
  int i;
  int limited = 0;

  if (!dynamicsDirty) dynamicsDirty = 1;

  if (ds && ds->getMode() == dynamicSystem::KINEMATIC) {
    // enforce joint limits
    for (i = 0; i < isize(*joints); i++) {
      getJoint(i)->enforceLimits(limited);
    }
  }
  for (i = 0; i < isize(*joints); i++) {
    getJoint(i)->matrixCurrent = 0;
    getJoint(i)->updateMatrix();
  }

  triple Offset(t);
  return setPoseDFS(root, &Offset);
}

/////////////////////////////////////////////////////////////////////////////
//
// int mechanism::setPoseDFS(link *root, triple *Offset)
//
/////////////////////////////////////////////////////////////////////////////
int mechanism::setPoseDFS(link *root, triple *Offset) {
  tmatrix tm;
  int i;
  int retval = 1;

  if (root->parent) {
    root->updateParentTransform();
    root->parent->getOriginPose(tm);
    tm *= root->toParent;
    root->setOriginPose(tm);
  } else {
    // this is the root, so we need to do some extra stuff here
    triple t;
    root->r = root->Q;
    root->toParent = root->r;

    if (Offset) {
      // offset for link was supplied; set x from it
      root->x = *Offset + root->r * root->com;
    } else {
      // no offset for link, so compute it from x
      t = root->x - root->r * root->com;
      Offset = &t;
    }
    root->toParent[0][3] = (*Offset)(0);
    root->toParent[1][3] = (*Offset)(1);
    root->toParent[2][3] = (*Offset)(2);

    computeWorldspaceInertia(root->r, root->I, root->Ibody);
    computeWorldspaceInertia(root->r, root->Iinv, root->IbodyInv);
  }

  if (root->parentJoint) {
    retval &= root->parentJoint->updateWorldState();
  }
  for (i = 0; i < isize(*root->children); i++) {
    retval &= setPoseDFS(root->getChild(i));
  }

  return retval;
}

int mechanism::setBaseType(baseMotionType newType) {
  int retval;

  if (newType == PLANAR_BASE) {
    logError("mechanism::setBaseType");
    logPrintf("  planar bases not yet tested\n");
    return 0;
  }

  if (baseType == newType) return 1;
  baseType = newType;
  if (parent)
    retval = parent->countDOFs();
  else
    retval = countDOFs();
  if (retval) {
    retval &= freeEquations();
    retval &= allocateEquations();
  }
  if (!retval) {
    logError("mechanism::setBaseType");
    logPrintf("  failed to set base type (see above)\n");
  }

  return retval;
}

/////////////////////////////////////////////////////////////////////////////
//
// void mechanism::printPose(void)
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::printPose(void) {
  int i, j;

  for (i = 0; i < isize(*links); i++) {
    link *l = getLink(i);

    logPrintf("link %d: m = %.3f  x = <%.3f %.3f %.3f>  I =\n", i, l->mass,
              l->x(0), l->x(1), l->x(2));
    PRINT_QUATERNION(l->Q);
    for (j = 0; j < 3; j++) {
      logPrintf("   %.4f %.4f %.4f\n", l->I(j, 0), l->I(j, 1), l->I(j, 2));
    }
    logPrintf("  Ibody = \n");
    for (j = 0; j < 3; j++) {
      logPrintf("   %.4f %.4f %.4f\n", l->Ibody(j, 0), l->Ibody(j, 1),
                l->Ibody(j, 2));
    }
    if (i < isize(*joints)) {
      joint *jt = getJoint(i);
      logPrintf("joint %d: type = %s dim = %d\n", jt->idx, jt->typeName(),
                jt->dim());
      PRINT_TRIPLE(jt->origin);
      PRINT_VECTOR(jt->pos);
      PRINT_VECTOR(jt->vel);
      for (j = 0; j < jt->dim(); j++) {
        PRINT_TRIPLE(jt->axis[j]);
      }
    }
  }
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::freeMatrices(void)
//
//////////////////////////////////////////////////////////////////////
int mechanism::freeMatrices(void) {
  if (systemVarsAllocated) {
    if (systemVel) delete systemVel;
    if (systemAcc) delete systemAcc;
    if (Ms) delete Ms;
    if (Minvs && Minvs != &Minv) delete Minvs;
    if (Vs) delete Vs;
    if (Ts) delete Ts;
  }

  Ms = Minvs = NULL;
  Ts = NULL;

  systemVel = systemAcc = NULL;

  if (lockedS && lockedS != locked) delete[] lockedS;
  if (locked) delete[] locked;

  locked = NULL;
  lockedS = NULL;
  systemVarsAllocated = 0;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::checkGraphConsistency(void)
//
//////////////////////////////////////////////////////////////////////
int mechanism::checkGraphConsistency(void) {
  int retval = 1;
  int i, j, k;
  const char *fn = "mechanism::checkGraphConsistency";

  for (i = 0; i < numLinks(); i++) {
    link *l = getLink(i);
#if (DYNO_GRAPH_DEBUG >= 2)
    logPrintf("checking link %d\n", l->idx);
#endif
    //////////////////////////////
    // check parent and parentJoint
    //////////////////////////////

    if ((l->parent && !l->parentJoint) || (!l->parent && l->parentJoint)) {
      logError(fn);
      logPrintf("  link %d:\n");
      logPrintf("  parent = %p but parentJoint = %p\n", l->parent,
                l->parentJoint);
      return 0;
    }

    if (l->parentJoint) {
      if (l->parentJoint->l1 != l) {
        logError(fn);
        logPrintf("  link %d: parentJoint->l1 = %p (should be %p)\n", i,
                  l->parentJoint->l1, this);
        return 0;
      }
      if (l->parentJoint->l0 != l->parent) {
        logError(fn);
        logPrintf("  link %d: parentJoint->l0 = %p (should be %p)\n", i,
                  l->parentJoint->l0, parent);
      }
    }

    //////////////////////////////
    // check parts
    //////////////////////////////

    for (j = 0; j < l->numParts(); j++) {
      part *p = l->getPart(j);

      if (p->l != l) {
        logError(fn);
        logPrintf("  part %p (%s)->l = %p, should be %p\n", p, p->name, p->l,
                  l);
        return 0;
      }

      // check parentConnector
      if (p->parentConnector) {
        if (!p->parentConnector->c) {
          logError(fn);
          logPrintf("  part %p (%s)'s parentConnector has no connection\n", p,
                    p, p->name);
          return 0;
        }

        // check parentConnector part vs this part
        if (p->parentConnector->c->c1->p != p) {
          logError(fn);
          logPrintf("  link %d (%p), part %p (%s): \n", l->idx, l, p, p->name);
          logPrintf("  bad parentConnector: c1 = %p (%s), should be %p (%s)\n",
                    p->parentConnector->c->c1->p,
                    p->parentConnector->c->c1->p->name, p, p->name);
          if (p->parentConnector->c->c0->p == p) {
            logPrintf("  connection appears to be reversed (c0->p = this)\n");
          }
          if (p->parentConnector->getOtherPart() == p->parent) {
            logPrintf("  other part is parent\n");
          }
          logPrintf("  other link: %d (%p)\n",
                    p->parentConnector->getOtherPart()->l->idx,
                    p->parentConnector->getOtherPart()->l);
          if (p->parentConnector->c->isJoint()) logPrintf(" --joint-- \n");
          retval = 0;
          break;
        }

        // check parent part vs parentConnector other part
        if (p->parentConnector->c->c0->p->l == l &&
            p->parentConnector->c->c0->p != p->parent) {
          logError(fn);
          logPrintf("  bad parentConnector->otherPart %p (%s) \n",
                    p->parentConnector->c->c0->p,
                    p->parentConnector->c->c0->p->name);
          logPrintf("  for part %p (%s); should be %p\n", p, p->name,
                    p->parent);
          retval = 0;
          break;
        }

      } else if (l != root && p->root != p) {
        logError(fn);
        logPrintf("  part %p (%s) has no parentConnector, but is not\n", p,
                  p->name);
        logPrintf("  root part of root link.\n");
        logPrintf("  l = %p  root = %p  p->root = %p\n", l, root, p->root);
        retval = 0;
        break;
      }

      // make sure parent connector is in list
      if (p->parentConnector && !contains(*p->connectors, p->parentConnector)) {
        logError("fn");
        logPrintf("  part %p (%s)'s parentConnector is not in list\n", p,
                  p->name);
        retval = 0;
        break;
      }

      // now check child connections
      for (k = 0; k < p->numConnectors(); k++) {
        connector *c = p->getConnector(k);
        if (!c->c) continue;

        if (c == p->parentConnector) {
          if (c->c->c1 != c) {
            logError(fn);
            logPrintf("  part %p (%s) connector %d is bad\n", p, p->name, k);
            logPrintf("    <parentConnector>\n");
            if (c->c->isJoint()) logPrintf(" --joint-- \n");
            retval = 0;
            break;
          }
          continue;  // already checked
        }

        if (c->c->c0 != c) {
          logError(fn);
          logPrintf("  link %d, part %d\n", i, j);
          logPrintf("  part %p (%s) connector %d is bad\n", p, p->name, k);
          if (c->c->isJoint()) logPrintf(" --joint-- \n");
          retval = 0;
          break;
        }
      }
    }
  }

  for (i = 0; i < numJoints(); i++) {
#if (DYNO_GRAPH_DEBUG >= 2)
    logPrintf("checking joint %d\n", i);
#endif
    joint *jt = getJoint(i);

    if (jt->l1->parent != jt->l0) {
      logError(fn);
      logPrintf("  joint %d: l1->parent != l0\n");
      logPrintf("  l0 = %p  l1 = %p  l1->parent = %p\n", jt->l0, jt->l1,
                jt->l1->parent);
      retval = 0;
      break;
    }

    if (jt->c0->p->l != jt->l0) {
      logError(fn);
      logPrintf("  joint %d: connector 0's part is not l0\n");
      retval = 0;
      break;
    }

    if (jt->c1->p->l != jt->l1) {
      logError(fn);
      logPrintf("  joint %d: connector 1's part is not l1\n");
      retval = 0;
      break;
    }
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// mechanism dynamics stuff
//
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// int mechanism::setStart(int newStart)
//   returns 0 on error, 1 on success, and 2 if setOffset() needs to be
//   called.
//
//////////////////////////////////////////////////////////////////////
int mechanism::setOffset(int newOffset) {
  int i, j;

  if (numDOFs < 0) {
    if (!countDOFs()) {
      logError("mechanism::setOffset");
      logPrintf("  countDOFs failed\n");
      return 0;
    }
  }

  offset = newOffset;

  if (xDotDot) {
    xDotDot->clear();
    omegaDot->clear();
  }

  switch (baseType) {
    case PLANAR_BASE:
      newOffset += 3;
      if (xDotDot) {
        xDotDot->flags[offset + 1] = 1;
        xDotDot->flags[offset + 2] = 1;
        omegaDot->flags[offset + 3] = 1;

        xDotDot->v[0][offset + 1] = 1;
        xDotDot->v[1][offset + 2] = 1;
        omegaDot->v[2][offset + 3] = 1;
      }
      break;

    case FREE_BASE:
      newOffset += 6;
      if (xDotDot) {
        xDotDot->flags[offset + 1] = 1;
        xDotDot->flags[offset + 2] = 1;
        xDotDot->flags[offset + 3] = 1;
        omegaDot->flags[offset + 4] = 1;
        omegaDot->flags[offset + 5] = 1;
        omegaDot->flags[offset + 6] = 1;

        xDotDot->v[0][offset + 1] = 1;
        xDotDot->v[1][offset + 2] = 1;
        xDotDot->v[2][offset + 3] = 1;
        omegaDot->v[0][offset + 4] = 1;
        omegaDot->v[1][offset + 5] = 1;
        omegaDot->v[2][offset + 6] = 1;
      }
      break;
  }
  if (xDotDot) xDotDot->updateFlags();
  if (omegaDot) omegaDot->updateFlags();

  dynamicsFlagsDirty = 1;
  dynamicsDirty = 1;

  int lockNeedsUpdated = 0;  // hey yinz

  for (i = 0; i < isize(*joints); i++) {
    joint *jt = getJoint(i);
    jt->idx = i;
    if (!jt->setOffset(newOffset)) {
      logError("mechanism::setOffset");
      logPrintf("  joint::setOffset failed for joint %d\n", i);
      return 0;
    }

    if (!lockNeedsUpdated) {
      for (j = 0; j < jt->dim(); j++) {
        if (jt->isLocked(j)) {
          lockNeedsUpdated = 1;
          break;
        }
      }
    }
    newOffset += jt->dim();
  }

  if (lockNeedsUpdated) {
    if (!updateLock()) {
      logError("mechanism::setOffset");
      logPrintf("  updateLock() failed\n");
      return 0;
    }
  }

  int cnt = numDOFs;
  for (i = 0; i < numChildren(); i++) {
    if (getChild(i)->offset != cnt) {
      if (!getChild(i)->setOffset(cnt)) {
        logError("mechanism::countDOFs");
        logPrintf("  setOffset() failed for child mechanism %d\n", i);
        return 0;
      }
    }
    cnt += getChild(i)->numDOFs;
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::addConstraintToSystem(constraint *c)
//
//////////////////////////////////////////////////////////////////////
int mechanism::addConstraintToSystem(constraint *c, int resizeSystem) {
  if (parent) {
    logError("mechanism::addConstraint");
    logPrintf("  this method should only be called for parent mechs\n");
    return 0;
  }

  if (resizeSystem) {
    int status = countDOFs();
    if (!status) {
      logError("mechanism::addConstraint");
      logPrintf("  countDOFs failed\n");
      return 0;
    }

    if (!resizeEquations(systemDOFs)) {
      logError("mechanism::addConstraint");
      logPrintf("  countDOFs failed\n");
      return 0;
    }

    if (status == 2) {
      // countDOFs found a child mechanism w/ old offset
      logPrintf("mechanism::addConstraint: setting offset\n");
      if (!setOffset(0)) {
        logError("mechanism::addConstraint");
        logPrintf("  setOffset(0) failed\n");
        return 0;
      }
    }
  }

  if (!c->createConstraintEquations()) {
    logError("mechanism::addConstraint");
    logPrintf(
        "constraint %p (%s)->createConstraintEquations() "
        "returned 0.\n",
        c, c->className());
    return 0;
  }

  if (IS_OF_TYPE(c, bconstraint, 1)) {
    bconstraints->push_back(c);
  } else {
    uconstraints->push_back(c);
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::removeConstraintFromSystem(constraint *c)
//
//////////////////////////////////////////////////////////////////////
int mechanism::removeConstraintFromSystem(constraint *c) {
  if (parent) {
    logError("mechanism::removeConstraintFromSystem");
    logPrintf("  this method should only be called for parent mechs\n");
    return 0;
  }

  if (IS_OF_TYPE(c, bconstraint, 1)) {
    if (removeValue(*bconstraints, c) == -1) {
      logWarning("mechanism::removeConstraintFromSystem");
      logPrintf("  bconstraint %p (%s) not found.\n", c, c->className());
      return 0;
    }
  } else {
    if (removeValue(*uconstraints, c) == -1) {
      logWarning("mechanism::removeConstraintFromSystem");
      logPrintf("  uconstraint %p (%s) not found.\n", c, c->className());
      return 0;
    }
  }

  if (!c->deleteConstraintEquations()) {
    logError("mechanism::removeConstraintFromSystem");
    logPrintf("constraint %p (%s)->deleteConstraintEquations returned 0\n", c,
              c->className());
    return 0;
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::deleteAllConstraints(void)
//
//////////////////////////////////////////////////////////////////////
int mechanism::deleteAllConstraints(void) {
  int i;
  int retval = 1;

  if (!ds && (numUConstraints() || numBConstraints())) {
    logError("mechanism::deleteAllConstraints");
    logPrintf("  no dynamicSystem, but mechanism has constraints\n");
    logPrintf("  <internal error>\n");
    return 0;
  }

  for (i = 0; i < numUConstraints();) {
    uconstraint *c = getUConstraint(i);
    if (!ds->deleteObject(c)) {
      logError("mechanism::deleteAllConstraints");
      logPrintf("  removeConstraint failed for uconstraint %s\n",
                c->className());
      retval = 0;
    }
  }

  for (i = 0; i < numBConstraints();) {
    bconstraint *c = getBConstraint(i);
    if (!ds->deleteObject(c)) {
      logError("mechanism::deleteAllConstraints");
      logPrintf("  removeConstraint failed for bconstraint %s\n",
                c->className());
      retval = 0;
    }
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::updateAfterImpulse(vector *TmV)
//
//////////////////////////////////////////////////////////////////////

int mechanism::updateAfterImpulse(vector *TmV) {
  int retval;

  updateMechFromSystemVel();

  setDirtyFlags();
  retval = setDynamicValues();
  retval &= evaluateEquations(1);

  if (TmV) {
    *TmV = *Ts - *Vs;
    *systemAcc = *Minvs * (*TmV);
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::allocateEquations(void)
//
//////////////////////////////////////////////////////////////////////

int mechanism::allocateEquations(void) {
  int i;

  if (xDotDot || omegaDot) {
    if (verboseLevel >= SO_INFO) {
      logPrintf("mechanism::allocateEquations");
      logPrintf("  xDotDot and/or omegaDot are non-NULL already.\n");
    }
    return 1;
  }

  if (numDOFs < 0) {
    if (!countDOFs()) {
      logError("mechanism::allocateEquations");
      logPrintf("  countDOFs failed\n");
      return 0;
    }
  }

  xDotDot = new svTriple(systemDOFs + 1);
  xDotDot->name = "xDotDot";
  xDotDot->ref();
  omegaDot = new svTriple(systemDOFs + 1);
  omegaDot->name = "omegaDot";
  omegaDot->ref();

  for (i = 0; i < isize(*links); i++) {
    if (!getLink(i)->allocateEquations(systemDOFs + 1)) {
      logError("mechanism::allocateEquations");
      logPrintf("  link::allocateEquations() failed for link %d\n", i);
      return 0;
    }
  }

  for (i = 0; i < isize(*joints); i++) {
    if (!getJoint(i)->allocateEquations(systemDOFs + 1)) {
      logError("mechanism::allocateEquations");
      logPrintf("  joint::allocateEquations() failed for joint %d\n", i);
      return 0;
    }
  }

  dynamicsDirty = 1;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::freeEquations(void)
//
//////////////////////////////////////////////////////////////////////
int mechanism::freeEquations(void) {
  int i;

  if (!xDotDot || !omegaDot) {
    if (verboseLevel >= SO_INFO) {
      logPrintf("mechanism::freeEquations");
      logPrintf("  xDotDot and/or omegaDot are NULL already: %p %p.\n", xDotDot,
                omegaDot);
    }
    return 1;
  }

  if (verboseLevel >= SO_INFO) {
    logPrintf("in mechanism::freeEquations");
  }

  xDotDot->unref();
  xDotDot = NULL;
  omegaDot->unref();
  omegaDot = NULL;

  for (i = 0; i < isize(*links); i++) {
    if (!getLink(i)->freeEquations()) {
      logError("mechanism::freeEquations");
      logPrintf("  link::freeEquations() failed for link %d\n", i);
      return 0;
    }
  }

  for (i = 0; i < isize(*joints); i++) {
    if (!getJoint(i)->freeEquations()) {
      logError("mechanism::freeEquations");
      logPrintf("  joint::freeEquations() failed for joint %d\n", i);
      return 0;
    }
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::createEquations(void)
//
//////////////////////////////////////////////////////////////////////

int mechanism::createEquations(void) {
  int i;

  if (verboseLevel >= SO_INFO) {
    logPrintf("mechanism::createEquations: mech = %p\n", this);
  }

  if (numDOFs < 0) {
    if (!countDOFs()) {
      logError("mechanism::createEquations");
      logPrintf("  countDOFs failed.\n");
      return 0;
    }
  }

  if (!xDotDot) {
    if (!allocateEquations()) {
      logError("mechanism::createEquations");
      logPrintf("  allocateEquations failed.\n");
      return 0;
    }
  }

  if (!setOffset(offset)) {
    logError("mechanism::createEquations");
    logPrintf("  setOffset failed.\n");
    return 0;
  }

  if (!root) return 1;

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("  setting root vcDotS, omegaDotS\n");
  }
  if (baseType == FIXED_BASE) {
    root->vcDotS->set(0);
    root->vDotS->set(0);
    root->omegaDotS->set(0);
  } else {
    *root->vcDotS = *xDotDot;
    *root->vDotS = *xDotDot;
    *root->omegaDotS = *omegaDot;
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("  calling root->createEquations\n");
  }
  if (!root->createEquations()) {
    logError("mechanism::createEquations");
    logPrintf("  root->createEquations failed.\n");
    return 0;
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("  calling createEquations for child mechs\n");
  }

  for (i = 0; i < numChildren(); i++) {
    if (!getChild(i)->createEquations()) {
      logError("mechanism::createEquations");
      logPrintf("  createEquations failed for child %d\n", i);
      return 0;
    }
  }

  dynamicsDirty = 1;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::clearForceAccumulators(void)
//
//////////////////////////////////////////////////////////////////////

int mechanism::clearForceAccumulators(void) {
  int i;

  if (!dynamicsDirty) dynamicsDirty = 1;

  T = 0;

  for (i = 0; i < numLinks(); i++) {
    getLink(i)->clearForceAccumulators();
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::evaluateEquations(int onlyConst)
//
//////////////////////////////////////////////////////////////////////
int mechanism::evaluateEquations(int onlyConst, int setDynamicConstants) {
  int i, j;
  int jtIndex = 0;
  int applyConstraints = 0;

  if (dynamicsCount >= featherstoneBreakpoint && featherstoneBreakpoint > 0) {
    useFeatherstone = 0;
    useFeatherstoneConstraints = 0;
    tryFeatherstone = 0;
  }

  if (dynamicVerboseLevel >= SO_DEBUG) {
    logPrintf("\n\n##############################\n");
    logPrintf("\nmechanism::evaluateEquations: dynamicsDirty = %d\n",
              dynamicsDirty);
    logPrintf("\n##############################\n\n");
  }

  if (!root) return 1;
  if (!dynamicsDirty) return 1;

  ////////////////////////////////////////
  // if systemDOFs have changed,
  // update things
  ////////////////////////////////////////
  if (dynamicsDirty == -1 && !parent) {
    dynamicsDirty = 1;

    if (lockedS) {
      int *newLocked = new int[systemDOFs];
      bzero(newLocked, systemDOFs * sizeof(int));
      bcopy(lockedS, newLocked, systemDOFs * sizeof(int));
      delete[] lockedS;
      if (lockedS == locked) locked = newLocked;
      lockedS = newLocked;
    }

    int oldDOFs = systemDOFs;

    if (!countDOFs()) {
      logError("mechanism::addConstraint");
      logPrintf("  countDOFs failed\n");
      return 0;
    }

    if (systemDOFs != oldDOFs) {
      if (!resizeEquations(systemDOFs)) {
        logError("mechanism::addConstraint");
        logPrintf("  countDOFs failed\n");
        return 0;
      }
      if (!allocateMatrices()) {
        logError("mechanism::addConstraint");
        logPrintf("  allocateMatrices() failed\n");
      }
    }
  }

  if (setDynamicConstants) {
    setDynamicValues();
  }
  if (baseType == PLANAR_BASE) tryFeatherstone = 0;
  if (tryFeatherstone) {
    dynamicsDirty = 0;

    // evaluate children's equations
    for (i = 0; i < numChildren(); i++) {
      getChild(i)->tryFeatherstone = 1;
      if (!getChild(i)->evaluateEquations(onlyConst)) {
        logError("mechanism::evaluateEquations");
        logPrintf("  child %d failed to evaluate equations\n", i);
        return 0;
      }
    }

    if ((numChildren() > 0 && systemAcc->size() != systemDOFs) ||
        (numChildren() == 0 && acc.size() != numDOFs)) {
      allocateMatrices();
    }

    return 1;
  }

  // we need to fill out the M and V matrices; make sure they're
  // allocated.  Note that this function is called for parent
  // and child mechanisms, and they all put their data into their
  // respective M matrices rather than into the parent's Ms matrix
  if (M.nrows() != numDOFs || M.ncols() != numDOFs || !Ms ||
      (numChildren() > 0 && !systemVarsAllocated)) {
    allocateMatrices();
  }

  ////////////////////////////////////////
  // update dynamics flags if necessary
  ////////////////////////////////////////
  if (dynamicsFlagsDirty) {
    if (dynamicVerboseLevel >= SO_ULTRASPEW) {
      logPrintf("**** Dynamics flags dirty--setting dirty ****\n");
      logPrintf("  before:\n");
      printDynamicsDirty();
    }
    setDirtyFlags();
    dynamicsFlagsDirty = 0;
    updateFlags();

    if (dynamicVerboseLevel >= SO_ULTRASPEW) {
      logPrintf("**** after setting dirty flags: ****\n");
      printDynamicsDirty();
    }
    dynamicsDirty = 1;
  }

  setDirtyFlags();
  // evaluate root link's equations
  if (baseType != FIXED_BASE) {
    root->FS->eval(onlyConst);
    root->NS->eval(onlyConst);
    if (xDotDot) xDotDot->eval(onlyConst);
    if (omegaDot) omegaDot->eval(onlyConst);
  }

  // evaluate joint equations
  for (i = 0; i < numJoints(); i++) {
    if (!getJoint(i)->evaluateEquations(onlyConst)) {
      logError("mechanism::evaluateEquations");
      logPrintf("  joint %d failed to evaluate equations\n", i);
      return 0;
    }
  }

  // evaluate children's equations
  for (i = 0; i < numChildren(); i++) {
    if (!getChild(i)->evaluateEquations(onlyConst)) {
      logError("mechanism::evaluateEquations");
      logPrintf("  child %d failed to evaluate equations\n", i);
      return 0;
    }
  }

  for (i = 0; i < numBConstraints(); i++) {
    if (!getBConstraint(i)->eval(onlyConst)) {
      logError("mechanism::evaluateEquations");
      logPrintf("  bconstraint %d (%p, %s)\n", i, getBConstraint(i),
                getBConstraint(i)->className());
      return 0;
    }
  }

  for (i = 0; i < numUConstraints(); i++) {
    if (!getUConstraint(i)->eval(onlyConst)) {
      logError("mechanism::evaluateEquations");
      logPrintf("  bconstraint %d (%p, %s)\n", i, getUConstraint(i),
                getUConstraint(i)->className());
      return 0;
    }
  }

  switch (baseType) {
    case PLANAR_BASE:
      if (!onlyConst) {
        M.setRow(0, root->FS->v[0] + offset + 1);
        M.setRow(1, root->FS->v[1] + offset + 1);
        M.setRow(2, root->NS->v[2] + offset + 1);
      }
      V(0) = root->FS->v[0][0];
      V(1) = root->FS->v[1][0];
      V(2) = root->NS->v[2][0];
      jtIndex = 3;
      break;

    case FREE_BASE:
      if (xDotDot) xDotDot->eval(onlyConst);
      if (omegaDot) omegaDot->eval(onlyConst);
      for (i = 0; i < 3; i++) {
        if (!onlyConst) {
          M.setRow(i, root->FS->v[i] + offset + 1);
          M.setRow(i + 3, root->NS->v[i] + offset + 1);
        }
        V(i) = root->FS->v[i][0];
        V(i + 3) = root->NS->v[i][0];
      }
      jtIndex = 6;

      break;
  }

  for (i = 0; i < numJoints(); i++) {
    joint *jt = getJoint(i);

    for (int j = 0; j < jt->dim(); j++) {
      const double *jtRow = jt->getCoefficients(j);
      if (!jt->isLocked(j)) {
        if (!onlyConst) M.setRow(jtIndex, jtRow + offset + 1);
        V(jtIndex) = *jtRow;
      }
      jtIndex++;
    }
  }

  if (dynamicVerboseLevel >= SO_ULTRASPEW) {
    printDynamics(1);
  }

  if (dynamicVerboseLevel >= SO_DEBUG) {
    logPrintf("mechanism matrices:\n");
    PRINT_MATRIX(M);
    PRINT_VECTOR(V);
  }

  if (!onlyConst) {
    inverseIsCurrent = 0;
  }

  if (numChildren() > 0) {
    // fill in Ms & Vs from parent & child mechs
    if (!onlyConst) Ms->setBlock(M, 0, 0);
    Vs->setSlice(V, 0);
    for (i = 0; i < numChildren(); i++) {
      mechanism *mech = getChild(i);
      if (!onlyConst) Ms->setBlock(mech->M, mech->offset, mech->offset);
      Vs->setSlice(mech->V, mech->offset);
    }
  }

  dynamicsDirty = 0;

  return 1;
}

int findNaNs(vector &v) {
  int i;

  for (i = 0; i < v.size(); i++) {
    if (v(i) != v(i)) {
      return 1;
    }
  }
  return 0;
}

int fixNaNs(vector &v) {
  int i;

  for (i = 0; i < v.size(); i++) {
    if (v(i) != v(i)) {
      v(i) = 0;
    }
  }
  return 1;
}

int mechanism::updateMassInverse(void) {
  if (inverseIsCurrent) return 1;
  if (numJoints() == 0 && baseType == FREE_BASE) {
    double minv = 1.0 / getLink(0)->mass;
    Minv = 0;
    Minv(0, 0) = minv;
    Minv(1, 1) = minv;
    Minv(2, 2) = minv;
    Minv.setBlock(getLink(0)->Iinv, 3, 3);
  } else {
    if (!inverse(Minv, M, locked)) {
      logError("mechanism::updateMassInverse");
      logPrintf("  inverse failed.\n");
      return 0;
    }
  }
  inverseIsCurrent = 1;
  if (locked) {
    for (int i = 0; i < numDOFs; i++) {
      if (locked[i]) {
        Minv.clearRow(i);
      }
    }
  }
  return 1;
}

int mechanism::computeSystemInverse(void) {
  int i;
  int retval = 1;

  if (!updateMassInverse()) {
    PRINT_MATRIX(M);
    retval = 0;
  }
  if (dynamicVerboseLevel >= SO_DEBUG) {
    logPrintf("mechanism::computeSystemInverse:\n");
  }
  if (Minvs != &Minv) {
    *Minvs = 0;
    Minvs->setBlock(Minv, 0, 0);

    for (i = 0; i < numChildren(); i++) {
      mechanism *child = getChild(i);
      if (!child->updateMassInverse()) {
        PRINT_MATRIX(M);
        retval = 0;
      }
      if (dynamicVerboseLevel >= SO_DEBUG) {
        logPrintf("child %d inverse (offset = %d):\n", i, offset);
        PRINT_MATRIX(child->Minv);
        PRINT_MATRIX(*Minvs);
      }
      Minvs->setBlock(child->Minv, child->offset, child->offset);
    }
  }

  if (dynamicVerboseLevel >= SO_DEBUG) {
    PRINT_MATRIX(Minv);
    if (Minvs != &Minv) {
      PRINT_MATRIX(*Minvs);
    }
  }

  if (!retval) {
    logError("mechanism::computeSystemInverse");
    logPrintf("  updateMassInverse() failed (see above)\n");
    logPrintf("  numLocked = %d\n", _numLocked);
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
//  void mechanism::computeAccelerationFromTorque(double *stateDot)
//
//    uses current dynamic info (M, V, T) to compute acceleration.  computes
//    Minv if it hasn't been updated already
//
//    state format = (mech0->pos, mech0->vel, mech1->pos, mech1->vel, ...)
//    stateDot format = (mech0->vel, mech0->acc, mech1->vel, mech1->acc, ...)
//
//    total state vector length is thus 2*systemStateSize
//
//    when an impulse is applied, the velocity components of the state
//    vector are updated.  stateDot is always set in its entirety.
//
//////////////////////////////////////////////////////////////////////
int mechanism::computeAccelerationFromTorque(double *state, double *stateDot,
                                             int &appliedImpulse) {
  vector *accPtr = systemAcc;
  int i;
  int retval = 1;
  vector TmV(systemDOFs);
  int start;

  if (dynamicVerboseLevel >= SO_DEBUG) {
    logPrintf("in mechanism::computeAccelerationFromTorque (%d)\n",
              dynamicsCount);
  }
#if DYNO_USE_CHECKS
  if (parent) {
    logError("mechanism::computeAccelerationFromTorque");
    logPrintf("  this method should only be called for root mechanisms.\n");
    logPrintf("  parent = %p; should be NULL\n", parent);
    logPrintf("  this = %p\n", this);
    return 0;
  }
#endif

  if (!dynamicsDirty) {
    for (i = 0; i < numChildren(); i++) {
      if (getChild(i)->dynamicsDirty) {
        dynamicsDirty = 1;
        break;
      }
    }
  }

  if (dynamicsDirty) evaluateEquations();
  appliedImpulse = 0;

  if (numChildren() > 0) {
    // compose Ts and Vs

    Ts->setSlice(T, 0);
    Vs->setSlice(V, 0);

    for (i = 0; i < numChildren(); i++) {
      mechanism *child = getChild(i);
      Ts->setSlice(child->T, child->offset);
      Vs->setSlice(child->V, child->offset);
    }
  }
  if (findNaNs(*Ts)) {
    logWarning("mechanism::computeAccelerationFromTorque");
    logPrintf("  fixing NaNs in torque command\n");
    fixNaNs(*Ts);
  }
  TmV = *Ts - *Vs;

  usedCS = 0;

  if (!constraintsActive) {
    if (tryFeatherstone) {
      if (!computeDynamicsF()) {
        logError("mechanism::computeAccelerationFromTorque");
        logPrintf("  Featherstone dynamics failed\n");
        return 0;
      }
    } else {
      // don't need Minv, so use cholesky
      if (!doLUD(*Ms, *systemAcc, TmV, lockedS)) {
        logError("mechanism::computeAccelerationFromTorque");
        logPrintf("  singular mass matrix!\n");
        PRINT_MATRIX(*Ms);
        return 0;
      }
    }
  } else {
    if (useFeatherstoneConstraints) {
      if (!computeDynamicsF()) {
        logError("mechanism::computeAccelerationFromTorque");
        logPrintf("  Featherstone dynamics failed\n");
        return 0;
      }
    } else {
      retval = computeSystemInverse();
      if (!retval) {
        logError("mechanism::computeAccelerationFromTorque");
        logPrintf("  computeSystemInverse() failed\n");
        PRINT_MATRIX(*Ms);
        retval = 0;
      }
      retval = 1;
      *systemAcc = *Minvs * TmV;
    }

    if (!cs) {
      cs = new constraintSolver(this);
      cs->verboseLevel = constraintVerboseLevel;
    }
    int temp;

    // the constraint solver needs systemVel, so make sure it's updated
    // now
    updateSystemVelFromMech();

    temp = cs->computeForces(bconstraints, uconstraints, TmV, appliedImpulse);
    usedCS = 1;
    if (!temp) {
      logError("mechanism::computeAcclerationFromTorque");
      logPrintf("  constraintSolver::computeForces() failed.\n");
      logPrintf("  ignoring uconstraints.\n");
      retval = 0;
    }
  }

  if (dynamicVerboseLevel >= SO_DEBUG) {
    if (!useFeatherstone) {
      if (Ts) {
        PRINT_VECTOR(*Ts);
        PRINT_VECTOR(*Vs);
        VPRINT_MATRIX(*Ms, 3);
      }
      PRINT_VECTOR(TmV);
    }
    LPRINT_VECTOR(*systemAcc);
    if (systemAcc != &acc) {
      LPRINT_VECTOR(acc);
    }
  }

  // copy base stateDot
  copyStateDot(state, stateDot, appliedImpulse);
  start = 2 * stateSize;

  for (i = 0; i < numChildren(); i++) {
    getChild(i)->copyStateDot(state + start, stateDot + start, appliedImpulse);
    start += 2 * getChild(i)->stateSize;
  }

#if DYNO_USE_CHECKS
  if (start != 2 * systemStateSize) {
    logError("mechanism::computeAccelerationFromTorque");
    logPrintf("  found bad start: %d, should be 2*%d = %d\n", start, stateSize,
              2 * stateSize);
  }
#endif
  dynamicsCount++;

  return retval;
}

int mechanism::setAccelerationFromCommand(double *stateDot) {
  int i, start = 0;
  int retval;

  if (!systemAcc) allocateMatrices();

#if DYNO_USE_CHECKS
  if (parent) {
    logError("mechanism::setAccelerationFromCommand");
    logPrintf("  this mech is not a parent mech.  parent = %p\n", parent);
    return 0;
  }
#endif

  if (numChildren() > 0) {
    // compose systemAcc

    systemAcc->setSlice(acc, 0);
    start = numDOFs;

    for (i = 0; i < numChildren(); i++) {
      mechanism *child = getChild(i);
      systemAcc->setSlice(child->acc, start);
      start += child->numDOFs;
    }
  }

  if (findNaNs(*systemAcc)) {
    logWarning("mechanism::setAccelerationFromTorque");
    logPrintf("  fixing NaNs in acceleration command\n");
    fixNaNs(*systemAcc);
  }
  // copy base stateDot
  retval = copyStateDot(NULL, stateDot, 0);
  start = 2 * stateSize;

  for (i = 0; i < numChildren(); i++) {
    retval &= getChild(i)->copyStateDot(NULL, stateDot + start, 0);
    start += 2 * getChild(i)->stateSize;
  }

#if DYNO_USE_CHECKS
  if (start != 2 * stateSize) {
    logError("mechanism::setAccelerationFromCommand");
    logPrintf("  found bad start: %d, should be 2*%d = %d\n", start, stateSize,
              2 * stateSize);
  }
#endif

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::getDynamicEquations(matrix Mm, vector *Vm)
//
//////////////////////////////////////////////////////////////////////

int mechanism::getDynamicEquations(matrix *Mm, vector *Vm) {
  if (dynamicsDirty || dynamicsFlagsDirty) {
    if (!evaluateEquations()) {
      logError("mechanism::getDynamicEquations");
      logPrintf("  evaluateEquations() failed\n");
      return 0;
    }
  }
  if (Mm) *Mm = M;
  if (Vm) *Vm = V;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::setDynamicValues(void)
//
//////////////////////////////////////////////////////////////////////

int mechanism::setDynamicValues(void) {
  int i, j;

  if (!parent) constraintsActive = 0;

  if (root) {
    root->setDynamicValues();
  }

  for (i = 0; i < numChildren(); i++) {
    getChild(i)->setDynamicValues();
  }

  for (i = 0; i < isize(*bconstraints); i++) {
    constraint *c = getBConstraint(i);
    c->setDynamicValues();
    if (c->active) {
      constraintsActive = 1;
      if (c->otherMechs) {
        for (j = 0; j < isize(*c->otherMechs); j++) {
          (*c->otherMechs)[j]->constraintsActive = 1;
        }
      }
    }
  }

  for (i = 0; i < isize(*uconstraints); i++) {
    constraint *c = getUConstraint(i);
    c->setDynamicValues();
    if (c->active) {
      constraintsActive = 1;
      if (c->otherMechs) {
        for (j = 0; j < isize(*c->otherMechs); j++) {
          (*c->otherMechs)[j]->constraintsActive = 1;
        }
      }
    }
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::setDirtyFlags(void)
//
//////////////////////////////////////////////////////////////////////

int mechanism::setDirtyFlags(void) {
  int i;

  if (baseType != FIXED_BASE) {
    if (xDotDot) xDotDot->setDirtyFlag();
    if (omegaDot) omegaDot->setDirtyFlag();
    if (root && root->FS) {
      root->FS->setDirtyFlag();
      root->NS->setDirtyFlag();
    }
  }

  for (i = 0; i < numJoints(); i++) {
    getJoint(i)->setDirtyFlags();
  }

  for (i = 0; i < isize(*bconstraints); i++) {
    getBConstraint(i)->setDirtyFlags();
  }
  for (i = 0; i < isize(*uconstraints); i++) {
    getUConstraint(i)->setDirtyFlags();
  }

  for (i = 0; i < numChildren(); i++) {
    getChild(i)->setDirtyFlags();
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::updateFlags(void)
//
//////////////////////////////////////////////////////////////////////

int mechanism::updateFlags(void) {
  int i;

  if (baseType != FIXED_BASE) {
    if (xDotDot) xDotDot->updateFlags();
    if (omegaDot) omegaDot->updateFlags();
    if (root && root->FS) {
      root->FS->updateFlags();
      root->NS->updateFlags();
    }
  }

  for (i = 0; i < numJoints(); i++) {
    getJoint(i)->updateFlags();
  }

  for (i = 0; i < isize(*bconstraints); i++) {
    getBConstraint(i)->updateFlags();
  }
  for (i = 0; i < isize(*uconstraints); i++) {
    getUConstraint(i)->updateFlags();
  }

  for (i = 0; i < numChildren(); i++) {
    getChild(i)->updateFlags();
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::resizeEquations(int newSize)
//
//////////////////////////////////////////////////////////////////////

int mechanism::resizeEquations(int newSize) {
  int i;
#if 0
  logPrintf("\n\n---resizeEquations---\n");
  printDynamicsFlags();
#endif
  if (baseType != FIXED_BASE) {
    if (xDotDot) xDotDot->resize(newSize + 1);
    if (omegaDot) omegaDot->resize(newSize + 1);
    if (root && root->FS) {
      root->FS->resize(newSize + 1);
      root->NS->resize(newSize + 1);
    }
  }

  for (i = 0; i < numJoints(); i++) {
    getJoint(i)->resizeEquations(newSize);
  }

  for (i = 0; i < numLinks(); i++) {
    getLink(i)->resizeEquations(newSize);
  }

  for (i = 0; i < isize(*bconstraints); i++) {
    getBConstraint(i)->resize(newSize);
  }
  for (i = 0; i < isize(*uconstraints); i++) {
    getUConstraint(i)->resize(newSize);
  }

  for (i = 0; i < numChildren(); i++) {
    getChild(i)->resizeEquations(newSize);
  }
#if 0
  printDynamicsFlags();
#endif
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// mechanism *mechanism::split(joint *jt, baseMotionType newBaseMotion)
//
//////////////////////////////////////////////////////////////////////
mechanism *mechanism::split(joint *jt, baseMotionType newBaseMotion) {
  // FINISH
  if (!ds->countDOFs()) {
    logError("mechanism::split");
    logPrintf("  countDOFs failed\n");
    return 0;
  }

  return NULL;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::joinMechanisms(mechanism *otherMech, joint *newJoint)
//
//////////////////////////////////////////////////////////////////////
int mechanism::joinMechanisms(mechanism *otherMech, joint *newJoint) {
  // FINISH
  if (!ds->countDOFs()) {
    logError("mechanism::jointMechanisms");
    logPrintf("  countDOFs failed\n");
    return 0;
  }

  return 0;
}

////////////////////////////////////////////////////////////////////////
//
// int mechanism::addChild(mechanism *child)
//
////////////////////////////////////////////////////////////////////////
int mechanism::addChild(mechanism *child) {
  children->push_back(child);
  dynamicsDirty = -1;
  return 1;
}

////////////////////////////////////////////////////////////////////////
//
// int mechanism::removeChild(mechanism *child)
//
////////////////////////////////////////////////////////////////////////
int mechanism::removeChild(mechanism *child) {
  removeValue(*children, child);
  dynamicsDirty = -1;
  return 1;
}

////////////////////////////////////////////////////////////////////////
//
// int mechanism::removeChild(mechanism *child)
//
////////////////////////////////////////////////////////////////////////
int mechanism::clearChildren(void) {
  children->clear();
  dynamicsDirty = -1;
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::reparentSystem(mechanism *newParent)
//
//////////////////////////////////////////////////////////////////////
int mechanism::reparentSystem(mechanism *newParent) {
  int i;

#if DYNO_USE_CHECKS
  if (parent && numChildren() > 0) {
    logError("mechanism::reparentSystem");
    logPrintf("  error detected: parent = %p, numChildren = %d\n", parent,
              numChildren());
    return 0;
  }
  if (parent == this) {
    logError("mechanism::reparentSystem");
    logPrintf("  error detected: parent = this (%p)\n", this);
    return 0;
  }
#endif

  if (parent == newParent) {
    logError("mechanism::reparentSystem");
    logPrintf("  parent of mechanism %p is already %p\n", this, newParent);
  }

  if (parent) return parent->reparentSystem(newParent);

  dynamicsDirty = -1;

  // at this point, we are at the parent for the entire system.
  // first, switch children over to new parent
  for (i = 0; i < numChildren(); i++) {
#if DYNO_USE_CHECKS
    if (getChild(i)->parent != this) {
      logError("mechanism::reparentSystem");
      logPrintf("  error detected: child's parent is not correct\n");
      logPrintf("  child = %p this = %p child->parent = %p\n", getChild(i),
                this, getChild(i)->parent);
      return 0;
    }
    if (getChild(i) == newParent) {
      logError("mechanism::reparentSystem");
      logPrintf("  error detected: child is new parent\n");
      logPrintf("  child = %p this = %p child->parent = %p newParent = %p\n",
                getChild(i), this, getChild(i)->parent, newParent);
      return 0;
    }
#endif
    getChild(i)->parent = newParent;
  }
  mergeUnique(*newParent->children, *children);
  newParent->addChild(this);

  // find all the constraints we need to move
  std::vector<constraint *> constraintsToMove(*bconstraints);
  mergeUnique(constraintsToMove, *uconstraints);

  // now remove constraints from this system
  for (i = 0; i < isize(constraintsToMove); i++) {
    constraint *c = constraintsToMove[i];
    if (!removeConstraintFromSystem(c)) {
      logError("mechanism::reparentSystem");
      logPrintf("  failed to remove constraint %p (%s) from system\n", c,
                c->className());
      return 0;
    }
  }

  // reparent this mechanism
#if DYNO_USE_CHECKS
  if (newParent == this) {
    logError("mechanism::reparentSystem");
    logPrintf("  setting parent to self for mech %p!\n", this);
  }
#endif
  parent = newParent;

  // finally, add the constraints to the new system
  for (i = 0; i < isize(constraintsToMove); i++) {
    constraint *c = constraintsToMove[i];
    if (!parent->addConstraintToSystem(c, 1)) {
      logError("mechanism::reparentSystem");
      logPrintf("  failed to add constraint %p (%s) to mechanism %p\n", c,
                c->className(), parent);
      return 0;
    }
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::addConstraintForces(int evaluate, int subtract)
//
//////////////////////////////////////////////////////////////////////
int mechanism::addConstraintForces(int evaluate, int subtract) {
  int retval = 1;
  int i;
  int appliedConstraint = 0;

  if (constraintVerboseLevel >= SO_DEBUG) {
    logPrintf("\n******************************\n");
    logPrintf("--addConstraintForces--\n");
    logPrintf("  evaluate = %d  subtract = %d\n", evaluate, subtract);
    logPrintf("  verboseLevel = %d\n", verboseLevel);
    logPrintf("\n******************************\n");
  }

  for (i = 0; i < isize(*myConstraints); i++) {
    constraint *c = getMyConstraint(i);
    if (c->active) {
      int temp = c->applyToMech(this, subtract);
      if (!temp)
        retval = 0;
      else if (temp > 0)
        appliedConstraint = 1;
    }
  }

  if (evaluate && appliedConstraint) {
    if (verboseLevel < SO_DEBUG)
      retval &= evaluateEquations(1, 0);
    else {
      vector TmV1 = M * (*systemAcc);
      retval &= evaluateEquations(1, 0);
      vector TmV2(T.size());
      TmV2 = T - V;
      double error = abs(TmV2 - TmV1);
      PRINT_VECTOR(TmV2);
      PRINT_VECTOR(TmV1);
      logPrintf("error: %.6f\n", error);
    }
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// getting & setting state vectors
//
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// int mechanism::getState(double *state, double *stateDot)
//
//////////////////////////////////////////////////////////////////////
int mechanism::getState(double *state, double *stateDot) {
  int i;
  int start = 0;

  switch (baseType) {
    case PLANAR_BASE:
      start = 3;

      state[0] = root->x(0);
      state[1] = root->x(1);
      root->x(2) = 0;

      root->Q.i = root->Q.j = 0;
      root->Q.normalize();
      state[2] = 2 * atan2(root->Q.k, root->Q.r);

      if (stateDot) {
        stateDot[0] = root->v(0);
        stateDot[1] = root->v(1);
        root->v(2) = 0;
        root->omega(0) = 0;
        root->omega(1) = 0;
        stateDot[2] = root->omega(2);
      }
      break;

    case FREE_BASE:
      start = 7;

      state[0] = root->x(0);
      state[1] = root->x(1);
      state[2] = root->x(2);
      state[3] = root->Q.r;
      state[4] = root->Q.i;
      state[5] = root->Q.j;
      state[6] = root->Q.k;

      if (stateDot) {
        stateDot[0] = root->v(0);
        stateDot[1] = root->v(1);
        stateDot[2] = root->v(2);

        // need to convert omega into L (momentum) into by premultiplying
        // omega by the world-space inertial tensor:
        // L = I*omega
        triple L = root->I * root->omega;

        stateDot[3] = L(0);
        stateDot[4] = L(1);
        stateDot[5] = L(2);
        stateDot[6] = 0;
      }
  }

  for (i = 0; i < numJoints(); i++) {
    joint *jt = getJoint(i);
    bcopy(jt->pos.elem(), state + start, jt->dim() * sizeof(double));
    if (stateDot) {
      bcopy(jt->vel.elem(), stateDot + start, jt->dim() * sizeof(double));
    }
    start += jt->dim();
  }

  return 1;
}
//////////////////////////////////////////////////////////////////////
//
// int mechanism::setState(const double *state, const double *stateDot)
//
//////////////////////////////////////////////////////////////////////
int mechanism::setState(const double *state, const double *stateDot) {
  int i;
  int start = 0;

  switch (baseType) {
    case PLANAR_BASE:
      start = 3;

      root->x(0) = state[0];
      root->x(1) = state[1];
      root->x(2) = 0;
      root->Q = quaternion(cos(state[2] / 2), 0, 0, sin(state[2] / 2));

      if (stateDot) {
        root->v(0) = stateDot[0];
        root->v(1) = stateDot[1];
        root->v(2) = 0;
        root->omega(0) = 0;
        root->omega(1) = 0;
        root->omega(2) = stateDot[2];
      }
      break;

    case FREE_BASE:
      start = 7;

      root->x(0) = state[0];
      root->x(1) = state[1];
      root->x(2) = state[2];
      root->Q.r = state[3];
      root->Q.i = state[4];
      root->Q.j = state[5];
      root->Q.k = state[6];
      root->Q.normalize();

      if (stateDot) {
        root->v(0) = stateDot[0];
        root->v(1) = stateDot[1];
        root->v(2) = stateDot[2];

        // need to convert L (momentum) into omega by multiplying
        // by the inverse of the world-space inertial tensor:
        // omega = inverse(I)*L
        root->r = matrix(root->Q);
        computeWorldspaceInertia(root->r, root->Iinv, root->IbodyInv);
        triple L(stateDot[3], stateDot[4], stateDot[5]);

        root->omega = root->Iinv * L;
        if (verboseLevel >= SO_ULTRASPEW) {
          logPrintf("mechanism::setState");
          PRINT_TRIPLE(root->x);
          PRINT_TRIPLE(root->v);
          PRINT_QUATERNION(root->Q);
          PRINT_TRIPLE(root->omega);
          PRINT_TRIPLE(L);
        }
        if (verboseLevel > SO_ULTRASPEW) {
          PRINT_MATRIX(root->r);
          PRINT_MATRIX(root->Iinv);
          PRINT_MATRIX(root->IbodyInv);
        }
      }
  }
  for (i = 0; i < numJoints(); i++) {
    joint *jt = getJoint(i);
    bcopy(state + start, jt->pos.elem(), jt->dim() * sizeof(double));
    if (stateDot) {
      bcopy(stateDot + start, jt->vel.elem(), jt->dim() * sizeof(double));
    }
    start += jt->dim();
  }

  setPoseFromJoints();

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::getState(vector &state)
//
//////////////////////////////////////////////////////////////////////
int mechanism::getState(vector &state) {
  if (state.size() != stateSize * 2) state.resize(stateSize * 2);
  return getState(&state(0), &state(stateSize));
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::setState(vector &state)
//
//////////////////////////////////////////////////////////////////////
int mechanism::setState(const vector &state) {
  if (state.size() != stateSize * 2) {
    logError("mechanism::setState");
    logPrintf("  The supplied state vector has the wrong size.\n");
    logPrintf("  (size = %d; should be %d\n", state.size(), stateSize * 2);
    return 0;
  }
  return setState(&state(0), &state(stateSize));
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::updateMechFromSystemVel(void)
//
//////////////////////////////////////////////////////////////////////
int mechanism::updateMechFromSystemVel(void) {
  int i;
  int retval = 1;
  int start = 0;

  if (!systemVel) {
    logWarning("mechanism::updateMechFromSystemVel");
    logPrintf("  systemVel is NULL; allocating\n");
    if (!allocateMatrices()) {
      logError("updateMechFromSystemVel");
      logPrintf("  allocateMatrices() failed\n");
      return 0;
    }
  }

  if (!dynamicsDirty) dynamicsDirty = 1;

  switch (baseType) {
    case PLANAR_BASE:
      start = 3;

      root->v(0) = systemVel->elem(offset);
      root->v(1) = systemVel->elem(offset + 1);
      root->omega(2) = systemVel->elem(offset + 2);
      break;

    case FREE_BASE:
      start = 6;
      for (i = 0; i < 3; i++) {
        root->v(i) = systemVel->elem(offset + i);
        root->omega(i) = systemVel->elem(offset + i + 3);
      }
      break;
  }

  systemVel->getSlice(offset, vel);

  for (i = 0; i < numJoints(); i++) {
    joint *jt = getJoint(i);
    bcopy(&systemVel->elem(offset + start), jt->vel.elem(),
          jt->dim() * sizeof(double));
    start += jt->dim();
  }

  for (i = 0; i < numChildren(); i++) {
    retval &= getChild(i)->updateMechFromSystemVel();
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::updateSystemVelFromMech(void)
//
//////////////////////////////////////////////////////////////////////
int mechanism::updateSystemVelFromMech(void) {
  int i;
  int retval = 1;
  int start = 0;

  // The vectors are too small if a constraint has just connected mechanisms.
  if (!systemVel || systemVel->size() < offset + numDOFs) {
    mechanism *top = this;
    while (top->parent) top = top->parent;
    if (!top->allocateMatrices()) {  // also calls this method
      logError("updateSystemVelFromMech");
      logPrintf("  allocateMatrices() failed\n");
      return 0;
    }
    return 1;
  }

  switch (baseType) {
    case PLANAR_BASE:
      start = 3;

      systemVel->elem(offset) = root->v(0);
      systemVel->elem(offset + 1) = root->v(1);
      systemVel->elem(offset + 2) = root->omega(2);
      break;

    case FREE_BASE:
      start = 6;
      for (i = 0; i < 3; i++) {
        systemVel->elem(offset + i) = root->v(i);
        systemVel->elem(offset + i + 3) = root->omega(i);
      }
      break;
  }

  for (i = 0; i < numJoints(); i++) {
    joint *jt = getJoint(i);
    bcopy(jt->vel.elem(), &systemVel->elem(offset + start),
          jt->dim() * sizeof(double));
    start += jt->dim();
  }

  for (i = 0; i < numChildren(); i++) {
    retval &= getChild(i)->updateSystemVelFromMech();
  }

  systemVel->getSlice(offset, vel);

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::copyStateDot(double *state, double *stateDot,
//                             int appliedImpulse)
//
//   copies the mechanism's vel & acc (but not children's) into
//   stateDot.  If appliedImpulse is 1, then the velocity entries
//   in state are also updated.
//
//   note: state is (pos, vel), stateDot is (vel, acc)
//
//////////////////////////////////////////////////////////////////////
int mechanism::copyStateDot(double *state, double *stateDot,
                            int appliedImpulse) {
  int i;
  int start = 0;
  int velStart = 0;
  triple L, Ldot, rootOmegaDot;
  mechanism *p = parent ? parent : this;

#if DYNO_USE_CHECKS
  if (appliedImpulse && !state) {
    logError("mechanism::copyStateDot");
    logPrintf("  appliedImpulse = %d, but state is NULL\n", appliedImpulse,
              state);
    return 0;
  }
#endif

  switch (baseType) {
    case PLANAR_BASE:
      if (appliedImpulse) {
        // need to copy velocity into state
        state[stateSize] = root->v(0);
        state[stateSize + 1] = root->v(1);
        state[stateSize + 2] = root->omega(2);
      }
      stateDot[0] = root->v(0);
      stateDot[1] = root->v(1);
      stateDot[2] = root->omega(2);
      for (i = 0; i < 3; i++) {
        stateDot[i + stateSize] = (*systemAcc)(offset + i);
      }

      start = 3;
      velStart = 3;
      break;

    case FREE_BASE:
      if (!tryFeatherstone) {
        rootOmegaDot = root->omegaDotS->collapse(*systemAcc);
      } else {
        rootOmegaDot(0) = (*systemAcc)(offset + 3);
        rootOmegaDot(1) = (*systemAcc)(offset + 4);
        rootOmegaDot(2) = (*systemAcc)(offset + 5);
      }
      Ldot = root->I * rootOmegaDot + root->omegaIomega;
      L = root->I * root->omega;
      if (appliedImpulse) {
        // need to copy velocity into state, since the solver will
        // be using it and needs to know the velocity after the impulse
        for (i = 0; i < 3; i++) {
          state[stateSize + i] = root->v(i);
          state[stateSize + i + 3] = L(i);
        }
        state[stateSize + 6] = 0;
      }

      quaternion qdot = 0.5 * quaternion(0, root->omega) * root->Q;
      // copy xdot, xdotdot, Ldot into stateDot
      for (i = 0; i < 3; i++) {
        stateDot[i] = root->v(i);
        stateDot[i + stateSize] = (*systemAcc)(offset + i);
        stateDot[i + stateSize + 3] = Ldot(i);
      }
      stateDot[stateSize + 6] = 0;

      // copy qdot
      stateDot[3] = qdot.r;
      stateDot[4] = qdot.i;
      stateDot[5] = qdot.j;
      stateDot[6] = qdot.k;

      start = 7;
      velStart = 6;  // only 6 numbers for velocity; 7 for position
  }

  // copy velocity and acceleration from system
  if (parent) {
    bcopy(&systemAcc->elem(offset + velStart), stateDot + stateSize + start,
          (numDOFs - velStart) * sizeof(double));
    bcopy(&parent->systemVel->elem(offset + velStart), stateDot + start,
          (numDOFs - velStart) * sizeof(double));
  } else {
    // FIXME - is this needed?
    bcopy(&systemAcc->elem(offset + velStart), stateDot + stateSize + start,
          (numDOFs - velStart) * sizeof(double));
    bcopy(&systemVel->elem(offset + velStart), stateDot + start,
          (numDOFs - velStart) * sizeof(double));
  }

  if (appliedImpulse) {
    // copy velocity from stateDot into state
    bcopy(stateDot + start, state + stateSize + start,
          (numDOFs - velStart) * sizeof(double));
  }

  if (dynamicVerboseLevel >= SO_ULTRASPEW) {
    if (parent) {
      PRINT_VECTOR(*parent->systemVel);
    } else {
      PRINT_VECTOR(*systemVel);
    }
    PRINT_VECTOR(*systemAcc);
    logPrintf("mechanism::copyStateDot: mech offset = %d\n", offset);
    logPrintf("  baseType = %d  start = %d  velStart = %d\n", baseType, start,
              velStart);
    logPrintf("  copied acc from acc(%d) to stateDot(%d), size %d\n",
              offset + velStart, stateSize + start, numDOFs - velStart);
    logPrintf("  copied vel from systemVel(%d) to stateDot(%d), size %d\n",
              offset + velStart, start, numDOFs - velStart);
    if (appliedImpulse) {
      logPrintf("  copied velocity from stateDot(%d) to state(%d), size %d\n",
                start, stateSize + start, numDOFs - velStart);
    }
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// miscellaneous functions
//
//////////////////////////////////////////////////////////////////////

//////////////////////////////////////////////////////////////////////
//
// int mechanism::checkViolations(void)
//
//////////////////////////////////////////////////////////////////////

int mechanism::checkViolations(void) {
  int i;
  int retval = 1;
  int temp;

  if (parent) {
    logError("mechanism::checkViolations");
    logPrintf("  this method should only be called for parent mechs\n");
    logPrintf("     (this->parent = %p)\n", parent);

    return 0;
  }

  for (i = 0; i < numBConstraints(); i++) {
    bconstraint *bc = getBConstraint(i);
    if (!bc->active) continue;
    temp = bc->violated();
    if (temp < retval) retval = temp;
    if (retval < 0) {
      // logPrintf("%s violated\n", bc->className());
      return -1;
    }
  }

  for (i = 0; i < numUConstraints(); i++) {
    constraint *c = getUConstraint(i);
    temp = c->violated();
    if (temp < retval) retval = temp;
    if (retval < 0) {
      // logPrintf("%s violated\n", c->className());
      return -1;
    }
  }

  if (checkSignChanges()) return -1;

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::saveConstraintForces(void)
//
//////////////////////////////////////////////////////////////////////
int mechanism::saveConstraintForces(void) {
  int i;

#if DYNO_USE_CHECKS
  if (parent) {
    logError("mechanism::saveConstraintForces");
    logPrintf("  this should only be called for parent mechs.\n");
    logPrintf("  this = %p  parent = %p\n", this, parent);
    return 0;
  }
#endif
  return 1;
#if 0
  if (cs) {
    for (i = 0; i < numBConstraints(); i++) {
      if (getBConstraint(i)->active) getBConstraint(i)->saveState(cs->f);
    }
    
    for (i = 0; i < numUConstraints(); i++) {
      if (getBConstraint(i)->active) getUConstraint(i)->saveState(cs->f);
    }
  }
#endif

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// void mechanism::printDynamics(int printValue)
//
//////////////////////////////////////////////////////////////////////
void mechanism::printDynamics(int printValue) const {
  int i;
  logPrintf("mechanism %p: offset = %d\n", this, offset);
  logPrintf("  numDOFs: %d  stateSize: %d\n", numDOFs, stateSize);
  logPrintf("  systemDOFs: %d  systemStateSize: %d\n", systemDOFs,
            systemStateSize);
  logPrintf("  parent: %p\n", parent);

  if (!root) {
    logPrintf("mechanism %p: root is NULL\n", this);
    return;
  }

  if (!xDotDot) {
    logPrintf("---equations not yet allocated---\n");
    return;
  }

  root->printDynamics(printValue);
}

//////////////////////////////////////////////////////////////////////
//
// void mechanism::printDynamicsFlags(void)
//
//////////////////////////////////////////////////////////////////////
void mechanism::printDynamicsFlags(void) { root->printDynamicsFlags(); }

//////////////////////////////////////////////////////////////////////
//
// void mechanism::printDynamicsDirty(void)
//
//////////////////////////////////////////////////////////////////////
void mechanism::printDynamicsDirty(void) {
  // FINISH
}

int mechanism::computeBaseJacobian(const triple &worldPt, matrix &J,
                                   int rowOffset, int columnOffset) {
  if (baseType == FIXED_BASE) return 1;

  triple vec = worldPt - root->x;
  triple axis(0, 0, 1);

  switch (baseType) {
    case PLANAR_BASE:
      putColumnIntoJacobian(J, rowOffset, columnOffset, triple(1, 0, 0), 0);
      putColumnIntoJacobian(J, rowOffset, columnOffset + 1, triple(0, 1, 0), 0);

      putColumnIntoJacobian(J, rowOffset, columnOffset + 2, vec ^ axis,
                            triple(0, 0, 1));

      return 1;

    case FREE_BASE:
      putColumnIntoJacobian(J, rowOffset, columnOffset, triple(1, 0, 0), 0);
      putColumnIntoJacobian(J, rowOffset, columnOffset + 1, triple(0, 1, 0), 0);
      putColumnIntoJacobian(J, rowOffset, columnOffset + 2, triple(0, 0, 1), 0);

      axis(0) = 1;
      axis(2) = 0;
      putColumnIntoJacobian(J, rowOffset, columnOffset + 3, vec ^ axis, axis);

      axis(0) = 0;
      axis(1) = 1;
      putColumnIntoJacobian(J, rowOffset, columnOffset + 4, vec ^ axis, axis);

      axis(1) = 0;
      axis(2) = 1;
      putColumnIntoJacobian(J, rowOffset, columnOffset + 5, vec ^ axis, axis);

      return 1;
  }

  logError("mechanism::computBaseJacobian");
  logPrintf("  don't know what to do with base type %d\n", baseType);

  return 0;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::checkSignChanges(void)
//
//////////////////////////////////////////////////////////////////////
int mechanism::checkSignChanges(void) {
  int i;

  for (i = 0; i < numJoints(); i++) {
    if (getJoint(i)->hasSignChanges()) return 1;
  }

  return 0;
}

//////////////////////////////////////////////////////////////////////
//
// void mechanism::saveSignState(void)
//
//////////////////////////////////////////////////////////////////////
void mechanism::saveSignState(void) {
  int i;

  for (i = 0; i < numJoints(); i++) {
    if (getJoint(i)->checkSignChanges) getJoint(i)->saveSignState();
  }
}

int mechanism::computeConnectionForces(int AddConstraintForces,
                                       int evaluateDynamics) {
  int i;
  int retval = 1;

  if (AddConstraintForces) {
    if (!addConstraintForces(evaluateDynamics)) {
      logError("mechanism::computeConnectionForces");
      logPrintf("  addConstraintForces() failed\n");
      return 0;
    }
  }

  for (i = 0; i < numJoints(); i++) {
    joint *jt = getJoint(i);
    if (jt->type != joint::PRISMATIC && jt->type != joint::PLANAR)
      jt->f->setDirtyFlag();
    if (jt->type != joint::REVOLUTE && jt->type != joint::PLANAR)
      jt->n->setDirtyFlag();
    if (jt->f->dirty) jt->f->eval();
    if (jt->n->dirty) jt->n->eval();
    jt->fc = jt->f->collapse(*systemAcc);
    jt->nc = jt->n->collapse(*systemAcc);
#if 0	
    logPrintf("\n\njoint %d:\n", jt->idx);
    jt->l1->FS->printCollapsed(*systemAcc);
    jt->f->printCollapsed(*systemAcc);
    jt->f->print(0);
    logPrintf("l1->parentJoint: %p  jt: %p\n", jt->l1->parentJoint, jt);
    jt->l1->FS->print(0);
    jt->l1->FS->setDirtyFlag();
    jt->l1->vcDotS->printCollapsed(*systemAcc);
#endif
  }

  for (i = 0; i < numLinks(); i++) {
    retval &= getLink(i)->computeConnectionForces();
  }

  if (!retval) {
    logError("mechanism::computeConnectionForces");
    logPrintf("  link::computeConnectionForces() failed (see above)\n");
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
// Featherstone dynamics stuff
//////////////////////////////////////////////////////////////////////

static matrix tempResult(6, 6);
static matrix tempIsa(6, 6);
static vector Is(6);
static vector tempV(6);
static vector tempV2(6);
static matrix Tparent(6, 6);
static matrix D(6, 6);
static matrix U(6, 6);
static matrix K(6, 6);
static matrix H(6, 6);

#define CHECK_OPERATORS 1

// assumes X is 6x6 and is the identity, except for lower left 3x3 block
static void makeTransform(matrix &X, const triple &r) {
  X(3, 1) = r(2);
  X(3, 2) = -r(1);
  X(4, 0) = -r(2);
  X(4, 2) = r(0);
  X(5, 0) = r(1);
  X(5, 1) = -r(0);
}

void checkMatrix(const matrix &result, const char *funcName, const char *name) {
  if (result.nrows() != 6 || result.ncols() != 6) {
    logError(funcName);
    logPrintf("  %s is size %d x %d\n", name, result.nrows(), result.ncols());
  }
}

void checkVector(const vector &result, const char *funcName, const char *name) {
  if (result.size() != 6) {
    logError(funcName);
    logPrintf("  %s is size %d\n", name, result.size());
  }
}

// assumes matrices are 6x6 and vector is 6
inline void vmMult6(vector &result, const vector &v, const matrix &m) {
  int row;
  const double *colPtr = m.elem();

#if CHECK_OPERATORS
  checkVector(result, "vmMult6", "result");
  checkVector(v, "vmMult6", "v");
#endif

  for (row = 0; row < 6; row++, colPtr++) {
    result(row) = v(0) * colPtr[0] + v(1) * colPtr[6] + v(2) * colPtr[12] +
                  v(3) * colPtr[18] + v(4) * colPtr[24] + v(5) * colPtr[30];
  }
}

inline void vvMult6(double &result, const vector &v1, const vector &v2) {
#if CHECK_OPERATORS
  checkVector(v1, "vvMult6", "v1");
  checkVector(v2, "vvMult6", "v2");
#endif

  result = v1(0) * v2(0) + v1(1) * v2(1) + v1(2) * v2(2) + v1(3) * v2(3) +
           v1(4) * v2(4) + v1(5) * v2(5);
}

inline void mvMult6(vector &result, const matrix &m, const vector &v) {
  int i;
  const double *rowPtr;

#if CHECK_OPERATORS
  checkMatrix(m, "mvMult6", "m");
  checkVector(result, "mvMult6", "result");
  checkVector(v, "mvMult6", "v");
#endif

  rowPtr = m.elem();

  for (i = 0; i < 6; i++, rowPtr += 6) {
    result(i) = rowPtr[0] * v(0) + rowPtr[1] * v(1) + rowPtr[2] * v(2) +
                rowPtr[3] * v(3) + rowPtr[4] * v(4) + rowPtr[5] * v(5);
  }
}

void mmMult6(matrix &result, const matrix &m1, const matrix &m2) {
  int r, c;

#if CHECK_OPERATORS
  checkMatrix(result, "mmMult6", "result");
  checkMatrix(m1, "mmMult6", "m1");
  checkMatrix(m2, "mmMult6", "m2");
#endif

  double *ptr = result.elem();
  const double *rowPtr = m1.elem();

  for (r = 0; r < 6; r++, rowPtr += 6) {
    const double *colPtr = m2.elem();
    for (c = 0; c < 6; c++, ptr++, colPtr++) {
      *ptr = rowPtr[0] * colPtr[0] + rowPtr[1] * colPtr[6] +
             rowPtr[2] * colPtr[12] + rowPtr[3] * colPtr[18] +
             rowPtr[4] * colPtr[24] + rowPtr[5] * colPtr[30];
    }
  }
}

inline void vAccum6(vector &result, const vector &v) {
#if CHECK_OPERATORS
  checkVector(result, "vAccum6", "result");
  checkVector(v, "vAccum6", "v");
#endif

  result(0) += v(0);
  result(1) += v(1);
  result(2) += v(2);
  result(3) += v(3);
  result(4) += v(4);
  result(5) += v(5);
}

inline void vAdd6(vector &result, const vector &v1, const vector &v2) {
#if CHECK_OPERATORS
  checkVector(result, "vAdd6", "result");
  checkVector(v1, "vAdd6", "v1");
  checkVector(v2, "vAdd6", "v2");
#endif

  result(0) = v1(0) + v2(0);
  result(1) = v1(1) + v2(1);
  result(2) = v1(2) + v2(2);
  result(3) = v1(3) + v2(3);
  result(4) = v1(4) + v2(4);
  result(5) = v1(5) + v2(5);
}

inline void vMult6(vector &result, double d) {
#if CHECK_OPERATORS
  checkVector(result, "vMult6", "result");
#endif

  result(0) *= d;
  result(1) *= d;
  result(2) *= d;
  result(3) *= d;
  result(4) *= d;
  result(5) *= d;
}

inline void vMult6(vector &result, vector &v, double d) {
#if CHECK_OPERATORS
  checkVector(result, "vMult6", "result");
  checkVector(v, "vMult6", "v");
#endif

  result(0) = v(0) * d;
  result(1) = v(1) * d;
  result(2) = v(2) * d;
  result(3) = v(3) * d;
  result(4) = v(4) * d;
  result(5) = v(5) * d;
}

inline void vMultAccum6(vector &result, vector &v, double d) {
#if CHECK_OPERATORS
  checkVector(result, "vMultAccum6", "result");
  checkVector(v, "vMultAccum6", "v");
#endif

  result(0) += v(0) * d;
  result(1) += v(1) * d;
  result(2) += v(2) * d;
  result(3) += v(3) * d;
  result(4) += v(4) * d;
  result(5) += v(5) * d;
}

inline void vDiv6(vector &result, double d) {
#if CHECK_OPERATORS
  checkVector(result, "vDiv6", "result");
#endif

  result(0) /= d;
  result(1) /= d;
  result(2) /= d;
  result(3) /= d;
  result(4) /= d;
  result(5) /= d;
}

inline void mAccum6(matrix &result, const matrix &m) {
  int r;
  const double *ptr = m.elem();
  double *rPtr = result.elem();

#if CHECK_OPERATORS
  checkMatrix(result, "mAccum6", "result");
  checkMatrix(m, "mAccum6", "m");
#endif

  for (r = 0; r < 6; r++, ptr += 6, rPtr += 6) {
    rPtr[0] += ptr[0];
    rPtr[1] += ptr[1];
    rPtr[2] += ptr[2];
    rPtr[3] += ptr[3];
    rPtr[4] += ptr[4];
    rPtr[5] += ptr[5];
  }
}

inline void mDiv6(matrix &result, double d) {
  int r;
  double *p = result.elem();

#if CHECK_OPERATORS
  checkMatrix(result, "mDiv6", "result");
#endif

  for (r = 0; r < 6; r++, p += 6) {
    p[0] /= d;
    p[1] /= d;
    p[2] /= d;
    p[3] /= d;
    p[4] /= d;
    p[5] /= d;
  }
}

void outerProduct6(matrix &result, const vector &v1, const vector &v2) {
  int r;
  double *ptr = result.elem();

#if CHECK_OPERATORS
  checkMatrix(result, "outerProduct6", "result");
  checkVector(v1, "vvMult6", "v1");
  checkVector(v2, "vvMult6", "v2");
#endif

  for (r = 0; r < 6; r++, ptr += 6) {
    ptr[0] = v1(r) * v2(0);
    ptr[1] = v1(r) * v2(1);
    ptr[2] = v1(r) * v2(2);
    ptr[3] = v1(r) * v2(3);
    ptr[4] = v1(r) * v2(4);
    ptr[5] = v1(r) * v2(5);
  }
}

inline void decrementDiagonal6(matrix &result) {
#if CHECK_OPERATORS
  checkMatrix(result, "decrementDiagonal6", "result");
#endif

  result.elem()[0]--;
  result.elem()[7]--;
  result.elem()[14]--;
  result.elem()[21]--;
  result.elem()[28]--;
  result.elem()[35]--;
}

inline void incrementDiagonal6(matrix &result) {
#if CHECK_OPERATORS
  checkMatrix(result, "incrementDiagonal6", "result");
#endif

  result.elem()[0]++;
  result.elem()[7]++;
  result.elem()[14]++;
  result.elem()[21]++;
  result.elem()[28]++;
  result.elem()[35]++;
}

int mechanism::computeIandZ(link *l) {
  int i, j;
  int retval = 1;

  if (constraintsActive) {
    l->F.clear();
  }

  // first, recurse to children to compute their I and Z
  for (i = 0; i < isize(*l->children); i++) {
    retval &= computeIandZ(l->getChild(i));
  }

  // loop again, updating our I and Z and constraint stuff
  for (i = 0; i < isize(*l->children); i++) {
    link *child = l->getChild(i);
    joint *jt = child->parentJoint;

    // compute transformation matrices
    makeTransform(child->fromParent, child->x - l->x);
    makeTransform(Tparent, l->x - child->x);

    // compute partial results that will be used later
    // child->sI = jt->st * child->Isa;
    vmMult6(child->sI, jt->st, child->Isa);

    // Is = child->Isa *jt->s;
    mvMult6(Is, child->Isa, jt->s);

    // child->sIs = child->sI * jt->s;
    vvMult6(child->sIs, child->sI, jt->s);

    // a joint that can't move has s = 0, so the terms below that are divided
    // by s'*I*s must vanish
    const int movable = jt->type != joint::FIXED && !jt->isLocked(0);
    if (!movable) {
      child->sIs = 1;
    } else if (jt->inertia(0) > 0) {
      child->sIs += jt->inertia(0);
    }

    // child->Ic = child->Isa * child->csa;
    mvMult6(child->Ic, child->Isa, child->csa);

#if 0
    PRINT_VECTOR(child->Zsa);
    PRINT_MATRIX(child->Isa);
    PRINT_VECTOR(child->sI);
    PRINT_VECTOR(Is);
    logPrintf("child->sIs: %f\n", child->sIs);
    PRINT_MATRIX(child->fromParent);
    PRINT_MATRIX(Tparent);
    PRINT_VECTOR(child->Ic);
#endif

    // compute child-related term of l->Isa in tempIsa
    if (!jt->isLocked(0)) {
      // tempIsa = I*s*s'*I
      outerProduct6(tempIsa, Is, child->sI);

      // tempIsa = -(I*s*s'*I)/(s'*I*s)
      mDiv6(tempIsa, -child->sIs);

      // tempIsa = I - (I*s*s'*I)/(s'*I*s)
      mAccum6(tempIsa, child->Isa);

      mmMult6(tempResult, tempIsa, child->fromParent);
      mmMult6(tempIsa, Tparent, tempResult);
    } else {
      // jt->s is zero, second term disappears
      mmMult6(tempResult, child->Isa, child->fromParent);
      mmMult6(tempIsa, Tparent, tempResult);
    }

    // l->Isa = TParent * (I - (I*s*s'*I)/(s'*I*s)) * child->fromParent
    mAccum6(l->Isa, tempIsa);

    double dtemp;

    // child->ZIc = Z + Ic
    vAdd6(child->ZIc, child->Zsa, child->Ic);

    // compute dtemp = s' * (Z + Ic)
    vvMult6(dtemp, jt->st, child->ZIc);

    // tempV = I*s*(Q - s' * (Z + Ic))
    vMult6(tempV, Is,
           movable ? T(jt->offset - offset) - jt->friction(0) - dtemp : 0);

    // tempV = (I*s*(Q - s' * (Z + Ic))) / (s'*I*s)
    // we could roll division by sIs into vMult6 above, but accuracy would
    // be degraded.  we'll take the 5-division hit.
    vDiv6(tempV, child->sIs);

    // tempV = Z + I*c + (I*s*(Q - s' * (Z + Ic))) / (s'*I*s)
    vAccum6(tempV, child->ZIc);

    // tempV2 = Tparent * (Z + I*c + (I*s*(Q - s' * (Z + Ic))) / (s'*I*s))
    mvMult6(tempV2, Tparent, tempV);

    // add to parent->Z
    vAccum6(l->Zsa, tempV2);

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("\n------------------\nchild->idx = %d\n", child->idx);
      PRINT_VECTOR(child->ZIc);
      logPrintf("dtemp: %.3f\n", dtemp);
      logPrintf("jt->friction(0): %.3f\n", jt->friction(0));
      PRINT_VECTOR(Is);
      logPrintf("T(%d): %d\n", jt->offset - offset, T(jt->offset - offset));
      PRINT_VECTOR(jt->st);
      PRINT_VECTOR(child->Zsa);
      PRINT_VECTOR(child->Ic);
      PRINT_VECTOR(tempV);
      PRINT_MATRIX(Tparent);
      PRINT_VECTOR(tempV2);
      PRINT_VECTOR(l->Zsa);
      logPrintf("child->sIs: %.3f\n", child->sIs);
    }

    if (child->F.ncols > 0) {
      // need to propagate child constraint forces

      // tempResult = I*s*s'
      outerProduct6(tempResult, Is, jt->st);

      if (verboseLevel >= SO_DEBUG) {
        PRINT_MATRIX(child->Isa);
        PRINT_VECTOR(Is);
        PRINT_VECTOR(jt->st);
        logPrintf("I*s*s':\n");
        PRINT_MATRIX(tempResult);
      }

      // tempResult = (I*s*s') / (s'*I*s)
      mDiv6(tempResult, -child->sIs);  // changed sign

      // tempResult = 1 - (I*s*s') / (s'*I*s)
      incrementDiagonal6(tempResult);  // was decrement

      // D = toParent * [ 1 - (I*s*s') / (s'*I*s) ]
      mmMult6(D, Tparent, tempResult);

      // transform child->F and add to F
      mmultAccum(l->F, D, child->F);

      if (verboseLevel >= SO_DEBUG) {
        PRINT_MATRIX(D);
        PRINT_SMATRIX(l->F);
      }
    }
  }

  // figure out where l's constraints fit in
  if (constraintsActive) {
    for (i = 0; i < isize(l->constraints); i++) {
      constraint *c = l->getConstraint(i);
      if (!c->active) continue;
      if (c->index() < 0) {
        if (verboseLevel >= SO_DEBUG) {
          logPrintf("link %d: setting constraint %p (%s) index to %d\n", l->idx,
                    c, c->className(), cdim);
        }
        if (parent) {
          c->setIndex(parent->cdim);
          parent->cdim += c->dim();
        } else {
          c->setIndex(cdim);
          cdim += c->dim();
        }
      } else {
        if (verboseLevel >= SO_DEBUG) {
          logPrintf("link %d: processing constraint %p (%s), index %d\n",
                    l->idx, c, c->className(), c->index());
        }
      }
      matrixSlice *Jc = new matrixSlice(c->dim(), c->index());
      c->computeLinkJacobianT(l, *Jc->m);
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("constraint %d: findex = %d, dim = %d\n", i, c->index(),
                  c->dim());
        logPrintf(" 	 starting column: %d (should be %d)\n", Jc->c0,
                  c->index());
        PRINT_MATRIX(*Jc->m);
      }
      Jc->m->negate();
      if (l->F.addSlice(Jc)) delete Jc;
      if (verboseLevel >= SO_DEBUG) {
        PRINT_SMATRIX(l->F);
      }
    }
  }

  return 1;
}

int mechanism::computeAccelerationsF(link *l) {
  int i;
  int ix;
  double dtemp;

  // FIXME: don't bother with acc prop from root if fixed

  for (i = 0; i < isize(*l->children); i++) {
    link *child = l->getChild(i);
    joint *jt = child->parentJoint;
    ix = jt->offset - offset;

    if (jt->type == joint::FIXED || jt->isLocked(0)) {
      if (jt->dim() > 0) (*systemAcc)(offset + ix) = 0;
      makeTransform(child->fromParent, child->x - l->x);
      child->sa = child->fromParent * l->sa;
      vAccum6(child->sa, child->csa);
    } else {
      makeTransform(child->fromParent, child->x - l->x);

      // child->sa = child->fromParent*l->sa;
      // (we need this subexpr later, so we'll just store it where it's
      // needed)
      mvMult6(child->sa, child->fromParent, l->sa);

      vvMult6(dtemp, child->sI, child->sa);

      (*systemAcc)(offset + ix) =
          T(jt->offset - offset) - jt->friction(0) - dtemp;
      vvMult6(dtemp, jt->st, child->ZIc);
      (*systemAcc)(offset + ix) -= dtemp;
      (*systemAcc)(offset + ix) /= child->sIs;

      vAccum6(child->sa, child->csa);
      vMult6(tempV, jt->s, (*systemAcc)(offset + ix));
      vAccum6(child->sa, tempV);
      if (verboseLevel >= SO_DEBUG) {
        logPrintf("child->idx = %d\n", child->idx);
        PRINT_MATRIX(child->fromParent);
        PRINT_VECTOR(child->sa);
        logPrintf("acc(%d) = %.3f\n", offset + ix, (*systemAcc)(offset + ix));
      }
    }

    if (constraintsActive) {
      //////////////////////////////
      // compute U
      //////////////////////////////

      // tempResult = s*s'*I
      outerProduct6(tempResult, jt->s, child->sI);

      // tempResult = -s*s'*I / (s'*I*s)
      mDiv6(tempResult, -child->sIs);

      // tempResult = 1 - (s*s'*I) / (s'*I*s)
      incrementDiagonal6(tempResult);

      // U = (1 - s*s'*I / (s'*I*s))*fromParent
      mmMult6(U, tempResult, child->fromParent);

      //////////////////////////////
      // compute K
      //////////////////////////////

      if (child->F.ncols >= 0) {
        // K = s*s'
        outerProduct6(K, jt->s, jt->st);

        // K = -s*s' / (s'*I*s)
        mDiv6(K, -child->sIs);

        // child->H = K*child->F
        mmult(child->H, K, child->F);

        // child->H = U*this->H + K*child->F
        mmultAccum(child->H, U, l->H, 0);

        if (verboseLevel >= SO_DEBUG) {
          LPRINT_MATRIX(U);
          LPRINT_MATRIX(K);
          LPRINT_SMATRIX(child->H);
        }
      }
    }
    computeAccelerationsF(child);
  }

  return 1;
}

int mechanism::computeDynamicsF(void) {
  int i;

  Tparent = 1;
  root->fromParent = 1;

#if 0
  // FIXME - is this still needed?  it's called in evaluateEquations(),
  // so prolly not
  if (!root->setDynamicValues(1)) {
    logError("mechanism::computeDynamicsF");
    logPrintf("  link::setDynamicValues failed\n");
    return 0;
  }
#endif

  cdim = 0;
  if (!parent) {
    for (i = 0; i < isize(*bconstraints); i++) {
      getBConstraint(i)->findex = -1;
    }
    for (i = 0; i < isize(*uconstraints); i++) {
      getUConstraint(i)->findex = -1;
    }
  }

  if (!root->computeDynamicsF()) {
    logError("mechanism::computeDynamicsF");
    logPrintf("  link::computeDynamicsF failed\n");
    return 0;
  }

  if (!computeIandZ(root)) {
    logError("mechanism::computeDynamicsF");
    logPrintf("  computeIandZ failed\n");
    return 0;
  }

  if (baseType == FIXED_BASE) {
    root->sa = 0;
  } else if (baseType == FREE_BASE) {
    if (!inverse(tempResult, root->Isa)) {
      logError("mechanism::computeDynamicsF");
      logPrintf("  inverse() failed\n");
      PRINT_MATRIX(root->Isa);
      return 0;
    }
    root->sa = tempResult * root->Zsa;
    root->sa.negate();
    if (verboseLevel >= SO_DEBUG) {
      PRINT_MATRIX(root->Isa);
      PRINT_MATRIX(tempResult);
      PRINT_VECTOR(root->Zsa);
      PRINT_VECTOR(root->sa);
    }
    (*systemAcc)(offset + 0) = root->sa(3);
    (*systemAcc)(offset + 1) = root->sa(4);
    (*systemAcc)(offset + 2) = root->sa(5);
    (*systemAcc)(offset + 3) = root->sa(0);
    (*systemAcc)(offset + 4) = root->sa(1);
    (*systemAcc)(offset + 5) = root->sa(2);

    if (constraintsActive) {
      tempResult.negate();
      mmult(root->H, tempResult, root->F);
      if (verboseLevel >= SO_DEBUG) {
        LPRINT_SMATRIX(root->H);
        LPRINT_SMATRIX(root->F);
      }
    }
  }

  if (!computeAccelerationsF(root)) {
    logError("mechanism::computeDynamicsF");
    logPrintf("  computeAccelerationsF failed\n");
    return 0;
  }

  int retval = 1;
  for (i = 0; i < numChildren(); i++) {
    retval &= getChild(i)->computeDynamicsF();
  }

  return retval;
}

int mechanism::updateFeatherstone(const vector &f, link *l,
                                  const vector *parentDa) {
  double dq = 0;
  double dtemp = 0;
  vector da(6);
  int i;

  if (!l) {
    l = root;
  }

  if (verboseLevel >= SO_DEBUG) {
    logPrintf("updateFeatherstone: link %d\n", l->idx);
  }

  if (l->parent) {
    joint *jt = l->parentJoint;

    if (l->F.ncols > 0) {
      // vtemp = l->F * f
      mvMult(tempV, l->F, f);

      // dq = s'*l->F*f
      vvMult6(dq, jt->st, tempV);
    } else
      dq = 0;

    // da = fromParent*parentDa
    mvMult6(da, l->fromParent, *parentDa);

    // tempV = I*fromParent*parentDa
    mvMult6(tempV, l->Isa, da);

    // dtemp = s'*I*fromParent*parentDa
    vvMult6(dtemp, jt->st, tempV);

    // dq = -(s'*I*fromParent*parentDa + s'*F*f)/l->sIs
    dq = -(dq + dtemp) / l->sIs;

    if (jt->dim() > 0) (*systemAcc)(jt->offset) += dq;

    // da = fromParent*parentDa + s*dq
    vMultAccum6(da, jt->s, dq);

    if (verboseLevel >= SO_DEBUG) {
      logPrintf("dq: %.3f\n", dq);
      logPrintf("acc(%d): %.3f\n", jt->offset, (*systemAcc)(jt->offset));
      PRINT_VECTOR(da);
    }
  } else {
    // no parent; just compute da
    if (baseType == FREE_BASE) {
      mvMult(da, l->H, f);
      if (verboseLevel >= SO_DEBUG) {
        PRINT_VECTOR(da);
      }
      (*systemAcc)(offset) += da(3);
      (*systemAcc)(offset + 1) += da(4);
      (*systemAcc)(offset + 2) += da(5);
      (*systemAcc)(offset + 3) += da(0);
      (*systemAcc)(offset + 4) += da(1);
      (*systemAcc)(offset + 5) += da(2);
    } else {
      da = 0;
    }
  }

  for (i = 0; i < l->numChildren(); i++) {
    updateFeatherstone(f, l->getChild(i), &da);
  }

  int retval = 1;

  if (l == root) {
    for (i = 0; i < numChildren(); i++) {
      retval &= getChild(i)->updateFeatherstone(f);
    }
  }

  return retval;
}

int mechanism::applyImpulseF(const vector &imp, link *l,
                             const vector *parentDv) {
  double dq = 0;
  double dtemp = 0;
  vector dv(6);
  int i;
  int retval = 1;

  if (!l) {
    l = root;
  }

  if (verboseLevel >= SO_DEBUG) {
    if (!l) PRINT_VECTOR(imp);
    logPrintf("applyImpulseF: link %d\n", l->idx);
  }

  if (l->parent) {
    joint *jt = l->parentJoint;

    if (l->F.ncols > 0) {
      // vtemp = l->F * imp
      mvMult(tempV, l->F, imp);

      if (verboseLevel >= SO_DEBUG) {
        PRINT_VECTOR(imp);
        PRINT_SMATRIX(l->F);
        PRINT_VECTOR(tempV);
        PRINT_VECTOR(jt->st);
      }

      // dq = s'*l->F*imp
      vvMult6(dq, jt->st, tempV);
    } else
      dq = 0;

    // dv = fromParent*parentDv
    mvMult6(dv, l->fromParent, *parentDv);

    if (verboseLevel >= SO_DEBUG) {
      PRINT_VECTOR(*parentDv);
      PRINT_VECTOR(dv);
      PRINT_MATRIX(l->Isa);
    }

    // tempV = I*fromParent*parentDv
    mvMult6(tempV, l->Isa, dv);
    // dtemp = s'*I*fromParent*parentDv
    vvMult6(dtemp, jt->st, tempV);

    // dq = -(s'*I*fromParent*parentDv + s'*F*f) / (s'*I*s)
    dq = -(dq + dtemp) / l->sIs;

    if (jt->dim() > 0) (*systemVel)(jt->offset) += dq;

    // dv = fromParent*parentDa + s*dq
    vMultAccum6(dv, jt->s, dq);

    if (verboseLevel >= SO_DEBUG) {
      PRINT_VECTOR(tempV);
      logPrintf("dtemp: %.3f\n", dtemp);
      logPrintf("sIs: %.6f\n", l->sIs);
      logPrintf("dq: %.3f\n", dq);
      logPrintf("vel(%d): %.3f\n", jt->offset, (*systemVel)(jt->offset));
      PRINT_VECTOR(dv);
    }

  } else {
    // no parent; just compute dv
    if (baseType == FREE_BASE) {
      mvMult(dv, l->H, imp);
      if (verboseLevel >= SO_DEBUG) {
        PRINT_VECTOR(dv);
      }
      (*systemVel)(offset + 0) += dv(3);
      (*systemVel)(offset + 1) += dv(4);
      (*systemVel)(offset + 2) += dv(5);
      (*systemVel)(offset + 3) += dv(0);
      (*systemVel)(offset + 4) += dv(1);
      (*systemVel)(offset + 5) += dv(2);
    } else {
      dv = 0;
    }
  }

  for (i = 0; i < l->numChildren(); i++) {
    applyImpulseF(imp, l->getChild(i), &dv);
  }

  if (l == root) {
    for (i = 0; i < numChildren(); i++) {
      retval &= getChild(i)->applyImpulseF(imp);
    }

    if (!parent) updateMechFromSystemVel();
    retval = setDynamicValues();
    retval &= computeDynamicsF();
  }

  return retval;
}
