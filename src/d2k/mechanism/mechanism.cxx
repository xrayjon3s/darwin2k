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



//////////////////////////////////////////////////////////////////////
//
// mechanism class functions
//
//////////////////////////////////////////////////////////////////////

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
mechanism::mechanism(void) {
  root = NULL;
  offset = 0;
  numDOFs = -1;
  verboseLevel = SO_WARNINGS

  links = new ptrList(5);
  joints = new ptrList(5);
  children = new ptrList(5);

  M = Mc = Ec = Minv = NULL;
  T = V = Vc = accFCmd = accCmd = NULL;
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::init(void) {
  int i;

  for (i = 0; i < joints->n; i++) {
    getJoint(i)->init();
  }
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::nameLinks(void) {
  int i;

  for (i = 0; i < links->n; i++) {
    char *temp = new char[20];
    sprintf(temp, "link%d", i);
    getLink(i)->name = temp;
  }
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::print(link *l) {
  int i;
  if (l == NULL) l = root;

  logPrintf("id: %d\n", l->id);
  if (l->parent) {
    logPrintf("  parent: %d\n", l->parent->id);
    if (!l->parentJoint) {
      logPrintf("  no parentJoint!\n");
    } else if (l->parentJoint->l0 != l->parent) {
      logPrintf("  bad parentJoint!\n");
    }
  } else {
    logPrintf("  <root node>\n");
  }
  logPrintf("  children: ");
  for (i = 0; i < l->children->n; i++) {
    logPrintf("%d ", l->getChild(i)->id);
  }
  logPrintf("\n");
  for (i = 0; i < l->children->n; i++) {
    print(l->getChild(i));
  }
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
mechanism::~mechanism(void) {
  int i;

  //
  // NOTE: joints must be deleted first, 'cause they call 
  // BodySystem::disallow_intersection for their links.  This frees
  // some memory allocated by allow_intersection
  //
  for (i = 0; i < joints->n; i++) {
    delete getJoint(i);
  }

  for (i = 0; i < links->n; i++) {
    delete getLink(i);
  }
  
  delete links;
  delete joints;
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::findRoot(void) {
  int i;
  root = NULL;
  for (i = 0; i < links->n; i++) {
    if (!getLink(i)->parent) {
      if (!root) {
	root = getLink(i);
      } else {
	logWarning("mechanism::findRoot");
	logPrintf("  found multiple links with no parents\n");
      }
    }
  }
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::setRoot(link *m) {
  rotateTree2(m);
  root = m;
  m->parent = NULL;
  m->parentJoint = NULL;
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
int linkCmp(const void *l1, const void *l2) {
  return (*(link **)l1)->id - (*(link **)l2)->id;
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
int jointCmp(const void *j1, const void *j2) {
  return (*(joint **)j1)->idx - (*(joint **)j2)->idx;
}

typedef struct linkNodeStruct {
  struct linkNodeStruct *next;
  link *l;
} linkNode;

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::renumberLinksAndJoints(void) {
  linkNode *head, *tail, *dead;
  link *l, *l2;
  int lcount;
  int jcount;
  int i, j;

  head = new linkNode;
  head->next = NULL;
  head->l = root;
  tail = head;

  lcount = 0;
  jcount = 0;

  for (i = 0; i < links->n; i++) {
    l = getLink(i);
#ifdef DEBUG
    logPrintf("%p    parent = %p\n", l, l->parent);
#endif
    for (j = 0; j < l->children->n; j++) {
      l2 = l->getChild(j);
#ifdef DEBUG	
      logPrintf("  %p   parent = %p\n", l2, l2->parent);
      fflush(stdout);
#endif
    }
    l->id = -1;
  }

  // do a breadth-first traversal of the mechanism graph to order links
  while (head) {
    l = head->l;
#ifdef DEBUG	
    logPrintf(" %d ", lcount);
    fflush(stdout);
#endif
    l->id = lcount++;

    for (i = 0; i < l->joints->n; i++) {
      if (l->getJoint(i)->l0 == l) l->getJoint(i)->idx = jcount++;
    }

    for (i = 0; i < l->children->n; i++) {
      l2 = l->getChild(i);
      if (l2->id >= 0) {
	logPrintf("\n");
	logWarning("mechanism::renumberLinksAndJoints");
	logPrintf("  Cycle detected: %p.\n", l2);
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
#ifdef DEBUG
  logPrintf("\n\n");
#endif

  joints->sort(jointCmp);
  links->sort(linkCmp);
  
#ifdef DEBUG
  for (i = 0; i < links->n; i++) {
    l = getLink(i);
    if (!l->parent) logPrintf("root: %p, id = %d\n", l, l->id);
    else {
      logPrintf("      %p, id = %d  parent = %p\n", l, l->id, 
	     l->parent);
    }
    fflush(stdout);
  }
#endif
  
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void rotateTree2(link *newParent) {
  link *oldParent;
  int i;

#ifdef DEBUG
  logPrintf("rotating %d %p\n", newParent->id, newParent);
  fflush(stdout);
#endif

  oldParent = newParent->parent;
  if (!oldParent) {
#ifdef DEBUG
    logPrintf("At end of tree.\n");
#endif
    return;
  }
  for (i = 0; i < oldParent->children->n; i++) {
    if (oldParent->children->list[i] == newParent) {
      oldParent->children->removePtr(i);
      break;
    }
  }
  if (oldParent->parent) rotateTree2(oldParent);
  oldParent->parent = newParent;
  if (!newParent->parentJoint) {
    logError("rotateTree2");
    logPrintf("  no parentJoint for joint %d\n", newParent->id);
    exit(-1);
  }
  newParent->parentJoint->swapLinks();
  newParent->children->addPtr(oldParent);
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::setPoseFromJoints(void) {
  int i;

  for (i = 0; i < joints->n; i++) {
    getJoint(i)->matrixCurrent = false;
    getJoint(i)->updateMatrix();
  }

  setPoseDFS(root);
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::setPoseFromJoints(const quaternion &q, const triple &t) {
  root->Q = q;
  triple offset(t);
  setPoseDFS(root, &offset);
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::setPoseDFS(link *root, triple *offset) {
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

    if (offset) {
      // offset for link was supplied; set x from it
      root->x = *offset + root->r*root->com;
    } else {
      // no offset for link, so compute it from x
      t = root->x - root->r*root->com;
      offset = &t;
    }
    root->toParent[0][3] = (*offset)(0);
    root->toParent[1][3] = (*offset)(1);
    root->toParent[2][3] = (*offset)(2);

    computeWorldspaceInertia(root->r, root->I, root->Ibody);    
    computeWorldspaceInertia(root->r, root->Iinv, root->IbodyInv);
  }

  if (root->parentJoint) {
    retval &= root->parentJoint->updateWorldState();
  }
  for (i = 0; i < root->children->n; i++) {
    retval &= setPoseDFS(root->getChild(i));
  }

  return retval;
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
vector *mechanism::allocateStateVector(void) {
  return new vector(links->n*13 + joints->n*2);
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::saveState(vector &state) {
  int i, j, k;
  link *l;
  joint *jt;

  i = 0;

  for (j = 0; j < links->n; j++) {
    l = getLink(j);

    // save position
    for (k = 0; k < 3; k++) state(i++) = l->x(k);

    // save velocity
    for (k = 0; k < 3; k++) state(i++) = l->v(k);

    // save orientation
    state(i++) = l->Q.i;
    state(i++) = l->Q.j;
    state(i++) = l->Q.k;
    state(i++) = l->Q.r;

    // save angular velocity
    for (k = 0; k < 3; k++) state(i++) = l->omega(k);
  }

  for (j = 0; j < joints->n; j++) {
    jt = getJoint(j);

    state(i++) = jt->val;
    state(i++) = jt->dval;
  }
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::setState(const vector &state) {
  int i, j, k;
  link *l;
  joint *jt;

  i = 0;

  for (j = 0; j < links->n; j++) {
    l = getLink(j);

    // set position
    for (k = 0; k < 3; k++) l->x(k) = state(i++);

    // set velocity
    for (k = 0; k < 3; k++) l->v(k) = state(i++);

    // set orientation
    l->Q.i = state(i++);
    l->Q.j = state(i++);
    l->Q.k = state(i++);
    l->Q.r = state(i++);
    l->r = matrix(l->Q);
    // set angular velocity
    for (k = 0; k < 3; k++) l->omega(k) = state(i++);
  }

  for (j = 0; j < joints->n; j++) {
    jt = getJoint(j);

    jt->val = state(i++);
    jt->dval = state(i++);
  }
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
matrix *mechanism::allocateJacobian(int makeSquare) {
  if (makeSquare) return new matrix(joints->n, joints->n);
  return new matrix(6, joints->n);
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::computeJacobian(matrix &J, link *l, triple *pt) {
  joint *jt;
  link *l2;
  triple v, omega, p, pz, axis;
  matrix rot(3, 3);

  if (l == root) return;
  
  l2 = l->parent;
  jt = l->parentJoint;

  if (pt) p = matrix(l->Q) * (*pt-l->com) + l->x;
  else p = matrix(l->Q) * (-l->com) + l->x;

  while (l2) {
    // First, compute transformation from joint to world
    rot = matrix(l2->Q);
    pz = rot*(getVectorFromTmatrix(jt->bframe[0], 3) - l2->com) + l2->x;
    axis = rot*getVectorFromTmatrix(jt->bframe[0], 2);
    
    if (jt->type == joint::REVOLUTE) {
      v = axis ^ (p-pz);
      omega = axis;
    } else {
      v = axis;
      omega = triple(0, 0, 0);
    }
    
    // Stuff v and omega into the jacobian
    putColumnIntoJacobian(J, 0, jt->idx, v, omega);

    jt = l2->parentJoint;
    l2 = l2->parent;
  }

  if (J.nrows() > 6) {
    // need to zero the extra rows
    for (int i = 6; i < J.nrows(); i++) {
      for (int j = 0; j < J.ncols(); j++) {
	J(i, j) = 0.0;
      }
    }
  }
}

/////////////////////////////////////////////////////////////////////////////
//
//
//
/////////////////////////////////////////////////////////////////////////////
void mechanism::printPose(void) {
  int i, j;

  for (i = 0; i < links->n; i++) {
    link *l = getLink(i);

    logPrintf("link %d: m = %.3f  x = <%.3f %.3f %.3f>  I =\n", i, l->mass,
	   l->x(0), l->x(1), l->x(2));
    for (j = 0; j < 3; j++) {
      logPrintf("   %.4f %.4f %.4f\n",
	     l->I(j, 0),
	     l->I(j, 1),
	     l->I(j, 2));
    }
    logPrintf("  Ibody = \n");
    for (j = 0; j < 3; j++) {
      logPrintf("   %.4f %.4f %.4f\n",
	     l->Ibody(j, 0),
	     l->Ibody(j, 1),
	     l->Ibody(j, 2));
    }
    if (i < joints->n) {
      joint *jt = getJoint(i);
      logPrintf("joint %d: val = %.3f  pos = <%.3f %.3f %.3f>\n", i, jt->val,
	     jt->pos(0), jt->pos(1), jt->pos(2));
      logPrintf("   axis = <%.3f %.3f %.3f>\n", 
	     jt->axis(0), jt->axis(1), jt->axis(2));
    }
  }
}


//////////////////////////////////////////////////////////////////////
//
// mechanism dynamics stuff
//
//////////////////////////////////////////////////////////////////////


//////////////////////////////////////////////////////////////////////
//
// int mechanism::countDOFs(void)
//
//////////////////////////////////////////////////////////////////////
int mechanism::countDOFs(void) {
  if (!root) {
    numDOFs = 0;
    return 1;
  }

  switch(baseType) {
  case FIXED_BASE:
    numDOFs = 0;
    break;

  case PLANAR_BASE:
    numDOFs = 3;
    break;

  case FREE_BASE:
    numDOFs = 6;
    break;
  }

  for (i = 0; i < joints->n; i++) {
    numDOFs += getJoint(i)->dim();
  }

  systemDOFs = numDOFs;

  for (i = 0; i < children->n; i++) {
    if (!getChild(i)->countDOFs()) {
      logError("mechanism::countDOFs");
      logPrintf("  countDOFs failed for child %d\n", i);
      return 0;
    }
    systemDOFs += getChild(i)->numDOFs;
  }

  return 1;
}

int mechanism::allocateMatrices(void) {
  if (parent) {
    logError("mechanism::allocateMatrices");
    logPrintf("  this mechanism has a parent; not\n");
    logPrintf("  allocating matrices\n");
    return 0;
  }

  if (numDOFs < 0) {
    if (!countDOFs()) {
      logError("mechanism::allocateMatrices");
      logPrintf("  countDOFs failed.\n");
      return 0;
    }
  }

  if (M) M->resize(systemDOFs, systemDOFs);
  else M = new matrix(systemDOFs, systemDOFs);

  if (T) T->resize(systemDOFs);
  else T = new vector(systemDOFs);

  if (V) V->resize(systemDOFs);
  else V = new vector(systemDOFs);

  if (accCmd) accCmd->resize(systemDOFs + constraintDOFs);
  else accCmd = new vector(systemDOFs + constraintDOFs);
  
  if (Mc) Mc->resize(systemDOFs, constraintDOFs);
  else Mc = new matrix(systemDOFs, constraintDOFs);
  
  if (Ec) Ec->resize(constraintDOFs, systemDOFs+constraintDOFs);
  else Ec = new matrix(constraintDOFs, systemDOFs+constraintDOFs);
  
  if (accFCmd) accFCmd->resize(systemDOFs + constraintDOFs);
  else accFCmd = new vector(systemDOFs + constraintDOFs);
      
  if (Vc) Vc->resize(constraintDOFs);
  else Vc = new vector(constraintDOFs);

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::freeMatrices(void)
//
//////////////////////////////////////////////////////////////////////
int mechanism::freeMatrices(void) {
  if (M) delete M;
  if (T) delete T;
  if (V) delete V;
  if (accCmd) delete accCmd;
  
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::inheritMatrices(void)
//
//////////////////////////////////////////////////////////////////////

int mechanism::inheritMatrices(void) {
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::createEquations(void)
//
//////////////////////////////////////////////////////////////////////

int mechanism::createEquations(void) {
  if (numDOFs < 0) {
    if (!countDOFs()) {
      logError("mechanism::createEquations");
      logPrintf("countDOFs failed.\n");
      return 0;
    }
  }

  switch(baseType) {
  case FIXED_BASE:
    // nothing to do
    break;

  case PLANAR_BASE:
    break;

  case FREE_BASE:
    break;
  }
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::evaluateDynamics(void)
//
//////////////////////////////////////////////////////////////////////
int mechanism::evaluateDynamics(void) {
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::addConstraint(constraint *c)
//
//////////////////////////////////////////////////////////////////////
int mechanism::addConstraint(constraint *c) {
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::removeConstraint(constraint *c)
//
//////////////////////////////////////////////////////////////////////
int mechanism::removeConstraint(constraint *c) {
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::updateAfterImpulse(vector *TmV)
//
//////////////////////////////////////////////////////////////////////

int mechanism::updateAfterImpulse(vector *TmV) {
}

//////////////////////////////////////////////////////////////////////
//
// int mechanism::getDynamicEquations(matrix &Mm, matrix &Vm)
//
//////////////////////////////////////////////////////////////////////

int mechanism::getDynamicEquations(matrix &Mm, matrix &Vm) {
}
