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

#include <cfgLocal.h>
#pragma hdrstop

DEFINE_CLASS_ID(baseModule);

baseModule::baseModule(void) {
  J = 0;
  vel = 0;
  fixed = 0;
  cost = 1;
  _useFullMotion = 0;
  cmdList = new ptrList(1);

  numSupportPts = 0;
  supportPts = NULL;

  numControlPts = 0;
  controlPts = NULL;

  numBoundingPts = 0;
  boundingPts = NULL;
  sv = NULL;
}

baseModule::baseModule(const baseModule &other) {
  int i;

  ref = other.ref;
  isPrototype = other.isPrototype;
  as = NULL;
  cfg = other.cfg;
  
  _useFullMotion = other._useFullMotion;

  // params has already been allocated by module::module()
  for (i = 0; i < other.params->n; i++) {
    params->addPtr(new param);
    *(getParam(i)) = *(other.getParam(i));
  }


  // attachments has already been allocated by module::module()
  for (i = 0; i < other.attachments->n; i++) {
    attachments->addPtr(new attachment);
    *(getAttachment(i)) = *(other.getAttachment(i));
  }

  cmdList = new ptrList(other.cmdList->n);

  J = 0;
  vel = 0;
  fixed = other.fixed;
  cost = other.cost;

  numSupportPts = 0;
  supportPts = NULL;

  numControlPts = 0;
  controlPts = NULL;

  numBoundingPts = 0;
  boundingPts = NULL;

  sv = NULL;
}

baseModule::~baseModule(void) {
  if (J) delete J;
  if (vel) delete vel;

  for (int i = 0; i < cmdList->n; i++) {
    delete [] (double *)(cmdList->list[i]);
  }
  delete cmdList;

  if (supportPts) delete [] supportPts;
  if (controlPts) delete [] controlPts;
  if (boundingPts) delete [] boundingPts;
  if (components) delete components;

  freeDynamicEqns();
}

link *baseModule::getDesiredRootLink(void) { 
  return as->root->l; 
}

void baseModule::setFullMotion(int flag) {
  _useFullMotion = flag;
  if (J && J->ncols() != numDOF()) {
    delete J;
    J = NULL;
    if (vel) delete vel;
    vel = NULL;
  }
}

void baseModule::setCommandDistance(double dist, double ang) {
  cmdDist = dist;
  cmdAng = ang;
  computeCommands();
}

int baseModule::computeCommands(void) {
  // this is a Bad Error (tm)
  if (verboseLevel >= SO_ERRORS) {
    logError("baseModule::computeCommands");
    logPrintf("  class %s did not define computeCommands()\n",
	      className());
  }
  return 0;
}

void baseModule::getCommand(int i, double *cmd) {
  bcopy((double *)(cmdList->list[i]), cmd, numDOF()*sizeof(double));
}

// returns current number of degrees of freedom.  This varies depending on 
// whether the base is allowed to move freely (used for determining initial
// base position) or is under normal control.
int baseModule::numDOF(void) const { 
  if (fixed || isFixed()) return 0;
  if (isPlanar()) return 3;
  return 6;
}

void baseModule::allocateJacobian(void) {
  if (J && (J->nrows() != 6 || 
	    J->ncols() != numDOF())) {
    delete J;
    J = NULL;
  }

  if (!J) J = new matrix(6, numDOF());
} 

void baseModule::allocateCommands(void) {
  if (vel && vel->size() != numDOF()) delete vel;
  
  if (!vel) vel = new vector(numDOF());
}


int baseModule::computeJacobian(matrix &Jp, link *endLink, const triple &pt,
				int includeRotations) {
  int i, j;

  triple v, axis, zero(0, 0, 0), center;
  matrix rot(3,3);

  if (_useFullMotion || isFreeFlying()) {
    rot = matrix(root->Q);
    if (!endLink) endLink = root;

    center = root->x;

    //cout << "center: " << center;
    //cout << "\nendPoint: " << pt;
    //cout << "\ndisp: " << pt - center << "\n";

    if (isPlanar()) {
      // compute jacobian for planar motion
      axis = triple(0, 0, 1);
      v = axis ^ (pt - center);
      
      // put into Jacobian
      if (includeRotations) {
	putColumnIntoJacobian(Jp, 0, 0, triple(1, 0, 0), zero);
	putColumnIntoJacobian(Jp, 0, 1, triple(0, 1, 0), zero);
	putColumnIntoJacobian(Jp, 0, 2, v, axis);
      } else {
	putColumnIntoJacobian(Jp, 0, 0, triple(1, 0, 0));
	putColumnIntoJacobian(Jp, 0, 1, triple(0, 1, 0));
	putColumnIntoJacobian(Jp, 0, 2, v);
      }
    } else {
      // compute jacobian for full 6DOF motion

      for (i = 0; i < 3; i++) {
	for (j = 0; j < 3; j++) {
	  axis(j) = (i == j) ? 1.0/cost : 0;
	}
	v = axis ^ (pt - center);
	if (includeRotations) {
	  putColumnIntoJacobian(Jp, 0, i, axis, zero);
	  putColumnIntoJacobian(Jp, 0, i+3, v, axis);
	} else {
	  putColumnIntoJacobian(Jp, 0, i, axis);
	  putColumnIntoJacobian(Jp, 0, i+3, v);
	}
      }
    }
  }

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// baseModule::computeConstantCommand() - for holonomic bases,
//   computes a single command which will move the base from its current
//   state to the supplied state
//
//////////////////////////////////////////////////////////////////////
void baseModule::computeConstantCommand(vector &cmd, double *state) {
  int i;
  double angle;
  quaternion q(0);
  triple v;

  if (!isFreeFlying()) {
    if (verboseLevel >= SO_WARNINGS) {
      logWarning("baseModule::computeConstantCommand");
      logPrintf("  base %s isn't free-flying, but computeConstantCommand()"
		" was called.\n", className());
    }
  }
  if (isPlanar()) {
    cmd.resize(3);
    cmd(0) = state[0] - root->x(0);
    cmd(1) = state[1] - root->x(1);
    v(0) = v(1) = 0;
    v(2) = state[2];
  } else {
    cmd.resize(6);
    for (i = 0; i < 3; i++) {
      cmd(i) = state[i] - root->x(i);
      v(i) = state[i+3];
    }
  }

  angle = abs(v);

  if (angle > 1e-6) {
    v /= angle;
    q = quaternion(cos(angle/2), sin(angle/2)*v);
    q /= abs(q);
  } 

  v = computeOmega(root->Q, q, 1);

  if (isPlanar()) {
    cmd(2) = v(2);
  } else {
    cmd(3) = v(0);
    cmd(4) = v(1);
    cmd(5) = v(2);
  }
}

int baseModule::computeLimitGradient(vector &v, int offset) {
  int i;
  
  for (i = 0; i < v.size(); i++) {
    v(i+offset) = 0;
  }

  return 1;
}

int baseModule::differentialMove(vector &v, double dt, int offset) {
  triple omega;
  double angle;
  int i;

  if (isPlanar()) {
    root->x(0) += dt*v(offset);
    root->x(1) += dt*v(offset+1);
    omega(0) = omega(1) = 0;
    omega(2) = v(offset+2);
  } else {
    for (i = 0; i < 3; i++) {
      root->x(i) += dt*v(i+offset)/cost;
      omega(i) = dt*v(i+offset+3)/cost;
    }
  }

  angle = abs(omega);

  if (angle > 1e-6) {
    omega /= angle;
    quaternion rot(cos(angle/2), sin(angle/2)*omega);
    rot /= abs(rot);
  
    root->Q = rot*root->Q;
    root->r = matrix(root->Q);
  }

  return 1;
}

void baseModule::computeSupportPolygon(void) {
  bodyPoint *pt;
  int i;

  pt = &stablePt;
  pt->xlink = pt->p->convertToLinkCoords(pt->x);
  pt->xworld = pt->p->l->T(pt->xlink);

  for (i = 0; i < numSupportPts; i++) {
    pt = &supportPts[i];
    pt->xlink = pt->p->convertToLinkCoords(pt->x);
    pt->xworld = pt->p->l->T(pt->xlink);
  }
}

void baseModule::computeBoundingPoints(void) {
  bodyPoint *pt;
  int i;

  for (i = 0; i < numBoundingPts; i++) {
    pt = &boundingPts[i];
    pt->xlink = pt->p->convertToLinkCoords(pt->x);
    pt->xworld = pt->p->l->T(pt->xlink);
  }
}

void baseModule::computeControlPoints(void) {
  bodyPoint *pt;
  int i;

  for (i = 0; i < numControlPts; i++) {
    pt = &controlPts[i];
    pt->xlink = pt->p->convertToLinkCoords(pt->x);
    pt->xworld = pt->p->l->T(pt->xlink);
  }
}

int baseModule::getKinematicState(double *state) const {
  triple v = computeOmega(0, root->Q, 1);

  if (isPlanar()) {
    state[0] = root->x(0);
    state[1] = root->x(1);
    state[2] = v(2);
  } else {
    for (int i = 0; i < 3; i++) {
      state[i] = root->x(i);
      state[i+3] = root->v(i);
    }
  }

  return 1;
}

int baseModule::setKinematicState(const double *state) {
  triple v;
  double angle;

  if (isPlanar()) {
    root->x(0) = state[0];
    root->x(1) = state[1];
    v(0) = v(1) = 0;
    v(2) = state[2];
  } else {
    for (int i = 0; i < 3; i++) {
      root->x(i) = state[i];
      v(i) = state[i+3];
    }
  }

  angle = abs(v);

  if (angle > 1e-6) {
    v /= angle;
    quaternion rot(cos(angle/2), sin(angle/2)*v);
    rot /= abs(rot);
  
    root->Q = rot;
    root->r = matrix(root->Q);
  } else {
    root->Q = 0;
    root->r.makeIdentity();   
  }

  return 1;
}

int baseModule::integrateCommand(double *cmd, double *state, 
				 double *newState) {
  // this is a Bad Error (tm), so die
  if (verboseLevel >= SO_ERRORS) {
    logError("baseModule::integrateCommand");
    logPrintf("  no integrateCommand() defined for class %s\n", className());
  }
  return 0;
}

int baseModule::executeCommand(int i) {
  int retval;
  int dim = isPlanar() ? 3 : 6;
  double oldState[6];
  double newState[6];
  
  retval = getKinematicState(oldState);
  if (retval) retval &= integrateCommand((double *)(cmdList->list[i]), 
					 oldState, newState);
  if (retval) retval &= setKinematicState(newState);

  return retval;
}

int baseModule::executeCommand(double *cmd) {
  int retval;
  int dim = isPlanar() ? 3 : 6;
  double oldState[6];
  double newState[6];
  
  retval = getKinematicState(oldState);
  if (retval) retval &= integrateCommand(cmd, oldState, newState);
  if (retval) retval &= setKinematicState(newState);
  
  return retval;
}

void baseModule::getInertialProperties(matrix &I, double &m, triple &com) {
  I = cfg->mech->root->I;
  m = cfg->mech->root->mass;
  com = cfg->mech->root->x;
}

//////////////////////////////////////////////////////////////////////
//
// state[0..2] is x   
// state[3..6] is q 
// state[doffset+0..2] is xdot 
// state[doffset+3..6] is L (momentum)
//
// stateDot[0..2] is xdot   
// stateDot[3..6] is qdot
// stateDot[doffset+0..2] is xdotdot
// stateDot[doffset+3..6] is Ldot
//
//////////////////////////////////////////////////////////////////////
int baseModule::integrateStateDot(double *state, const double *stateDot,
				  double dt, int doffset) {
  /*
  double halfDtSq = 0.5*dt*dt;
  halfDtSq = 0;
  state[0] += stateDot[0]*dt + stateDot[doffset]*halfDtSq;
  state[1] += stateDot[1]*dt + stateDot[doffset+1]*halfDtSq;
  state[2] += stateDot[2]*dt + stateDot[doffset+2]*halfDtSq;

  // note: state[3..6] is a quaterion, but stateDot[3..5] is an angular
  // velocity vector (stateDot[6] isn't used)
  quaternion q(state[3], state[4], state[5], state[6]);
  triple L(stateDot[3], stateDot[4], stateDot[5]);
  triple omega = root->Iinv*L;
  quaternion qdot = 0.5*quaternion(0, omega)*q;

  state[3] += qdot.r*dt;
  state[4] += qdot.i*dt;
  state[5] += qdot.j*dt;
  state[6] += qdot.k*dt;

  for (int i = 0; i < 7; i++) {
    state[doffset+i] += stateDot[doffset+i]*dt;
  }
  */
  for (int i = 0; i < 7; i++) {
    state[i] += stateDot[i]*dt;
    state[doffset+i] += stateDot[doffset+i]*dt;
  }
  return 1;
} 

//////////////////////////////////////////////////////////////////////
//
// state[0..2] is x 
// state[3..6] is q 
// state[doffset+0..2] is xdot   
// state[doffset+3..6] is L (momentum)
//
//////////////////////////////////////////////////////////////////////
int baseModule::getState(double *state, int doffset) {
  state[0] = root->x(0);
  state[1] = root->x(1);
  state[2] = root->x(2);
  state[3] = root->Q.r;
  state[4] = root->Q.i;
  state[5] = root->Q.j;
  state[6] = root->Q.k;


  if (doffset > 0) {
    state += doffset;

    state[0] = root->v(0);
    state[1] = root->v(1);
    state[2] = root->v(2);

    // need to convert omega into L (momentum) into by premultiplying
    // omega by the world-space inertial tensor:
    // L = I*omega
    triple L = root->I*root->omega;

    state[3] = L(0);
    state[4] = L(1);
    state[5] = L(2);
    state[6] = 0;
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// state[0..2] is x   
// state[3..6] is q 
// state[doffset+0..2] is xdot   
// state[doffset+3..6] is L
//
// returns 1 if state was changed (e.g. to limit joints)
//
//////////////////////////////////////////////////////////////////////
int baseModule::setState(double *state, int doffset) {
  root->x(0) = state[0];
  root->x(1) = state[1];
  root->x(2) = state[2];
  root->Q.r = state[3];
  root->Q.i = state[4];
  root->Q.j = state[5];
  root->Q.k = state[6];
  normalize(root->Q);

  if (doffset > 0) {
    state += doffset;
    root->v(0) = state[0];
    root->v(1) = state[1];
    root->v(2) = state[2];

    // need to convert L (momentum) into omega by multiplying
    // by the inverse of the world-space inertial tensor:
    // omega = inverse(I)*L
    root->r = matrix(root->Q);
    computeWorldspaceInertia(root->r, root->Iinv, root->IbodyInv);
    triple L(state[3], state[4], state[5]);

    root->omega = root->Iinv * L;
  }

  return 0;
}

int baseModule::updateCfgVarsFromBase(void) const {
  (*cfg->pos)(0) = root->x(0);
  (*cfg->pos)(1) = root->x(1);
  (*cfg->pos)(2) = root->x(2);
  (*cfg->vel)(0) = root->v(0);
  (*cfg->vel)(1) = root->v(1);
  (*cfg->vel)(2) = root->v(2);
  (*cfg->vel)(3) = root->omega(0);
  (*cfg->vel)(4) = root->omega(1); 
  (*cfg->vel)(5) = root->omega(2);
  
  /* this needs to use euler angles or something similar
  (*cfg->pos)(3) = root->Q.r;
  (*cfg->pos)(4) = root->Q.i;
  (*cfg->pos)(5) = root->Q.j;
  (*cfg->pos)(6) = root->Q.k;
  */
  return 1;
}

int baseModule::updateFromCfgVars(void) { 
  root->x(0) = (*cfg->pos)(0);
  root->x(1) = (*cfg->pos)(1);
  root->x(2) = (*cfg->pos)(2);
  root->v(0) = (*cfg->vel)(0);
  root->v(1) = (*cfg->vel)(1);
  root->v(2) = (*cfg->vel)(2);
  root->omega(0) = (*cfg->vel)(3);
  root->omega(1) = (*cfg->vel)(4);
  root->omega(2) = (*cfg->vel)(5);
  /* this needs to use euler angles or something similar
  root->Q.r = (*cfg->pos)(3);
  root->Q.i = (*cfg->pos)(4);
  root->Q.j = (*cfg->pos)(5);
  root->Q.k = (*cfg->pos)(6);
  */
  return 1;
}

triple baseModule::computeLdot(const triple &omega, const triple &omegaDot) { 
  return cfg->mech->root->I*omegaDot + (omega ^ (cfg->mech->root->I * omega));
}



