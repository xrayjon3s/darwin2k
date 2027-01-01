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
//   $Id: baseModule.cxx,v 1.2 2002/01/29 05:52:33 xrayjones Exp $
//
// Change history:
//   $Log: baseModule.cxx,v $
//   Revision 1.2  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.10  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//////////////////////////////////////////////////////////////////////

#include <d2kLocal.h>
#include <configuration.h>
#include <cfgInline.h>

#include <algorithm>

DEFINE_CLASS_ID(baseModule);

baseModule::baseModule(void) {
  cost = 1;
  baseType = FIXED_BASE;
  _useFullMotion = 0;
}

baseModule::baseModule(const baseModule &other) {
  int i;

  ref = other.ref;
  isPrototype = other.isPrototype;
  cfg = other.cfg;
  context = other.context;

  _useFullMotion = other._useFullMotion;

  // params has already been allocated by module::module()
  for (i = 0; i < isize(other.params); i++) {
    params.emplace_back(new param);
    *(getParam(i)) = *(other.getParam(i));
  }

  // attachments has already been allocated by module::module()
  for (i = 0; i < isize(other.attachments); i++) {
    attachments.emplace_back(new attachment);
    *(getAttachment(i)) = *(other.getAttachment(i));
  }

  cost = other.cost;
}

baseModule::~baseModule(void) {}

link *baseModule::getDesiredRootLink(void) { return cfg->mech->as->root->l; }

void baseModule::setFullMotion(int flag) {
  _useFullMotion = flag;
  if (J && J->ncols() != numDOF()) {
    J.reset();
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
    logPrintf("  class %s did not define computeCommands()\n", className());
  }
  return 0;
}

void baseModule::getCommand(int i, double *cmd) {
  // a command may have fewer elements than the base has DOFs
  std::fill(cmd, cmd + numDOF(), 0.0);
  std::copy(cmdList[i].begin(), cmdList[i].end(), cmd);
}

// returns current number of degrees of freedom.  This varies depending on
// whether the base is allowed to move freely (used for determining initial
// base position) or is under normal control.
int baseModule::numDOF(void) const {
  if (baseType == FIXED_BASE) return 0;
  if (baseType == PLANAR_BASE) return 3;
  return 6;
}

void baseModule::allocateJacobian(void) {
  if (J && (J->nrows() != 6 || J->ncols() != numDOF())) {
    J.reset();
  }

  if (!J) J = std::make_unique<matrix>(6, numDOF());
}

int baseModule::computeJacobian(matrix &Jp, link *endLink, const triple &pt,
                                int includeRotations) {
  int i, j;

  if (!includeRotations) {
    logError("baseModule::computeJacobian");
    logPrintf("  includeRotations = 0 is currently disabled.\n");
    return 0;
  }

  return cfg->mech->computeBaseJacobian(pt, Jp, 0, 0);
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
  link *root = cfg->mech->root;

  if (baseType != FREE_BASE) {
    if (verboseLevel >= SO_WARNINGS) {
      logWarning("baseModule::computeConstantCommand");
      logPrintf(
          "  base %s isn't free-flying, but computeConstantCommand()"
          " was called.\n",
          className());
    }
  }
  if (baseType == PLANAR_BASE) {
    cmd.resize(3);
    cmd(0) = state[0] - root->x(0);
    cmd(1) = state[1] - root->x(1);
    v(0) = v(1) = 0;
    v(2) = state[2];
  } else {
    cmd.resize(6);
    for (i = 0; i < 3; i++) {
      cmd(i) = state[i] - root->x(i);
      v(i) = state[i + 3];
    }
  }

  angle = abs(v);

  if (angle > 1e-6) {
    v /= angle;
    q = quaternion(cos(angle / 2), sin(angle / 2) * v);
    q /= abs(q);
  }

  v = computeOmega(root->Q, q, 1);

  if (baseType == PLANAR_BASE) {
    cmd(2) = v(2);
  } else {
    cmd(3) = v(0);
    cmd(4) = v(1);
    cmd(5) = v(2);
  }
}

int baseModule::computeLimitGradient(vector &v, int offset) {
  // a base has no limits, and configuration::computeLimitGradient() starts
  // with zeros
  return 1;
}

void baseModule::computeSupportPolygon(void) {
  bodyPoint *pt;
  int i;

  pt = &stablePt;
  pt->xlink = pt->p->convertToLinkCoords(pt->x);
  pt->xworld = pt->p->l->T(pt->xlink);

  for (i = 0; i < isize(supportPts); i++) {
    pt = &supportPts[i];
    pt->xlink = pt->p->convertToLinkCoords(pt->x);
    pt->xworld = pt->p->l->T(pt->xlink);
  }
}

void baseModule::computeBoundingPoints(void) {
  bodyPoint *pt;
  int i;

  for (i = 0; i < isize(boundingPts); i++) {
    pt = &boundingPts[i];
    pt->xlink = pt->p->convertToLinkCoords(pt->x);
    pt->xworld = pt->p->l->T(pt->xlink);
  }
}

void baseModule::computeControlPoints(void) {
  bodyPoint *pt;
  int i;

  for (i = 0; i < isize(controlPts); i++) {
    pt = &controlPts[i];
    pt->xlink = pt->p->convertToLinkCoords(pt->x);
    pt->xworld = pt->p->l->T(pt->xlink);
  }
}

int baseModule::computeDrivingJacobian(matrix &Jp, const triple &pt,
                                       bool sideways, bool turning) {
  const link *root = cfg->mech->root;
  const triple across = root->r * triple(1, 0, 0);
  const triple ahead = root->r * triple(0, 1, 0);
  const triple up = root->r * triple(0, 0, 1);
  const triple arm = pt - root->x;
  const triple zero(0, 0, 0);

  if (baseType != FREE_BASE) {
    logError("baseModule::computeDrivingJacobian");
    logPrintf("  only implemented for free bases\n");
    return 0;
  }

  // The base has all six degrees of freedom, so project its velocity onto what
  // it can do.
  for (int i = 0; i < 3; i++) {
    triple v = ahead(i) * ahead;
    if (sideways) v += across(i) * across;
    putColumnIntoJacobian(Jp, 0, i, v, zero);

    const triple omega = turning ? up(i) * up : zero;
    putColumnIntoJacobian(Jp, 0, i + 3, omega ^ arm, omega);
  }
  return 1;
}

int baseModule::getKinematicState(double *state) const {
  link *root = cfg->mech->root;
  triple v = computeOmega(0, root->Q, 1);

  if (baseType == PLANAR_BASE) {
    state[0] = root->x(0);
    state[1] = root->x(1);
    state[2] = v(2);
  } else {
    for (int i = 0; i < 3; i++) {
      state[i] = root->x(i);
      state[i + 3] = root->v(i);
    }
  }

  return 1;
}

int baseModule::setKinematicState(const double *state) {
  link *root = cfg->mech->root;
  triple v;
  double angle;

  if (baseType == PLANAR_BASE) {
    root->x(0) = state[0];
    root->x(1) = state[1];
    v(0) = v(1) = 0;
    v(2) = state[2];
  } else {
    for (int i = 0; i < 3; i++) {
      root->x(i) = state[i];
      v(i) = state[i + 3];
    }
  }

  angle = abs(v);

  if (angle > 1e-6) {
    v /= angle;
    quaternion rot(cos(angle / 2), sin(angle / 2) * v);
    rot /= abs(rot);

    root->Q = rot;
    root->r = matrix3(root->Q);
  } else {
    root->Q = 0;
    root->r.makeIdentity();
  }

  return 1;
}

int baseModule::integrateCommand(double *cmd, double *state, double *newState) {
  // this is a Bad Error (tm), so die
  if (verboseLevel >= SO_ERRORS) {
    logError("baseModule::integrateCommand");
    logPrintf("  no integrateCommand() defined for class %s\n", className());
  }
  return 0;
}

int baseModule::executeCommand(int i) {
  int retval;
  int dim = baseType == PLANAR_BASE ? 3 : 6;
  double oldState[6];
  double newState[6];

  retval = getKinematicState(oldState);
  if (retval) retval &= integrateCommand(cmdList[i].data(), oldState, newState);
  if (retval) retval &= setKinematicState(newState);

  return retval;
}

int baseModule::executeCommand(double *cmd) {
  int retval;
  int dim = baseType == PLANAR_BASE ? 3 : 6;
  double oldState[6];
  double newState[6];

  retval = getKinematicState(oldState);
  if (retval) retval &= integrateCommand(cmd, oldState, newState);
  if (retval) retval &= setKinematicState(newState);

  return retval;
}

#if 0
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
nt baseModule::integrateStateDot(double *state, const double *stateDot,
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
  link *root = cfg->mech->root;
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
    root->r = matrix3(root->Q);
    computeWorldspaceInertia(root->r, root->Iinv, root->IbodyInv);
    triple L(state[3], state[4], state[5]);

    root->omega = root->Iinv * L;
  }

  return 0;
}

int baseModule::updateCfgVarsFromBase(void) const {
  link *root = cfg->mech->root;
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
  link *root = cfg->mech->root;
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
#endif
