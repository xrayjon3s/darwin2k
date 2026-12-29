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
//   $Id: serialChain.cxx,v 1.5 2003/02/12 21:17:00 xrayjones Exp $
//
// Change history:
//   $Log: serialChain.cxx,v $
//   Revision 1.5  2003/02/12 21:17:00  xrayjones
//   Fixing header dependencies.
//
//   Revision 1.4  2003/01/16 20:17:23  xrayjones
//   turned off printing of joint torques
//
//   Revision 1.3  2003/01/08 23:49:05  xrayjones
//   re-enabled torque computation for kinematic sim
//
//   Revision 1.2  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.19  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//////////////////////////////////////////////////////////////////////

#include <d2kLocal.h>
#include <linkForce.h>
#include <payload.h>
#include <dyno.h>

serialChain::serialChain(configuration *Cfg) {
  cfg = Cfg;
  links = new std::vector<link *>;
  joints = new std::vector<joint *>;
  children = new std::vector<serialChain *>;
  endPoints = new std::vector<endPointRec *>;
  parent = NULL;
  numDOFs = 0;

  N = F = n = f = NULL;
  torque = NULL;
  vDot = vcDot = NULL;
  omega = omegaDot = NULL;
  tipTorque = tipForce = NULL;
}

serialChain::~serialChain(void) {
  if (tipForce) {
    for (int i = 0; i < isize(*links); i++) {
      if (tipForce[i]) delete tipForce[i];
    }
    delete[] tipForce;
  }
  if (tipTorque) {
    for (int i = 0; i < isize(*links); i++) {
      if (tipTorque[i]) delete tipTorque[i];
    }
    delete[] tipTorque;
  }

  delete links;
  delete joints;
  delete children;
  delete endPoints;

  if (N) delete[] N;
  if (F) delete[] F;
  if (n) delete[] n;
  if (f) delete[] f;
  if (vDot) delete[] vDot;
  if (vcDot) delete[] vcDot;
  if (omega) delete[] omega;
  if (omegaDot) delete[] omegaDot;
  if (torque) delete[] torque;
}

void serialChain::allocateForceVariables(void) {
  if (!N) N = new triple[isize(*links)];
  if (!F) F = new triple[isize(*links)];
  if (!n) n = new triple[isize(*links)];
  if (!f) f = new triple[isize(*links)];
  if (!torque) torque = new double[isize(*links)];

  if (!vDot) vDot = new triple[isize(*links)];
  if (!vcDot) vcDot = new triple[isize(*links)];
  if (!omega) omega = new triple[isize(*links)];
  if (!omegaDot) omegaDot = new triple[isize(*links)];

  if (!tipForce) {
    tipForce = new triple *[isize(*links)];
    bzero(tipForce, isize(*links) * sizeof(void *));
  }
  if (!tipTorque) {
    tipTorque = new triple *[isize(*links)];
    bzero(tipTorque, isize(*links) * sizeof(void *));
  }
  int i;
  for (i = 0; i < isize(*endPoints); i++) {
    int j = getEndPoint(i)->linkIndex;
    tipForce[j] = new triple;
    tipTorque[j] = new triple;
  }

  cost.resize(isize(*joints));
  for (i = 0; i < isize(*joints); i++) {
    cost(i) = 1.0;
  }
}

void serialChain::computeLimitGradient(vector &v, int Offset) {
  int i, j;
  double center;

  for (i = 0; i < isize(*joints); i++) {
    joint *jt = getJoint(i);

    for (j = 0; j < jt->dim(); j++, Offset++) {
      if (jt->useLimits(j) && jt->isLocked(j) == 0) {
        center = (jt->max(j) + jt->min(j)) / 2;
        v(Offset) = (jt->pos(j) - center) / (jt->max(j) - center);
        if (fabs(v(Offset)) < 0.2) v(offset) = 0;
      } else {
        v(Offset) = 0;
      }
    }
  }
}

int serialChain::computeJacobian(matrix &J, link *endLink, const triple &p,
                                 int startRow, int includeRotations) {
  joint *jt;
  triple v, omega;
  int i, col;

  if (isize(*joints) < 1) return 1;

  if (!includeRotations) {
    logError("serialChain::computeJacobian");
    logPrintf("  includeRotations = 0 is currently disabled.\n");
    return 0;
  }

  col = 0;
  for (i = 0; i < isize(*joints) && getLink(i) != endLink; i++, col++) {
    jt = getJoint(i);
    if (!jt->computeJacobian(p, J, startRow, offset + col)) {
      logError("serialChain::computeJacobian");
      logPrintf("  joint::computeJacobian failed for joint %d\n", i);
      return 0;
    }
  }
  return 1;
}

void serialChain::computeCG(double &m, triple &cg) const {
  int i;

  cg = triple(0, 0, 0);
  m = 0;

  for (i = 0; i < isize(*links); i++) {
    cg += getLink(i)->x * getLink(i)->mass;
    m += getLink(i)->mass;
  }

  cg /= m;
}

double serialChain::computeMass(void) const {
  double mass = 0;
  int i;

  for (i = 0; i < isize(*links); i++) {
    mass += getLink(i)->mass;
  }

  return mass;
}

void serialChain::clearForceAccumulators(void) {
  // FINISH - clearForceAccumulators use joint/link vars
  int i;

  for (i = 0; i < isize(*links); i++) {
    f[i] = 0;
    n[i] = 0;
    if (tipTorque[i]) *tipTorque[i] = 0;
    if (tipForce[i]) *tipForce[i] = 0;
  }
}

void serialChain::computeTorque(const triple &baseAcceleration,
                                const triple &baseOmega,
                                const triple &baseomegaDot) {
  int i, j;
  serialChain *child;
  triple childForce(0), childTorque(0);
  triple p1, p2, v1;

  propagateVelocities(baseAcceleration, baseOmega, baseomegaDot);
  if (isize(*joints) > 0) {
    p1 = getJoint(isize(*joints) - 1)->origin;
  }
  for (i = 0; i < isize(*children); i++) {
    child = getChild(i);

    if (isize(*joints) > 0) {
      j = isize(*links) - 1;
      child->computeTorque(vcDot[j], omega[j], omegaDot[j]);
      p2 = child->getJoint(0)->origin;
      v1 = p2 - p1;

      childForce += child->f[0];
      childTorque += child->n[0] + (v1 ^ child->f[0]);
    } else {
      child->computeTorque(baseAcceleration, baseOmega, baseomegaDot);
    }
  }
  propagateForces(childForce, childTorque);
}

#define PRINT_TORQUES 0

void serialChain::propagateVelocities(const triple &baseAcceleration,
                                      const triple &baseOmega,
                                      const triple &baseomegaDot) {
  // FINISH - propagateVelocities - use joint-level stuff
  triple p1;
  triple p, pc;
  int i, j;
  joint *jt;
  link *l;

  // compute inertial forces
  vDot[0] = baseAcceleration;
  vcDot[0] = baseAcceleration;
  omega[0] = baseOmega;
  omegaDot[0] = baseomegaDot;
  F[0] = getLink(0)->mass * baseAcceleration;
  N[0] = triple(0, 0, 0);

  if (isize(*joints) == 0) return;

#if PRINT_TORQUES
  logPrintf("--------------------------------------------------\n");
  logPrintf("propagateVelocities:\n");
#endif

  if (parent == NULL || isize(*parent->joints) == 0)
    p1 = getJoint(0)->origin;
  else
    p1 = parent->getJoint(isize(*parent->joints) - 1)->origin;

  for (i = 0; i < isize(*links) - 1; i++) {
    l = getLink(i + 1);
    jt = getJoint(i);
#if PRINT_TORQUES
    logPrintf("\njoint: %d\n", i);
    PRINT_TRIPLE(jt->origin);
    PRINT_TRIPLE(jt->axis[0]);
    logPrintf("link %d:  mass = %g\n", i + 1, l->mass);
    PRINT_TRIPLE(l->x);
#endif
    p = jt->origin - p1;
    pc = l->x - jt->origin;

    p1 = jt->origin;

    if (jt->type == joint::REVOLUTE) {
      omega[i + 1] = omega[i] + jt->vel(0) * jt->axis[0];
      omegaDot[i + 1] = omegaDot[i] +
                        (omega[i + 1] ^ (jt->vel(0) * jt->axis[0])) +
                        (jt->acc(0) * jt->axis[0]);
      vDot[i + 1] = (omegaDot[i] ^ p) + (omega[i] ^ (omega[i] ^ p)) + vDot[i];
    } else {
      omega[i + 1] = omega[i];
      omegaDot[i + 1] = omegaDot[i];
      vDot[i + 1] = (omegaDot[i] ^ p) + (omega[i] ^ (omega[i] ^ p)) + vDot[i] +
                    2 * (omega[i + 1] ^ (jt->vel(0) * jt->axis[0])) +
                    (jt->acc(0) * jt->axis[0]);
    }
    vcDot[i + 1] = (omegaDot[i + 1] ^ pc) +
                   (omega[i + 1] ^ (omega[i + 1] ^ pc)) + vDot[i + 1];
    F[i + 1] = l->mass * vcDot[i + 1];
    N[i + 1] = l->I * omegaDot[i + 1] + (omega[i + 1] ^ (l->I * omega[i + 1]));
#if PRINT_TORQUES
    if (i != 0) logPrintf("p[%d] = %g %g %g\n", i, p(0), p(1), p(2));

    logPrintf("pc[%d] = %g %g %g\n", i, pc(0), pc(1), pc(2));
    logPrintf("omega[%d] = %g %g %g\n", i + 1, omega[i + 1](0), omega[i + 1](1),
              omega[i + 1](2));
    logPrintf("omegaDot[%d] = %g %g %g\n", i + 1, omegaDot[i + 1](0),
              omegaDot[i + 1](1), omegaDot[i + 1](2));
    logPrintf("vDot[%d] = %g %g %g\n", i + 1, vDot[i + 1](0), vDot[i + 1](1),
              vDot[i + 1](2));
    logPrintf("vcDot[%d] = %g %g %g\n", i + 1, vcDot[i + 1](0), vcDot[i + 1](1),
              vcDot[i + 1](2));
#endif
  }

  for (j = 0; j < isize(*endPoints); j++) {
    endPointRec *e = getEndPoint(j);
    i = e->linkIndex;

    if (e->usePayload && e->pl) {
      payload *pl = e->pl;
      p1 = pl->l->x - getJoint(i - 1)->origin;

      triple vpDot =
          (omegaDot[i] ^ p1) + (omega[i] ^ (omega[i] ^ p1)) + vDot[i];
      *tipForce[i] += pl->l->mass * vpDot;
      *tipTorque[i] += (pl->l->I * omegaDot[i]) +
                       (omega[i] ^ (pl->l->I * omega[i])) +
                       (p1 ^ (pl->l->mass * vpDot));
    }
    if (e->useAppliedForce) {
      *tipForce[i] += e->tipForce;
      *tipTorque[i] += e->tipTorque;
      if (e->linkIndex > 0) {
        triple p = e->xworld - getJoint(i - 1)->origin;
#if PRINT_TORQUES
        logPrintf("tipTorque[%d]:  \n  ", i);
        PRINT_TRIPLE(p);
        logPrintf("  ");
        PRINT_TRIPLE(e->tipForce);
#endif
        *tipTorque[i] += p ^ e->tipForce;
      }
    }
  }
}

void serialChain::propagateForces(const triple &childForces,
                                  const triple &childTorques) {
  int i;
  triple p2;
  triple p, pc;
  joint *jt;
  link *l;

#if PRINT_TORQUES
  logPrintf("--------------------------------------------------\n");
  logPrintf("propagateForces:\n");
#endif
  f[isize(*links) - 1] = childForces;
  n[isize(*links) - 1] =
      childTorques;  // contains components due to childForces

  // compute forces applied to last link
  i = isize(*links) - 1;
  if (i > 0) {
    pc = getLink(i)->x - getJoint(i - 1)->origin;
    f[i] += F[i];
    n[i] += N[i] + (pc ^ F[i]);
  } else {
    f[i] += F[i];
    n[i] += N[i];
  }
  if (tipForce[i]) f[i] += *tipForce[i];
  if (tipTorque[i]) n[i] += *tipTorque[i];
#if PRINT_TORQUES
  logPrintf("n[%d] = %g %g %g\n", i, n[i](0), n[i](1), n[i](2));
  logPrintf("N[%d] = %g %g %g\n", i, N[i](0), N[i](1), N[i](2));
#endif
  if (isize(*joints) > 0) {
    p2 = getJoint(isize(*joints) - 1)->origin;
  }

  for (i = isize(*joints) - 1; i >= 0; i--) {
    l = getLink(i);

    if (i > 0) {
      jt = getJoint(i - 1);
      p = p2 - jt->origin;
      pc = l->x - jt->origin;

      p2 = jt->origin;
#if PRINT_TORQUES
      logPrintf("joint %d\n", i - 1);
      logPrintf("  p  = %g %g %g\n", p(0), p(1), p(2));
      logPrintf("  pc = %g %g %g\n", pc(0), pc(1), pc(2));
#endif
    } else
      jt = NULL;

    // note: moment due to f[i+1] is already in n[i+1]
    if (i > 0) {
      f[i] = f[i + 1] + F[i];
      n[i] = n[i + 1] + N[i] + (pc ^ F[i]);
      n[i] += p ^ f[i + 1];
#if PRINT_TORQUES
      logPrintf("  <1> n[%d] = n[%d] + N[%d] + pc x F[%d]\n", i, i + 1, i, i);
#endif
    } else {
      // don't add inertial forces to f[0], n[0] since they'll be handled
      // by the parent chain or mobile base if they're relevant to anything.
      // also, don't add the moment caused by f[0] to n[0] since
      // we don't know what the point of application of f[0] is relative
      // to.
      f[i] += f[i + 1];
      n[i] += n[i + 1];
    }

#if PRINT_TORQUES
    logPrintf("  <3> n[%d] += p ^ f[%d]\n", i, i + 1);
    logPrintf("      n[%d] = %g %g %g\n", i, n[i](0), n[i](1), n[i](2));
#endif

    // add tipForce/tipTorque now, since if we'd added it earlier
    // the moment due to tipForce[i] would've been counted twice
    if (tipForce[i]) f[i] += *tipForce[i];
    if (tipTorque[i]) n[i] += *tipTorque[i];
#if PRINT_TORQUES
    logPrintf("  <4> n[%d] = %g %g %g\n", i, n[i](0), n[i](1), n[i](2));
#endif

#if PRINT_TORQUES
    logPrintf("  f[%d]: (%g %g %g)\n", i + 1, f[i + 1](0), f[i + 1](1),
              f[i + 1](2));
    logPrintf("  F[%d]: (%g %g %g)\n", i, F[i](0), F[i](1), F[i](2));
    logPrintf("  n[%d]: (%g %g %g)\n  N[%d]: (%g %g %g)\n", i + 1, n[i + 1](0),
              n[i + 1](1), n[i + 1](2), i + 1, N[i + 1](0), N[i + 1](1),
              N[i + 1](2));

    logPrintf("  n[%d] = (%g %g %g)\n", i, n[i](0), n[i](1), n[i](2));
#endif

    jt = getJoint(i);
    if (jt->type == joint::PRISMATIC) {
      torque[i] = f[i + 1] * jt->axis[0] + jt->acc(0) * jt->inertia(0);
    } else {
      torque[i] = n[i + 1] * jt->axis[0] + jt->acc(0) * jt->inertia(0);
    }
    getJoint(i)->torque(0) = torque[i];
#if PRINT_TORQUES
    logPrintf("jt[%d]->axis: %g %g %g\n", i, jt->axis[0](0), jt->axis[0](1),
              jt->axis[0](2));
    logPrintf("torque[%d] = %g\n", i, torque[i]);
#endif
  }
}

double serialChain::checkInternalForces(void) {
#if 0
  double sum = 0;

  // don't start w/ link 0, 'cause it's either the base or a bifurcation
  // also, this doesn't currently check the force in the last link--fix 
  // in the future!

  for (int i = 1; i < links->n-1; i++) {
    link *l = getLink(i); 
    joint *jt1 = getJoint(i-1);
    joint *jt2 = getJoint(i);
    
    linkForceContext lf(jt1->origin, jt2->origin,
			l->x, f[i], n[i], vDot[i],
			omega[i], omegaDot[i],
			l->mass, l->I);

    for (int j = 0; j < l->msegs->n; j++) {
      ownerSegment *ms = l->getOwnerSegment(j);
      module *m = (module *)(ms->m);

      sum += m->checkInternalForces(ms, &lf);
    }
  }
#endif

  return 0;
}

int copyFromSvContext(serialChain *c, int i) {
  // FINISH - copyFromSvContext copy from mlink / joint svals
#if 0
  
  if (c->sv->f[i+1]->dirty) {
    if (cfgVerboseLevel >= SO_ERRORS) {
      logError("copyFromSvContext");
      logPrintf("  chain's dynamics are not up-to-date; this\n");
      logPrintf("  function should only be called after\n");
      logPrintf("  configuration::computeDynamics()\n");
      logPrintf("  (Normally, this is called by dynoSolver::adaptiveStep)\n");
      logPrintf("  (c->sv->f[%d]->dirty = %d\n",
		i+1, c->sv->f[i+1]->dirty);
      if (c->sv->f[i+1]->dirty != 1) {
	logPrintf("*** MEMORY CORRUPTION LIKELY! ***\n");
      }
      return 0;
    }
  }
  
  c->f[i+1] = c->sv->f[i+1]->collapse(*c->cfg->accCmd);
  c->n[i+1] = c->sv->n[i+1]->collapse(*c->cfg->accCmd);
  c->omegaDot[i] = c->sv->omegaDot[i]->collapse(*c->cfg->accCmd);
  c->vDot[i] = c->sv->vDot[i]->collapse(*c->cfg->accCmd);
  c->omega[i] = c->sv->omega[i];
#endif

  return 1;
}

int serialChain::computeDeflections(triple &trans, quaternion &rot) {
  int retval = 1;

  // don't start w/ link 0, 'cause it's either the base or a bifurcation
  // also, this doesn't currently check the force in the last link--fix
  // in the future!

  trans = 0;
  rot = 0;
  for (int i = 1; i < isize(*links) - 1; i++) {
    link *l = getLink(i);
    joint *jt1 = getJoint(i - 1);
    joint *jt2 = getJoint(i);

    // FINISH - computeDeflections - may not need to call copyFromSvContext
#if 0
    if (!copyFromSvContext(this, i)) {
      logError("serialChain::computeDeflections");
      logPrintf("copyFromSvContext failed.\n");
      return 0;
    }
#endif
#if 0
    logPrintf("\ni = %d\n", i);
    PRINT_TRIPLE(f[i]);
    PRINT_TRIPLE(n[i]);
    PRINT_TRIPLE(omegaDot[i]);
    PRINT_TRIPLE(vDot[i]);
    PRINT_TRIPLE(omega[i]);
#endif

    linkForceContext lf(jt1->origin, jt2->origin, l->x, -f[i + 1], -n[i + 1],
                        vDot[i], omega[i], omegaDot[i], l->mass, l->I);
#if 0
    triple f0, f1, n0, n1;

    lf.computeForce(0, &f0);
    PRINT_TRIPLE(f0);

    lf.computeForce(lf.l, &f1);
    PRINT_TRIPLE(f1);
    
    lf.computeMoment(0, &n0);
    PRINT_TRIPLE(n0);

    lf.computeMoment(lf.l, &n1);
    PRINT_TRIPLE(n1);
#endif

    triple mstrans;
    quaternion msrot;

    for (int j = 0; j < isize(*l->msegs); j++) {
      ownerSegment *ms = l->getOwnerSegment(j);
      module *m = (module *)(ms->m);

      retval &= m->computeDeflections(ms, &lf, mstrans, msrot);
      trans += mstrans;
      rot = rot * msrot;
    }
  }

  if (!retval) {
    logError("serialChain::computeDeflections");
    logPrintf("  one or more module segments failed to compute deflections\n");
  }

  return retval;
}

// computes the sum of the translational and rotation deflections for
// all endpoints of the chain and any child chains

int serialChain::computeEndpointDeflections(double &dist, double &ang) {
  triple trans, ctrans;
  quaternion rot, crot;
  int retval = 1;

  retval &= computeDeflections(trans, rot);

  for (int i = 0; i < isize(*children); i++) {
    retval &= getChild(i)->computeDeflections(ctrans, crot);

    trans = trans + ctrans;
    rot = rot * crot;
  }

  dist = abs(trans);
  ang = 2 * acos(rot.w());

  if (!retval) {
    logError("serialChain::computeEndpointDeflections");
    logPrintf("  Call failed; see messages above.\n");
  }

  return retval;
}

void serialChain::setChainLock(int val, int recurse) {
  int i, j;

  for (i = 0; i < isize(*joints); i++) {
    joint *jt = getJoint(i);

    for (j = 0; j < jt->dim(); j++) {
      jt->setLock(j, val);
    }
  }

  if (recurse && parent) parent->setChainLock(val, 1);
}

int serialChain::setJointLock(int whichJoint, int val) {
  int i;

  if (whichJoint < 0 || whichJoint >= isize(*joints)) {
    logError("");
    logPrintf("  bad joint index %d (should be between 0 and %d)\n", whichJoint,
              isize(*joints) - 1);
    return 0;
  }

  int retval = 1;
  joint *jt = getJoint(whichJoint);

  for (i = 0; i < jt->dim(); i++) {
    retval &= jt->setLock(i, val);
  }

  return retval;
}
