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

#include <linkForce.h>
#include <payload.h>
#include <svals.h>

serialChain::serialChain(configuration *Cfg) {
  cfg = Cfg;
  links = new ptrList(10);
  joints = new ptrList(10);
  children = new ptrList(2);
  endPoints = new ptrList(2);
  base = tip = NULL;
  parent = NULL;

  N = F = n = f = NULL;
  torque = NULL;
  vDot = vcDot = NULL;
  omega = omegaDot = NULL;
  tipTorque = tipForce = NULL;

  sv = NULL;
}

serialChain::~serialChain(void) {
  if (tipForce) {
    for (int i = 0; i < links->n; i++) {
      if (tipForce[i]) delete tipForce[i];
    }
    delete [] tipForce;
  } 
  if (tipTorque) {
    for (int i = 0; i < links->n; i++) {
      if (tipTorque[i]) delete tipTorque[i];
    }
    delete [] tipTorque;
  }
  
  delete links;
  delete joints;
  delete children;
  delete endPoints;

  if (N) delete [] N;
  if (F) delete [] F;
  if (n) delete [] n;
  if (f) delete [] f;
  if (vDot) delete [] vDot;
  if (vcDot) delete [] vcDot;
  if (omega) delete [] omega;
  if (omegaDot) delete [] omegaDot;
  if (torque) delete [] torque;

  freeDynamicEqns();
}

void serialChain::allocateForceVariables(void) {
  if (!N) N = new triple[links->n];
  if (!F) F = new triple[links->n];
  if (!n) n = new triple[links->n];
  if (!f) f = new triple[links->n];
  if (!torque) torque = new double[links->n];
  
  if (!vDot) vDot = new triple[links->n];
  if (!vcDot) vcDot = new triple[links->n];
  if (!omega) omega = new triple[links->n];
  if (!omegaDot) omegaDot = new triple[links->n];

  if (!tipForce) {
    tipForce = new triple *[links->n];
    bzero(tipForce, links->n*sizeof(void *));
  }
  if (!tipTorque) {
    tipTorque = new triple *[links->n];
    bzero(tipTorque, links->n*sizeof(void *));
  }
  int i;
  for (i = 0; i < endPoints->n; i++) {
    int j = getEndPoint(i)->linkIndex;
    tipForce[j] = new triple;
    tipTorque[j] = new triple;
  }

  cost.resize(joints->n);
  for (i = 0; i < joints->n; i++) {
    cost(i) = 1.0;
  }
}

void serialChain::computeLimitGradient(vector &v, int offset) { 
  int i;
  double center;

  for (i = 0; i < joints->n; i++) {
    joint *j = getJoint(i);
    
    if (j->useLimits && j->locked == 0) {
      center = (j->max + j->min)/2;    
      v(i+offset) = (j->val - center) / (j->max - center);
      if (fabs(v(i+offset)) < 0.2) v(i+offset) = 0;
    } else {
      v(i+offset) = 0;
    }
  }
}

int serialChain::computeJacobian(matrix &J,
				 link *endLink, const triple &p,
				 int startRow, int includeRotations) {
  joint *jt;
  triple v, omega;
  int i;

  if (joints->n < 1) return 1;

  for (i = 0; i < joints->n && getLink(i) != endLink; i++) {
    jt = getJoint(i);
    // First, compute transformation from joint to world
    if (jt->locked == 0) {
      if (jt->type == joint::REVOLUTE) {
	v = jt->axis ^ (p-jt->pos);
	omega = jt->axis;
      } else {
	v = jt->axis; 
	omega = triple(0, 0, 0);
      }
    
      // Stuff v and omega into the jacobian
      if (includeRotations) {
	putColumnIntoJacobian(J, startRow, i+offset, v/cost(i), 
			      omega/cost(i)); 
      } else { 
	putColumnIntoJacobian(J, startRow, i+offset, v/cost(i)); 
      }
    } 
  }
  return 1;
}

void serialChain::computeCG(double &m, triple &cg) const {
  int i;

  cg = triple(0, 0, 0);
  m = 0;

  for (i = 0; i < links->n; i++) {
    cg += getLink(i)->x*getLink(i)->mass;
    m += getLink(i)->mass;
  }

  cg /= m;
}

double serialChain::computeMass(void) const {
  double mass = 0;
  int i;

  for (i = 0; i < links->n; i++) {
    mass += getLink(i)->mass;
  }

  return mass;
}

void serialChain::computeCGJacobian(matrix &m) {
  joint *jt;
  triple v, omega, p, cm, cs;
  double mm, ms;
  int i;

  if (joints->n < 1) return; 
  m.resize(3, joints->n);

  ms = getLink(0)->mass;
  cs = getLink(0)->x;

  cm = triple(0, 0, 0);
  mm = 0;
  for (i = 1; i < links->n; i++) {
    cm += getLink(i)->x*getLink(i)->mass;
    mm += getLink(i)->mass;
  }
  cm /= mm;

  for (i = 0; i < joints->n; i++) {
    jt = getJoint(i);

    if (jt->type == joint::REVOLUTE) {
      v = jt->axis ^ (cm-jt->pos);
    } else {
      v = jt->axis;
    }
    
    v = v*mm/(mm+ms);
    m(0, i) = v(0);
    m(1, i) = v(1);
    m(2, i) = v(2);

    // update inertial stuff by moving link i+1's mass from the mobile side
    // to the static side
    cs = (cs*ms + getLink(i+1)->x*getLink(i+1)->mass) / 
      (ms + getLink(i+1)->mass);
    ms += getLink(i+1)->mass;

    cm = (cm*mm - getLink(i+1)->x*getLink(i+1)->mass) /
      (mm - getLink(i+1)->mass);
  }

}

void serialChain::differentialMove(vector &v, double dt, int offset) {
  joint *j;
  
  for (int i = 0; i < numJoints(); i++) {
    j = getJoint(i);
    j->dval = v(i+offset)/cost(i);
    j->val += j->dval*dt;

#if 0
    if (j->useLimits) {
      if (j->val > j->max) j->val = j->max;
      else if (j->val < j->min) j->val = j->min;
    }
#endif
  }
}

void serialChain::clearForceAccumulators(void) {
  int i;
  
  for (i = 0; i < links->n; i++) {
    f[i] = 0;
    n[i] = 0;
    if (tipTorque[i]) *tipTorque[i] = 0;
    if (tipForce[i]) *tipForce[i] = 0;
  }
}

// returns 1 if state was changed (e.g. to limit joints)
int serialChain::updateFromCfgVars(int useLimits) {
  int i;
  double *p = &pos(0);
  double *v = &vel(0);
  int limited = 0;
  
  for (i = 0; i < joints->n; i++) {
    joint *jt = getJoint(i);
    jt->val = p[i]; 

    if (useLimits && jt->useLimits) {
      if (jt->val < jt->min) {
	jt->val = jt->min;
	pos(i) = jt->val;
	limited = 1;
      } else if (jt->val > jt->max) {
	jt->val = jt->max;
	pos(i) = jt->val;
	limited = 1;
      }
    }

    jt->dval = v[i];
  }
  return limited;
}

void serialChain::updateCfgVarsFromJoints(void) const {
  int i;
  double *p = &(*cfg->pos)(offset); 
  double *v = &(*cfg->vel)(offset);  
  
  for (i = 0; i < joints->n; i++) {
    const joint *jt = getJoint(i);
    p[i] = jt->val;
    v[i] = jt->dval;
  }
}

void serialChain::computeTorque(const triple &baseAcceleration, 
				const triple &baseOmega,
				const triple &baseomegaDot) {
  int i, j;
  serialChain *child;
  triple childForce(0), childTorque(0); 
  triple p1, p2, v1;

  propagateVelocities(baseAcceleration,
		      baseOmega, baseomegaDot);
  if (joints->n > 0) {
    p1 = getJoint(joints->n-1)->pos;
  }
  for (i = 0; i < children->n; i++) {
    child = getChild(i);

    if (joints->n > 0) {
      j = links->n-1;
      child->computeTorque(vcDot[j], omega[j], omegaDot[j]);
      p2 = child->getJoint(0)->pos;
      v1 = p2-p1;
      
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
  triple p1;
  triple p, pc;
  int i, j;
  joint *jt;
  link *l;
  double *thetaDot = &vel(0);
  double *thetaDotDot = &acc(0);
  
  // compute inertial forces
  vDot[0] = baseAcceleration;
  vcDot[0] = baseAcceleration;
  omega[0] = baseOmega;
  omegaDot[0] = baseomegaDot;
  F[0] = getLink(0)->mass * baseAcceleration;
  N[0] = triple(0, 0, 0);
  
  if (joints->n == 0) return;

#if PRINT_TORQUES
  logPrintf("--------------------------------------------------\n");
  logPrintf("propagateVelocities:\n");
#endif

  if (parent == NULL || parent->joints->n == 0) p1 = getJoint(0)->pos; 
  else p1 = parent->getJoint(parent->joints->n-1)->pos;

  for (i = 0; i < links->n-1; i++) {
    l = getLink(i+1);
    jt = getJoint(i);
#if PRINT_TORQUES
    logPrintf("\njoint: %d\n", i);
    PRINT_TRIPLE(jt->pos);
    PRINT_TRIPLE(jt->axis);
    logPrintf("link %d:  mass = %g\n", i+1, l->mass);
    PRINT_TRIPLE(l->x);
#endif
    p = jt->pos - p1;
    pc = l->x - jt->pos;

    p1 = jt->pos;

    if (jt->type == joint::REVOLUTE) {
      omega[i+1] = omega[i] + thetaDot[i]*jt->axis;
      omegaDot[i+1] = omegaDot[i] + (omega[i+1] ^ (thetaDot[i]*jt->axis)) +
	(thetaDotDot[i] * jt->axis);
      vDot[i+1] = (omegaDot[i] ^ p) + (omega[i] ^ (omega[i] ^ p)) +
	vDot[i];
    } else {
      omega[i+1] = omega[i];
      omegaDot[i+1] = omegaDot[i];
      vDot[i+1] = (omegaDot[i] ^ p) + (omega[i] ^ (omega[i] ^ p)) +
	vDot[i] + 2*(omega[i+1] ^ (thetaDot[i]*jt->axis)) + 
	(thetaDotDot[i]*jt->axis);
    }
    vcDot[i+1] = (omegaDot[i+1] ^ pc) + (omega[i+1] ^ (omega[i+1] ^ pc)) +
      vDot[i+1];
    F[i+1] = l->mass*vcDot[i+1];
    N[i+1] = l->I*omegaDot[i+1] + (omega[i+1] ^ (l->I * omega[i+1]));
#if PRINT_TORQUES
    if (i != 0) logPrintf("p[%d] = %g %g %g\n", i, p(0), p(1), p(2));

    logPrintf("pc[%d] = %g %g %g\n", i, pc(0), pc(1), pc(2));
    logPrintf("omega[%d] = %g %g %g\n", i+1, omega[i+1](0), omega[i+1](1),
	   omega[i+1](2));
    logPrintf("omegaDot[%d] = %g %g %g\n", i+1, omegaDot[i+1](0), 
	   omegaDot[i+1](1), omegaDot[i+1](2));
    logPrintf("vDot[%d] = %g %g %g\n", i+1, vDot[i+1](0), vDot[i+1](1),
	   vDot[i+1](2));
    logPrintf("vcDot[%d] = %g %g %g\n", i+1, vcDot[i+1](0), vcDot[i+1](1),
	   vcDot[i+1](2));
#endif  
  }

  for (j = 0; j < endPoints->n; j++) {
    endPointRec *e = getEndPoint(j);
    i = e->linkIndex;

    if (e->usePayload && e->pl) {
      payload *pl = e->pl;
      p1 = pl->l->x - getJoint(i-1)->pos;
      
      triple vpDot = (omegaDot[i] ^ p1) + (omega[i] ^ (omega[i] ^ p1)) +
	vDot[i];
      *tipForce[i] += pl->l->mass*vpDot;
      *tipTorque[i] += (pl->l->I*omegaDot[i]) + 
	(omega[i] ^ (pl->l->I*omega[i])) +
	(p1 ^ (pl->l->mass*vpDot));
    } 
    if (e->useAppliedForce) {
      *tipForce[i] += e->tipForce;
      *tipTorque[i] += e->tipTorque;
      if (e->linkIndex > 0) {
	triple p = e->xworld - getJoint(i-1)->pos; 
#if PRINT_TORQUES
	logPrintf("tipTorque[%d]:  \n  ", i);
	PRINT_TRIPLE(p);  logPrintf("  ");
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
  f[links->n-1] = childForces;
  n[links->n-1] = childTorques;  // contains components due to childForces

  // compute forces applied to last link
  i = links->n-1;
  if (i > 0) {
    pc = getLink(i)->x - getJoint(i-1)->pos;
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
  if (joints->n > 0) {
    p2 = getJoint(joints->n-1)->pos;
  }

  for (i = joints->n-1; i >= 0; i--) { 
    l = getLink(i);
    
    if (i > 0) {
      jt = getJoint(i-1) ;
      p = p2 - jt->pos;
      pc = l->x - jt->pos;
    
      p2 = jt->pos;
#if PRINT_TORQUES
      logPrintf("joint %d\n", i-1);
      logPrintf("  p  = %g %g %g\n", p(0), p(1), p(2));
      logPrintf("  pc = %g %g %g\n", pc(0), pc(1), pc(2));
#endif
    } else jt = NULL;
    
    // note: moment due to f[i+1] is already in n[i+1]
    if (i > 0) {
      f[i] = f[i+1] + F[i];
      n[i] = n[i+1] + N[i] + (pc ^ F[i]);
      n[i] += p ^ f[i+1];
#if PRINT_TORQUES
      logPrintf("  <1> n[%d] = n[%d] + N[%d] + pc x F[%d]\n",
	     i, i+1, i, i);
#endif
    } else {
      // don't add inertial forces to f[0], n[0] since they'll be handled
      // by the parent chain or mobile base if they're relevant to anything.
      // also, don't add the moment caused by f[0] to n[0] since
      // we don't know what the point of application of f[0] is relative
      // to.
      f[i] += f[i+1];
      n[i] += n[i+1];
    }
    
#if PRINT_TORQUES
    logPrintf("  <3> n[%d] += p ^ f[%d]\n", i, i+1);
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
    logPrintf("  f[%d]: (%g %g %g)\n", i+1,   
	   f[i+1](0), f[i+1](1), f[i+1](2));
    logPrintf("  F[%d]: (%g %g %g)\n",
	   i, F[i](0), F[i](1), F[i](2));
    logPrintf("  n[%d]: (%g %g %g)\n  N[%d]: (%g %g %g)\n",
	   i+1, n[i+1](0), n[i+1](1), n[i+1](2),
	   i+1, N[i+1](0), N[i+1](1), N[i+1](2));
	   
    logPrintf("  n[%d] = (%g %g %g)\n", 
	   i, n[i](0), n[i](1), n[i](2));
#endif

    jt = getJoint(i);
    if (jt->type == joint::PRISMATIC) {
      torque[i] = f[i+1] * jt->axis + acc(i)*jt->actuatorInertia();
    } else {
      torque[i] = n[i+1] * jt->axis + acc(i)*jt->actuatorInertia();
    }
    getJoint(i)->torque = torque[i];
#if PRINT_TORQUES
      logPrintf("jt[%d]->axis: %g %g %g\n", i, 
	     jt->axis(0),
	     jt->axis(1),
	     jt->axis(2));
      logPrintf("torque[%d] = %g\n", i, torque[i]);
#endif
  }
}

double serialChain::checkInternalForces(void) {
  double sum = 0;

  // don't start w/ link 0, 'cause it's either the base or a bifurcation
  // also, this doesn't currently check the force in the last link--fix 
  // in the future!

  for (int i = 1; i < links->n-1; i++) {
    link *l = getLink(i); 
    joint *jt1 = getJoint(i-1);
    joint *jt2 = getJoint(i);
    
    linkForceContext lf(l, jt1, jt2,
			jt1->pos, jt2->pos,
			l->x, f[i], n[i], vDot[i],
			omega[i], omegaDot[i],
			l->mass, l->I);

    for (int j = 0; j < l->msegs->n; j++) {
      moduleSegment *ms = l->getModuleSegment(j);

      sum += ms->m->checkInternalForces(ms, &lf);
    }
  }

  return sum;
}

int copyFromSvContext(serialChain *c, int i) {
  if (c->sv->f[i+1]->dirty) {
    if (cfgVerboseLevel >= SO_ERRORS) {
      logError("copyFromSvContext");
      logPrintf("  chain's dynamics are not up-to-date; this\n");
      logPrintf("  function should only be called after\n");
      logPrintf("  configuration::computeDynamics()\n");
      logPrintf("  (Normally, this is called by DEsolver::adaptiveStep)\n");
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

  return 1;
} 

int serialChain::computeDeflections(triple &trans, quaternion &rot) {
  int retval = 1;

  // don't start w/ link 0, 'cause it's either the base or a bifurcation
  // also, this doesn't currently check the force in the last link--fix 
  // in the future!

  trans = 0;
  rot = 0;
  for (int i = 1; i < links->n-1; i++) {
    link *l = getLink(i); 
    joint *jt1 = getJoint(i-1);
    joint *jt2 = getJoint(i);
    
    if (sv) {
      if (!copyFromSvContext(this, i)) {
	logError("serialChain::computeDeflections");
	logPrintf("copyFromSvContext failed.\n");
	return 0;
      }
    } 
#if 0
    logPrintf("\ni = %d\n", i);
    PRINT_TRIPLE(f[i]);
    PRINT_TRIPLE(n[i]);
    PRINT_TRIPLE(omegaDot[i]);
    PRINT_TRIPLE(vDot[i]);
    PRINT_TRIPLE(omega[i]);
#endif

    linkForceContext lf(l, jt1, jt2,
			jt1->pos, jt2->pos,
			l->x, f[i+1], n[i+1], vDot[i],
			omega[i], omegaDot[i],
			l->mass, l->I);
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

    for (int j = 0; j < l->msegs->n; j++) {
      moduleSegment *ms = l->getModuleSegment(j);

      retval &= ms->m->computeDeflections(ms, &lf, mstrans, msrot);
      trans += mstrans;
      rot = rot*msrot;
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

  for (int i = 0; i < children->n; i++) {
    retval &= getChild(i)->computeDeflections(ctrans, crot);

    trans = trans + ctrans;
    rot = rot * crot;
  }

  dist = abs(trans);
  ang = 2*acos(rot.r);

  if (!retval) {
    logError("serialChain::computeEndpointDeflections");
    logPrintf("  Call failed; see messages above.\n");
  }

  return retval;
}

void serialChain::setChainLock(int val, int recurse) {
  int i;

  if (!cfg->locked) cfg->allocateLock();

  for (i = 0; i < joints->n; i++) {
    getJoint(i)->locked = val;
    cfg->locked[offset+i] = val;
  }
  
  if (recurse && parent) parent->setChainLock(val, 1);
}

int serialChain::setJointLock(int whichJoint, int val) {
  int i;

  if (whichJoint < 0 || whichJoint >= joints->n) {
    logError("");
    logPrintf("  bad joint index %d (should be between 0 and %d)\n",
	      whichJoint, joints->n-1);
    return 0;
  }

  getJoint(whichJoint)->locked = val;
  if (!cfg->locked) cfg->allocateLock();
  cfg->locked[offset+whichJoint] = val;

  return 1;
}

int serialChain::computeLinkVelocities(void) {
  int i;
  int retval = 1;
  link *l1, *l2;

  l1 = getLink(0);
  for (i = 1; i < numLinks(); i++, l1 = l2) {
    l2 = getLink(i);
    l2->v = l1->v + ((l2->x - l1->x) ^ l1->omega);
    l2->omega = l1->omega;

    triple jointOmega = l2->parentJoint->axis*l2->parentJoint->dval;

    l2->v += (l2->x - l2->parentJoint->pos) ^ jointOmega;
    l2->omega += jointOmega;
  }

  for (i = 0; i < children->n; i++) {
    retval &= getChild(i)->computeLinkVelocities();
  }

  return retval;
}
