#include <cfgLocal.h>   
#pragma hdrstop

#include <payload.h>
#include <path.h>
#include <svals.h>

void copyFromSvContext(serialChain *c, int i) {
  if (c->sv->f[i+1]->dirty) c->sv->f[i+1]->eval();
  if (c->sv->n[i+1]->dirty) c->sv->n[i+1]->eval();
  if (c->sv->omegaDot[i]->dirty) c->sv->omegaDot[i]->eval();
  if (c->sv->vDot[i]->dirty) c->sv->vDot[i]->eval();
  
  c->f[i+1] = c->sv->f[i+1]->collapse(*c->cfg->accCmd);
  c->n[i+1] = c->sv->n[i+1]->collapse(*c->cfg->accCmd);
  c->omegaDot[i] = c->sv->omegaDot[i]->collapse(*c->cfg->accCmd);
  c->vDot[i] = c->sv->vDot[i]->collapse(*c->cfg->accCmd);
  c->omega[i] = c->sv->omega[i];
} 

void updateFromDynamics(serialChain *c) {
  for (int i = 0; i < c->numJoints(); i++) {
    c->torque[i] = c->sv->torque[i]->collapse(*c->cfg->accCmd);
  }
}

int configuration::setToolPath(int toolIndex, genericPath *p) { 
  if (toolIndex < 0 || toolIndex >= numEndPoints()) {
    if (verboseLevel >= SO_ERRORS) {
      logError("configuration::setToolPath");
      logPrintf("  Bad toolIndex %d\n", toolIndex);
    }
    return 0;
  }
  return setToolPath(getEndPoint(toolIndex), p);
}

int configuration::setToolPath(endPointRec *pt, genericPath *p) { 
  pt->p = p;
  if (!p) return 1;

  p->cfg = this;
  p->endPt = pt;

  if (p->useAppliedForce) {
    pt->useAppliedForce = 1;
    pt->tipForce = p->toolForce;
    pt->tipTorque = p->toolTorque;
  }
  if (p->usePayload) {
    if (p->pl == NULL) {
      if (verboseLevel >= SO_ERRORS) {
	logError("configuration::setToolPath");
	logPrintf("  payload required for genericPath %s\n", p->label);
      }
      return 0;
    }
    if (p->alignPayload) {
      triple t;
      quaternion q;
      p->getStartPoint(t, q);
      if (!p->pl->alignConnectorToPose(t, q, p->payloadConnectorID)) {  
	if (verboseLevel >= SO_ERRORS) {
	  logError("configuration::setToolPath");
	  logPrintf("  payload::alignConnectorToPose() failed in ");
	  logPrintf("  configuration::setToolPath(%p, %s)\n", p, p->label);
	  logPrintf("    payload = %s (%p)\n", p->pl->label, p->pl);
	}
	return 0;
      }
    } else {
      p->pl->computeToolCoords(pt->xworld, pt->qworld);
    }
  }
  setPayload(pt, p->usePayload ? p->pl : NULL);
  return 1;
}

int configuration::setPayload(int toolIndex, payload *pl) {
  if (toolIndex < 0 || toolIndex >= numEndPoints()) {
    if (verboseLevel >= SO_ERRORS) {
      logError("configuration::setToolPath");
      logPrintf("  Bad toolIndex %d\n", toolIndex);
    }
    return 0;
  }
  return setPayload(getEndPoint(toolIndex), pl);
}

int configuration::setPayload(endPointRec *pt, payload *pl) {
  pt->pl = pl;
  if (pl) pt->usePayload = 1;
  else pt->usePayload = 0;

  getChain(pt->chainIndex)->updateEndpointDynamics(pt);
  return 1;
}

////////////////////////////////////////////////////////////////////// 
//
//
//
////////////////////////////////////////////////////////////////////// 
int configuration::updatePose(void) { 
  int i;
  int retval = 1;

  // NOTE: dynamicsDirty might be -1 here; if so, leave it
  if (!dynamicsDirty) dynamicsDirty = 1;  

  if (baseIsMobile()) {
    retval = getBase()->updateFromCfgVars();
  }

  for (i = 0; i < chains->n; i++) {
    getChain(i)->updateFromCfgVars(useLimits);
  }
  
  mech->setPoseFromJoints();  
  if (baseIsMobile()) {
    // need to do this here to update pos from base's new pose
    getBase()->updateCfgVarsFromBase();
  }

  for (i = 0; i < endPoints->n; i++) {
    endPointRec *endPt = getEndPoint(i);
    endPt->xworld = endPt->l->T(endPt->tool->xlink); 
    endPt->qworld = endPt->l->Q*endPt->tool->qlink;
    if (endPt->usePayload) {
      endPt->pl->updatePose(endPt->xworld, endPt->qworld);
    }
  }

  return retval;
}

////////////////////////////////////////////////////////////////////// 
//
//
//
////////////////////////////////////////////////////////////////////// 
int configuration::updatePose(const quaternion &q, const triple &t) {
  int i;
  int retval = 1;

  if (!dynamicsDirty) dynamicsDirty = 1;  

  if (baseIsMobile()) {
    retval = getBase()->updateFromCfgVars();
  }

  for (i = 0; i < chains->n; i++) {
    getChain(i)->updateFromCfgVars(useLimits);
  }
  
  mech->setPoseFromJoints(q, t);
  if (baseIsMobile()) {
    // need to do this here to update pos from base's new pose
    getBase()->updateCfgVarsFromBase();
  }


  for (i = 0; i < endPoints->n; i++) {
    endPointRec *endPt = getEndPoint(i);
    endPt->xworld = endPt->l->T(endPt->tool->xlink);
    endPt->qworld = endPt->l->Q*endPt->tool->qlink;
    if (endPt->usePayload) {  
      endPt->pl->updatePose(endPt->xworld, endPt->qworld);
    }
  }

  return retval;
}




void configuration::computeCG(double &m, triple &cg) const {
  triple chainCG;
  int i;
  link *l;

  cg = triple(0, 0, 0);
  m = 0;


  for (i = 0; i < mech->links->n; i++) {
    l = mech->getLink(i);
    cg += l->x*l->mass;
    m += l->mass;
  }

  for (i = 0; i < numEndPoints(); i++) {
    const endPointRec *endPt = getEndPoint(i);
    if (endPt->usePayload) {
      m += endPt->pl->l->mass;
      cg += endPt->pl->l->mass*(endPt->pl->l->x);
    }
  }

  cg /= m;
}

////////////////////////////////////////////////////////////////////// 
//
// int configuration::setState(double *state, int includeVel)
//   sets state from the supplied state vector, including velocity
//   if indicated.  returns 1 if state was modified, e.g. to observe
//   joint limits.  changing the state is generally a Bad Idea (tm)
//   if dynamic simulation is being used, but if it's just kinematic
//   then it's no big deal.
//
////////////////////////////////////////////////////////////////////// 
int configuration::setState(double *state, int includeVel) {
  int i;
  int offset = 0, stateOffset = 0, len = stateSize;
  const double *stateDot = state+stateSize;
  
  if (!dynamicsDirty) dynamicsDirty = 1;  

  if (baseIsMobile()) {
    // if we're updating the base's velocity, we need to 
    // pass it the offset of the velocity information (i.e. stateSize)
    getBase()->setState(state, includeVel ? stateSize : -1); 
    offset = getBase()->numDOF();
    stateOffset = getBase()->stateSize();
    len -= stateOffset;

    getBase()->updateCfgVarsFromBase(); 
  }

  bcopy(state+stateOffset, &(*pos)(offset), len*sizeof(double));
  if (includeVel) {
    bcopy(stateDot+stateOffset, &(*vel)(offset), len*sizeof(double));
  }

  int jointLimited = 0;
  for (i = 0; i < chains->n; i++) {
    jointLimited |= getChain(i)->updateFromCfgVars(useLimits);
  }

  // this bit is new
  if (jointLimited) {
    bcopy(&(*pos)(offset), state+stateOffset, len*sizeof(double));
  }
  
  mech->setPoseFromJoints(); 

  for (i = 0; i < endPoints->n; i++) {
    endPointRec *endPt = getEndPoint(i);
    endPt->xworld = endPt->l->T(endPt->tool->xlink);
    endPt->qworld = endPt->l->Q*endPt->tool->qlink;
    if (endPt->usePayload) {
      endPt->pl->updatePose(endPt->xworld, endPt->qworld);
    }
  }

  return jointLimited;
}


