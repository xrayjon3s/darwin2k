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
#include <payload.h>
#include <path.h>
#include <cfgComponent.h>

int configuration::verboseLevel = SO_WARNINGS;

configuration::configuration(void) {
  modules = new ptrList(10);
  chains = new ptrList(5);
  prototypes = new ptrList(10);
  endPoints = new ptrList(5);
  blocks = new ptrList(5);
  bconstraints = new ptrList(5);
  uconstraints = new ptrList(5);
  cfgComponents = new ptrList(5);
  constrainingModules = NULL;

  base = NULL;
  endpointsCurrent = 0;
  trackEndpointChanges = 0;
  useLimits = 1;

  J = M = Minv = Mc = Ec = NULL;
  pos = vel = acc = NULL;
  accCmd = NULL;
  mech = NULL;
  id = 0;
  T = V = accFCmd = Vc = NULL;
  dposition = dorientation = 0;
  gravity = triple(0, 0, -9.8);
  taskParams = NULL;
  locked = NULL;
  computeLockedTorques = 0;
  mode = ALL;
  cs = NULL;

  numDOFs = constraintDOFs = 0;
  dynamicsDirty = 1;
  verboseLevel = cfgVerboseLevel;
}

configuration::configuration(const configuration &cfg) {
  modules = new ptrList(cfg.modules->n);
  chains = new ptrList(cfg.chains->n);
  prototypes = new ptrList(cfg.prototypes->n);
  endPoints = new ptrList(cfg.endPoints->n);
  blocks = new ptrList(cfg.blocks->n);
  bconstraints = new ptrList(cfg.bconstraints->n);
  uconstraints = new ptrList(cfg.uconstraints->n);
  cfgComponents = new ptrList(cfg.cfgComponents->n);
  constrainingModules = NULL;

  base = NULL;
  endpointsCurrent = 0;
  trackEndpointChanges = 0;

  J = M = Minv = NULL;
  pos = vel = acc = NULL;
  accCmd = NULL;
  mech = NULL;
  id = 0;
  T = V = NULL;
  dposition = dorientation = 0;
  gravity = cfg.gravity;
  locked = NULL;
  computeLockedTorques = 0;
  mode = ALL;
  cs = NULL;

  numDOFs = constraintDOFs = 0;
  dynamicsDirty = 1;

  // just copy the prototypes; let the user call init() if necessary.
  // note that cfgComponents are not duplicated, as they aren't allocated
  // by the configuration itself but rather by the modules or other
  // objects
  int i;
  for (i = 0; i < cfg.numPrototypes(); i++) {
    module *proto = (module *)(cfg.getPrototype(i)->copy());
    proto->cfg = this;
    prototypes->addPtr(proto);
  }

  if (cfg.taskParams) {
    taskParams = new ptrList(cfg.taskParams->n);
    for (i = 0; i < cfg.taskParams->n; i++) {
      taskParams->addPtr(new param(*cfg.getTaskParam(i)));
    }
  } else taskParams = NULL;
}

configuration::~configuration(void) {
  int i;

  // note: freeDynamicEqns() must be called before deleting the modules,
  // and serial chains since it calls freeDynamicEqns() for the base and
  // serial chains

  freeDynamicEqns();  

  if (base && base->as) delete base->as;
  if (mech) delete mech;

  for (i = 0; i < numBlocks(); i++) {
    delete getBlock(i);
  }

  for (i = 0; i < numEndPoints(); i++) {
    delete getEndPoint(i);
  }

  for (i = 0; i < numChains(); i++) {
    delete getChain(i);
  }

  for (i = 0; i < numModules(); i++) {
    delete getModule(i);
  }

  for (i = 0; i < numPrototypes(); i++) {
    delete getPrototype(i);
  }

  for (i = 0; i < numComponents(); i++) {
    cfgComponent *c = getComponent(i);
    logWarning("configuration::~configuration");
    logPrintf("cfgComponent %d (%s, label = %s)\n was not removed\n",
	      c ? c->className() : "(nil)", 
	      c && c->label ? c->label : "(nil)");
    logPrintf("  from configuration's list by its creator.\n");
    logPrintf("  This may be a memory leak.\n");
  }

  delete modules;
  delete chains;
  delete prototypes;
  delete endPoints;
  delete blocks;
  delete uconstraints;  
  delete bconstraints;  
  delete cfgComponents;

  if (J) delete J;
  if (pos) delete pos;
  if (vel) delete vel;
  if (acc) delete acc;
  if (locked) delete [] locked;

  if (taskParams) {
    for (int i = 0; i < taskParams->n; i++) {
      delete getTaskParam(i);
    }
    delete taskParams;
  }
}

int configuration::instantiate(void) {
  int i, j;

  if (prototypes->n < 1) {
    if (verboseLevel >= SO_ERRORS) {
      logError("configuration::instantiate");
      logPrintf("  No prototypes to instantiate.\n");
    }
    return 0;
  } else if (base) {
    if (verboseLevel >= SO_ERRORS) {
      logError("configuration::instantiate");
      logPrintf("  Configuration already has a base module: %s\n", 
		base->className());
    }
    return 0;
  }

  base = module::instantiate(getPrototype(0), module::RIGHT);
  if (!base) {
    if (verboseLevel >= SO_ERRORS) {
      logError("configuration::instantiate");
      logPrintf("  module::instantiate() failed.\n");
    }
    return 0;
  }

  for (j = 0; j < base->as->numParts(); j++) {
    base->as->getPart(j)->mod = base;
  }
   
  // merge all module assemblies into one
  for (i = 1; i < modules->n; i++) {
    module *m = getModule(i);

    for (j = 0; j < m->as->numParts(); j++) {
      m->as->getPart(j)->mod = m;
    }
    base->as->merge(m->as);
    delete m->as;
    m->as = NULL;
  }
  mech = base->as->connectAndAddParts();
  if (!mech) {
    if (verboseLevel >= SO_ERRORS) {
      logError("configuration::instantiate");
      logPrintf("  couldn't create mechanism for configuration.\n");
    }
    return 0;
  }
  link *newRoot;
  if (baseIsMobile()) {
    newRoot = getBase()->getDesiredRootLink();
  } else newRoot = base->as->root->l;

  mech->setRoot(newRoot);
  base->root = newRoot;
  
  if (!mech) {
    if (verboseLevel >= SO_ERRORS) {
      logError("configuration::instantiate");
      logPrintf("  Unable to create mechanism.\n");
    }
    return 0;
  }

  for (i = 0; i < mech->links->n; i++) {
    mech->getLink(i)->groupModuleSegments();
  }

  return 1;
}

// convention: tool on link l is identified with serial chain that
// has the highest index for l 
int configuration::findLinkIndices(link *l, int &chainIndex,
				    int &linkIndex) {
  int highestLinkIndex = -1;
  int goodChainIndex = -1;
  
  for (chainIndex = 0; chainIndex < numChains(); chainIndex++) { 
    serialChain *c = getChain(chainIndex);
    
    for (linkIndex = c->numLinks()-1; linkIndex >= 0; linkIndex--) {
      link *l2 = c->getLink(linkIndex);
      if (l2 == l) {
	if (linkIndex > highestLinkIndex) {
	  highestLinkIndex = linkIndex;
	  goodChainIndex = chainIndex;
	}
	break;
      }
    }
  }
  linkIndex = highestLinkIndex;
  chainIndex = goodChainIndex;

  if (linkIndex == -1 || chainIndex == -1) {
    if (l != mech->root) {
      if (verboseLevel >= SO_ERRORS) {
	logError("configuration::findLinkIndices");
	logPrintf("  couldn't find link or chain indices for link %p\n", l);
      }
      return 0;
    }
  }

  return 1;
}

void configuration::identifySerialChains(link *child, 
					 joint *jt,
					 serialChain *chain) {
  int i;

  if (!child) {
    // initially, child is NULL so set to root link
    child = base->root;
    jt = NULL;
    chain = NULL;
  }

  if (jt) {
    chain->joints->addPtr(jt);
    jt->ch = chain;
    jt->jointIndex = chain->joints->n-1;
    chain->links->addPtr(child);
  } // else this is the first link of the robot; no chain yet, so do nothing 

  for (i = 0; i < child->children->n; i++) {
    link *c = child->getChild(i);
    joint *j2 = c->parentJoint;

    if (child->children->n >= 2 || !chain) {
      // need to create new serial chain and recurse
      serialChain *chain2 = new serialChain(this);
      chains->addPtr(chain2);
      chain2->parent = chain;
      chain2->links->addPtr(child);  // start it off
      if (chain) {
	chain->children->addPtr(chain2);
      }
      identifySerialChains(c, j2, chain2);
    } else {
      // recurse w/ current chain
      identifySerialChains(c, j2, chain);
    }
  }

  if (chains->n == 0) {
    // no serial chains found; just the base
    chain = new serialChain(this);
    chain->parent = NULL;
    chain->links->addPtr(base->root);
    chains->addPtr(chain);
  }
}

void configuration::addEndpoint(toolModule *tool) {
  endPointRec *newPt = new endPointRec;
  
  newPt->p = NULL;
  newPt->tool = tool;
  newPt->chainIndex = newPt->linkIndex = -1;
  newPt->l = NULL;
  newPt->c = NULL;
  newPt->tipForce = newPt->tipTorque = 0;
  newPt->pl = NULL;
  newPt->usePayload = 0;
  newPt->useAppliedForce = 0;
  newPt->rowOffset = endPoints->n*6;

  endPoints->addPtr(newPt);
}

int configuration::identifyTools(void) {
  int retval = 1;

  for (int toolIndex = 0; toolIndex < numEndPoints(); toolIndex++) {
    endPointRec *endPt = getEndPoint(toolIndex);
    toolModule *tool = endPt->tool;
    
    if (!tool->computeLinkCoords()) {
      if (verboseLevel >= SO_ERRORS) {
	logError("configuration::identifyTools");
	logPrintf("  tool::computeLinkCoords() failed.\n");
      }
      retval = 0;
    }
    if (!findLinkIndices(tool->tcpPart->l, endPt->chainIndex, 
			 endPt->linkIndex)) {
      if (verboseLevel >= SO_ERRORS) {
	logError("configuration::identifyTools");
	logPrintf("  configuration::findLinkIndices failed.\n");
      }
      retval = 0;
    }
    if (endPt->chainIndex >= 0) {
      serialChain *c = getChain(endPt->chainIndex);
      endPt->c = c;
      endPt->l = c->getLink(endPt->linkIndex);
      c->endPoints->addPtr(endPt);
    } else {
      endPt->c = NULL;
      endPt->l = mech->root;
    }
  } 

  return retval;
}

int configuration::init(void) {
  int i, j;
  int retval = 1;

  if (!instantiate()) {
    if (verboseLevel >= SO_ERRORS) {
      logError("configuration::init");
      logPrintf("  configuration::instantiate() failed.\n");
    }
    return 0;
  }

  identifySerialChains();
  identifyTools();

  for (i = 0; i < chains->n; i++) {
    serialChain *c = getChain(i);
    c->allocateForceVariables();
    for (j = 0; j < c->joints->n; j++) {
      joint *jt = c->getJoint(j);
      jointModule *jm = (jointModule *)(jt->mod);  
      jm->joints.addPtr(jt);
    }
  }

  mode = ALL;
  allocateCommands();
  allocateJacobian();

  if (mech->joints->n > 0) {
    for (i = 0; i < chains->n; i++) {
      serialChain *c = getChain(i);
      
      for (j = 0; j < c->joints->n; j++) {
	joint *jt = c->getJoint(j);
	if (jt->useLimits) jt->val = (jt->min + jt->max)/2.0;
	else jt->val = 0;
      }
    }
  }

  for (i = 0; i < modules->n; i++) {
    if (!getModule(i)->postInstantiationInit()) {
      if (verboseLevel >= SO_WARNINGS) {
	logWarning("configuration::init");
	logPrintf("%s::postInstantiationInit() returned 0 (module ref = %d)\n",
		  getModule(i)->className(), getModule(i)->ref);
      }
      retval = 0;
    }
  }

  /* kludge for now - some old simulations didn't have this */
  if (preventInitialPose) {
    updatePose();
    if (verboseLevel >= SO_WARNINGS) {
      logWarning("configuration::init");
      logPrintf("  ignoring initial joint poses\n");
    }
  } else {
    updateState(); 
  }

  for (i = 0; i < modules->n; i++) {
    module *m = getModule(i);
    if (m->hasDynamicConstraints()) {
      m->enforceConstraints();
      if (!constrainingModules) {
	constrainingModules = new ptrList(3);
      }
      constrainingModules->addPtr(m);
    }
  }
  updatePose(); 

  return retval;
}

void configuration::countDOFs(void) {
  int i;
  serialChain *c;

  if (endpointsCurrent) return;

  for (i = 0; i < blocks->n; i++) {
    delete getBlock(i);
  }
  blocks->clear();
  
  endpointDOFs = 6;

  outputDOFs = numEndPoints()*endpointDOFs;

  stateSize = 0;
  numDOFs = 0;

  int blockIndex = 0;
  int startCol = 0;

  if (baseIsMobile()) {
    // count base DOFs

    blockRec *baseBlock = new blockRec;
    baseBlock->c = NULL;
    baseBlock->width = getBase()->numDOF();
    baseBlock->startCol = 0;
    
    blocks->addPtr(baseBlock);
    numDOFs += getBase()->numDOF();
    stateSize += getBase()->stateSize();
    startCol += baseBlock->width;

    /*
    cout << "adding base: index = " << blockIndex;
    cout << "\n  startCol = " << baseBlock->startCol;
    cout << "\n  width = " << baseBlock->width;
    cout << "\n";
    */
    blockIndex++;

  }

  for (i = 0; i < numChains(); i++) {
    c = getChain(i);

    c->index = blockIndex;
    c->offset = startCol;
    c->stateOffset = stateSize;
    numDOFs += c->numDOF();
    stateSize += c->numDOF();
	  
    blockRec *block = new blockRec;
    block->c = c;
    block->startCol = startCol;
    block->width = c->numDOF();
    blocks->addPtr(block);

    blockIndex++;
    startCol += block->width;
  }
  endpointsCurrent = 1;
}

void configuration::allocateJacobian(void) {
  countDOFs();
  if (J && (J->nrows() != outputDOFs || J->ncols() != numDOFs)) {
    delete J;
    J = NULL;
  }

  if (!J) J = new matrix(outputDOFs, numDOFs);
}

void configuration::allocateCommands(void) {
  if (pos) return; // already allocated

  countDOFs();
  pos = new vector(numDOFs);
  vel = new vector(numDOFs);
  acc = new vector(numDOFs);

  if (numDOFs) {
    *pos = 0;
    *vel = 0;
    *acc = 0;
  }
}

void configuration::computeJacobian(void) {
  int pt, row;
  endPointRec *endPt;
  serialChain *c;

  if (!J || !endpointsCurrent) allocateJacobian();

  // loop over all points, filling in rows for each 
  row = 0;

  bzero(J->elem(), J->nrows()*J->ncols()*sizeof(double));

  for (pt = 0; pt < numEndPoints(); pt++) {
    endPt = getEndPoint(pt);

    // go up chain from tip to root
    for (c = endPt->c; c; c = c->parent) {
      if (c->joints->n < 1) continue;
      
      // compute Jacobian
      c->computeJacobian(*J, endPt->l, endPt->xworld, row, 1);
    }

    // if base is mobile, add block for base
    if (base->isBase() && !base->isFixed()) {
      if (mode != CHAINS_ONLY) {
	baseModule *b = (baseModule *)base;
	if (!b->J) b->allocateJacobian();

	// compute Jacobian	
	b->computeJacobian(*b->J, endPt->l, endPt->xworld, 1);

	//cout << "base jacobian: " << *b->J << "\n\n";

	// put base's Jacobian into master Jacobian
	putBlockIntoJacobian(*J, *(b->J), row, getBlock(0)->startCol);
      } else {
	// moving chains only, so need to zero the base's block
	clearBlockInJacobian(*J, row, getBlock(0)->startCol,
			     6, getBlock(0)->width);
      }
    } 

    // move to next row for next endpoint
    row += endpointDOFs;
  }
}

void configuration::computeJacobian(matrix &Jc, serialChain *c,
				    link *l, const triple &xlink, 
				    int includeRotations) {
  triple xworld = l->T(xlink);

  Jc = 0;

  // go up chain from tip to root
  for (; c; c = c->parent) {
    if (c->joints->n < 1) continue;
      
    // compute Jacobian
    c->computeJacobian(Jc, l, xworld, 0, includeRotations); 
  }

  // if base is mobile, add block for base
  if (base->isBase() && !base->isFixed()) {
    if (mode != CHAINS_ONLY) {
      baseModule *b = (baseModule *)base;

      // compute Jacobian	
      b->computeJacobian(Jc, l, xworld, includeRotations);
    } else {
      // moving chains only, so need to zero the base's block
      Jc.clearBlock(0, 0, includeRotations ? 6 : 3, 
		    getBlock(0)->width);
    }
  }
}

void configuration::computeLimitGradient(vector &v) const {
  int i;

  for (i = 0; i < numBlocks(); i++) {
    const blockRec *b = getBlock(i);
    if (b->c) b->c->computeLimitGradient(v, b->startCol);
    else ((baseModule *)base)->computeLimitGradient(v, b->startCol); 
  }
}


void configuration::differentialMove(vector &cmd, double dt) {
  int i;
  static triple *oldx = NULL;
  static quaternion *oldq = NULL;
  static int lastNumEndPts = 0;
  triple x, omega;
  quaternion q;
  
  if (trackEndpointChanges) {
    if (lastNumEndPts < numEndPoints()) {
      if (oldx) delete oldx;
      if (oldq) delete oldq;
      oldx = NULL;
      oldq = NULL;
      lastNumEndPts = numEndPoints();

      if (numEndPoints() > 0) {
	oldx = new triple[numEndPoints()];
	oldq = new quaternion[numEndPoints()];
      }
    }

    for (i = 0; i < numEndPoints(); i++) {
      oldx[i] = getEndPoint(i)->xworld;
      oldq[i] = getEndPoint(i)->qworld;
    }
  }

  for (i = 0; i < numBlocks(); i++) {
    blockRec *b = getBlock(i);
    if (b->c) {
      if (mode != BASE_ONLY) b->c->differentialMove(cmd, dt, b->startCol);
    } else {
      if (mode != CHAINS_ONLY) {
	((baseModule *)base)->differentialMove(cmd, dt, b->startCol);
      }
    }
  }
  updatePose();

  if (trackEndpointChanges) {
    dposition = dorientation = 0;
    for (i = 0; i < numEndPoints(); i++) {
      dposition += abs(getEndPoint(i)->xworld-oldx[i]);
      dorientation += abs(computeOmega(oldq[i], getEndPoint(i)->qworld, 1.0));
    }
  }
}

void configuration::getCostVector(vector &v) const {
  if (v.size() != numDOFs) v.resize(numDOFs);

  for (int i = 0; i < numBlocks(); i++) {
    const blockRec *b = getBlock(i);
    if (b->c) {
      for (int j = 0; j < b->width; j++) {
	v(j + b->startCol) = b->c->cost(j);
      }
    } else {
      for (int j = 0; j < b->width; j++) {
	v(j + b->startCol) = getBase()->cost;
      }
    }
  }
}

void configuration::getMaxVelocityVector(vector &v) const {
  if (v.size() != numDOFs) v.resize(numDOFs);

  for (int i = 0; i < numBlocks(); i++) {
    const blockRec *b = getBlock(i);
    if (b->c) {
      for (int j = 0; j < b->width; j++) {
	v(j + b->startCol) = b->c->maxVel(j);
      }
    } else {
      for (int j = 0; j < b->width; j++) {
	v(j + b->startCol) = getBase()->maxVel(j);
      }
    }
  }
}

#if 0
void configuration::setJointVector(vector &pos) {
  int i;
  int offset;

  for (i = 0; i < numBlocks(); i++) {
    blockRec *b = getBlock(i);
    if (b->c) b->c->setJointVector(pos, b->startCol);
  }
}

void configuration::getJointVector(vector &pos) {
  int i;
  int offset;

  if (pos.size() != numDOFs) pos.resize(numDOFs);

  for (i = 0; i < numBlocks(); i++) {
    blockRec *b = getBlock(i);
    if (b->c) b->c->getJointVector(pos, b->startCol);
  }
}
#endif

double configuration::computeMass(void) const {
  double mass = 0;
  int i;

  for (i = 0; i < mech->links->n; i++) {
    mass += mech->getLink(i)->mass;
  }

  return mass;
}

double configuration::computeEnergyStability(void) const {
  triple r;
  triple cg, ug, edge;
  triple sv,             // vector from stable point to vertex of spt. poly
    sc,                  // vector from stable point to cg
    sr;                  // radial vector from stable point to edge of poly
  triple scr;
  double m, e, min;
  baseModule *b;
  int i;

  if (!base->isBase() || !((baseModule *)base)->isPlanar()) return 0; 

  ug = gravity/abs(gravity);

  computeCG(m, cg);

  b = (baseModule *)base;
  b->computeSupportPolygon();

  // find edge of support polygon closest to cg, and put radial vector
  // from edge to cg in r
  //cout << "support pts: " << endl;
  for (i = 0; i < b->numSupportPts; i++) {
    //cout << "  " << i << "  "<< b->supportPts[i].xworld << endl;
    if (i == b->numSupportPts-1) {
      edge = b->supportPts[0].xworld - b->supportPts[i].xworld;
    } else {
      edge = b->supportPts[i+1].xworld - b->supportPts[i].xworld;
    }
    triple v = cg - b->supportPts[i].xworld;
    //cout << "      v: " << v << endl;

    // normalize the edge vector
    edge /= abs(edge);

    // subtract off component of v in edge's direction; this gives a vector
    // from the cg to the edge, which is normal to the edge.  Do the same
    // for sv, the vector from a known stable point to supportPt[i]
    r = v - (v * edge)*edge;

    // find component of r in the direction opposite of gravity - this is
    // the cg's height above the support polygon
    double h = -(r*ug);
  
    // h is the height of the cg above the support polygon;
    // abs(r) is the distance fron the cg to the edge of the polygon
    // and is therefore the radius of the arc the cg travels as
    // the machine rotates about the edge.  at the boundary between 
    // stability and instability, the cg will be at height r directly
    // above the edge; thus, the energy require to unstabilize the 
    // machine is equal to the energy required to move the cg from height
    // h to height r, or m*abs(g)*(abs(r)-h)

    e = m*abs(gravity)*(abs(r) - h);

    //
    // figure out if the point is inside the support polygon.
    //

    // first, compute vector from vertex of polygon to a known stable point
    sv =  b->supportPts[i].xworld - b->stablePt.xworld;
    sc =  cg - b->stablePt.xworld;

    // remove component of sv in edge's direction, yielding a radial vector
    sr = sv - (sv * edge)*edge;
    scr = sc - (sc * edge)*edge;

    // remove components parallel to gravity
    sr = sr - (sr * ug)*ug;
    scr = scr - (scr * ug)*ug;

    // normalize sr (recording the length) and see if projection of scr
    // onto sr is greater than the length.  if so, the cg is outside the
    // support polygon
    double len = abs(sr);
    sr /= len;
    if (scr * sr > len) {
      // pt is outside the polygon
      e = -e;
    }

    if (i == 0 || e < min) min = e;
  }

  return min;
}

void configuration::setMotionMode(motionMode m) {
  mode = m;
  if (!J) allocateJacobian();
}

void configuration::setChainCost(double c) {
  int i, j;

  if (c < 1.0) c = 1.0;

  for (i = 0; i < numChains(); i++) {
    serialChain *ch = getChain(i);
    for (j = 0; j < ch->numJoints(); j++) {
      ch->cost(j) = c;
    }
  }
}

void configuration::setBaseCost(double c) {
  if (c < 1.0) c = 1.0;
  if (base->isBase()) {
    ((baseModule *)base)->cost = c;
  }
}

void configuration::computeTorques(void) {
  int i;
  serialChain *c;
  triple baseAcceleration = -gravity;
  triple baseOmega = 0;
  triple baseOmegaDot = 0;

  // 
  // clear force accumulators in chains 
  //
  for (i = 0; i < chains->n; i++) {
    c = getChain(i);
    c->clearForceAccumulators();
  }
  
  // 
  // do recursive computed torque method on each chain connected to base
  //
  for (i = 0; i < chains->n; i++) {
    c = getChain(i);
    if (!c->parent) {
      c->computeTorque(baseAcceleration, baseOmega, baseOmegaDot);
    }
  }
}

double configuration::checkInternalForces(void) {
  double sum = 0;

  for (int i = 0; i < chains->n; i++) {
    sum += getChain(i)->checkInternalForces();
  }

  return sum;
}

int configuration::computeDeflections(void) {
  int retval = 1;
  double cdist, cang;
  linearDeflection = angularDeflection = 0;

  for (int i = 0; i < chains->n; i++) {
    serialChain *c = getChain(i);
    if (!c->parent) retval &= c->computeEndpointDeflections(cdist, cang);
    linearDeflection += fabs(cdist);
    angularDeflection += fabs(cang);
  }

  if (!retval) {
    logError("configuration::computeDeflections");
    logPrintf("  one or more serial chains failed to compute deflections\n");
  }

  return retval;
}

int operator==(const configuration &cfg1, const configuration &cfg2) {
  int i, j;

  if (cfg1.numPrototypes() != cfg2.numPrototypes() ||
      cfg1.numTaskParams() != cfg2.numTaskParams()) return 0;

  for (i = 0; i < cfg1.numPrototypes(); i++) {
    const module *m1 = cfg1.getPrototype(i);
    const module *m2 = cfg2.getPrototype(i);
    
    // module comparison only checks type & params, not attachments
    if (*m1 != *m2) return 0;
    if (m1->numAttachments() != m2->numAttachments()) return 0;

    for (j = 0; j < m1->numAttachments(); j++) {
      const attachment *att1 = m1->getAttachment(j);
      const attachment *att2 = m2->getAttachment(j);

      if (*att1 != *att2) return 0;
    }
  }

  for (i = 0; i < cfg1.numTaskParams(); i++) {
    if (*cfg1.getTaskParam(i) != *cfg2.getTaskParam(i)) return 0;
  }

  return 1;
}


////////////////////////////////////////////////////////////////////// 
//
//
//
////////////////////////////////////////////////////////////////////// 
int configuration::updateState(void) {
  int i, retval = 1;

  if (!dynamicsDirty) dynamicsDirty = 1; // if already -1, leave it

  if (base->isBase()) {
    retval = getBase()->updateCfgVarsFromBase();
  }
  for (i = 0; i < chains->n; i++) {
    getChain(i)->updateCfgVarsFromJoints();
  }

  return retval;
}


////////////////////////////////////////////////////////////////////// 
//
// assumes cfg->pos, cfg->vel are updated
//
////////////////////////////////////////////////////////////////////// 
void configuration::getState(double *state, int includeVel) {
  int offset = 0, stateOffset = 0, len = stateSize;
  double *stateDot = state+stateSize;

  if (baseIsMobile()) {
    // if we're getting the base's velocity, we need to 
    // pass it the offset of the velocity information (i.e. stateSize)
    getBase()->getState(state, includeVel ? stateSize : -1);
    offset = getBase()->numDOF();
    stateOffset = getBase()->stateSize();
    len -= stateOffset;
  }  
  bcopy(&(*pos)(offset), state+stateOffset, len*sizeof(double));
  if (includeVel) {
    bcopy(&(*vel)(offset), stateDot+stateOffset, len*sizeof(double));
  }
}

////////////////////////////////////////////////////////////////////// 
//
//
//
////////////////////////////////////////////////////////////////////// 
int configuration::integrateStateDot(vector &state, const vector &dstate,
				     double dt) {
  int retval = 1;
  int offset = 0;
  double halfDtSq = 0.5*dt*dt;
  halfDtSq = 0;
  if (baseIsMobile()) {
    retval = getBase()->integrateStateDot(&state(0), &dstate(0), dt, 
					  stateSize);
    offset = getBase()->stateSize();
  }

  // the base has integrated the values for state[0..offset-1]
  // and state[statesize..statesize+offset-1]; now, do the rest
  for (int i = offset; i < stateSize; i++) {
    state(i) += dstate(i)*dt + dstate(i+stateSize)*halfDtSq;
    state(i+stateSize) += dstate(i+stateSize)*dt;
  }

  return retval;
}

void printState(configuration *cfg, int digits) {
  int i, j;
  char fmt[60];

  if (cfg->baseIsMobile()) {
    link *base = cfg->getBase()->root;
    logPrintf("base:\n  ");
    VPRINT_TRIPLE(base->x, digits); 
    sprintf(fmt, "  base->Q: %%.%df %%.%df %%.%df %%.%df\n  ", digits, digits, digits, digits);
    logPrintf(fmt, base->Q.r, base->Q.i, base->Q.j, base->Q.k);
    VPRINT_TRIPLE(base->v, digits); logPrintf("  "); 
    VPRINT_TRIPLE(base->omega, digits); 
  }

  for (i = 0; i < cfg->numChains(); i++) {
    serialChain *c = cfg->getChain(i);
    logPrintf("\n\n---------------------------\n");
    logPrintf("chain %d  <%p>:\n", i, c);
    logPrintf("  joints: %d\n", c->numJoints());
    logPrintf("  offset = %d\n", c->offset);
    if (c->parent) {
      logPrintf("  parent = %d  <%p>\n", c->parent->index, c->parent);
    } else {
      logPrintf("  parent = NIL\n");
    }
    logPrintf("  children: ");
    if (c->children->n > 0) {
      for (j = 0; j < c->children->n; j++) {
	logPrintf("%d  ", c->getChild(j)->index);
      }
      logPrintf("\n");
    } else {
      logPrintf(" (none)\n");
    }

    for (j = 0; j < c->links->n; j++) {
      link *l = c->getLink(j);
      logPrintf("  link %d:\n    ", j);
      VPRINT_TRIPLE(l->x, digits); 
      sprintf(fmt, "    l->Q: %%.%df %%.%df %%.%df %%.%df\n    ", digits, digits, digits, digits);
      logPrintf(fmt, l->Q.r, l->Q.i, l->Q.j, l->Q.k);
      VPRINT_TRIPLE(l->v, digits); logPrintf("    ");
      VPRINT_TRIPLE(l->omega, digits); 

      joint *jt;
      if (j < c->joints->n) {
	jt = c->getJoint(j);
	logPrintf("  joint %d:\n", j);  
	logPrintf("    pos: ");  printTriple(jt->pos, digits);
	logPrintf("\n    axis: ");  printTriple(jt->axis, digits);

	sprintf(fmt, "\n    val:  %%.%df\n", digits);
	logPrintf(fmt, jt->val);
	sprintf(fmt, "    dval: %%.%df\n", digits);
	logPrintf(fmt, jt->dval);
      }
      
    }
  }
}

int configuration::allocateLock(void) {
  if (!locked) {
    locked = new int[numDOFs];
    bzero(locked, numDOFs*sizeof(int));
    return 1;
  }
  return 0;
}

int configuration::clearLock(void) {
  if (!locked) return 0;
  delete [] locked;
  locked = NULL;
  return 1;
}

int configuration::setLockFromEndpoint(endPointRec *endPt, int val, 
				       int recurse) {
  if (val && !locked) {
    allocateLock();
  }

  if (!endPt->c) return 0;
  endPt->c->setChainLock(val, recurse);

  if (!val) {
    int i;
    for (i = 0; i < numDOFs; i++) {
      if (locked) break;
    }
    if (i == numDOFs) {
      delete [] locked;
      locked = NULL;
    }
  }

  return 1;
}

int configuration::setLockFromEndpoint(int endPtIdx, int val, int recurse) {
  if (endPtIdx < 0 || endPtIdx >= endPoints->n) return 0;
  endPointRec *endPt = getEndPoint(endPtIdx);

  return setLockFromEndpoint(endPt, val, recurse);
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

void configuration::saveSignState(void) {
  int i;

  for (i = 0; i < modules->n; i++) {
    getModule(i)->saveSignState();
  }
}

int configuration::checkSignChanges(void) {
  int i;

  if (addDynamicJointFriction) {
    // for now, only check for sign when we're using dynamic
    // joint friction
    for (i = 0; i < modules->n; i++) {
      if (getModule(i)->checkSignChanges()) return 1;
    }
  }
  return 0;
}

int configuration::initComponents(void) {
  int i;
  int retval = 1;

  for (i = 0; i < cfgComponents->n; i++) {
    if (!getComponent(i)->init()) {
      logError("configuration::initComponents");
      logPrintf("  %s::init failed for cfgComponent %d\n",
		getComponent(i)->className(), i);
      retval = 0;
    }
  }

  return retval;
}

int configuration::updateComponents(int &violated) {
  int i;
  int retval = 1;
  int cviolated;

  violated = 0;
  
  for (i = 0; i < cfgComponents->n; i++) {
    cfgComponent *c = getComponent(i);
    if (c->active) retval &= c->update(cviolated);
    if (cviolated < 0) {
      violated = -1;
    } else if (cviolated > 0) violated = 1;
  }

  if (!retval) {
    logError("configuration::updateComponents");
    logPrintf("  %s::update failed for cfgComponent %d\n",
	      getComponent(i)->className(), i);
    retval = 0;
  }

  return retval;
}

int configuration::computeLinkVelocities(void) {
  int i;
  int retval = 1;

  for (i = 0; i < numChains(); i++) {
    if (!getChain(i)->parent) {
      retval &= getChain(i)->computeLinkVelocities();
    }
  }
  if (!retval) {
    logError("configuration::computeLinkVelocities");
    logPrintf("  serialChain::computeLinkVelocities() failed\n");
  }

  return retval;
}
