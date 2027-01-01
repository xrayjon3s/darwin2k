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
//   $Id: configuration.cxx,v 1.3 2002/02/05 04:02:39 xrayjones Exp $
//
// Change history:
//   $Log: configuration.cxx,v $
//   Revision 1.3  2002/02/05 04:02:39  xrayjones
//   Preparing for 0.90 release
//
//   Revision 1.2  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.45  2002/01/28 22:37:55  xrayjones
//   Working on core dump related to payloads
//
//   Revision 1.44  2002/01/28 06:24:11  xrayjones
//   More fixes for free-flyer demo
//
//   Revision 1.43  2002/01/28 03:44:54  xrayjones
//   Working on getting ff code working again
//
//   Revision 1.42  2002/01/27 06:38:34  xrayjones
//   Lots of changes for multi-cfg stuff
//
//   Revision 1.41  2002/01/25 23:27:10  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.40  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//////////////////////////////////////////////////////////////////////

#include <algorithm>
#include <d2kLocal.h>
#include <configuration.h>
#include <payload.h>
#include <cfgComponent.h>

DEFINE_CLASS_ID(cfgLimiter);
DEFINE_CLASS_ID(cfgComponent);

thread_local int configuration::verboseLevel = SO_WARNINGS;

configuration::configuration(void) {
  baseType = baseModule::FIXED_BASE;
  base = NULL;
  endpointsCurrent = 0;

  J = NULL;
  mech = NULL;
  id = 0;
  computeLockedTorques = 0;
  mode = ALL;

  verboseLevel = cfgVerboseLevel;
}

configuration::configuration(const configuration &cfg) {
  label = cfg.label;

  base = NULL;
  endpointsCurrent = 0;

  J = NULL;
  mech = NULL;
  id = 0;
  computeLockedTorques = 0;
  mode = ALL;

  // just copy the prototypes; let the user call init() if necessary.
  // note that cfgComponents are not duplicated, as they aren't allocated
  // by the configuration itself but rather by the modules or other
  // objects
  int i;
  for (i = 0; i < cfg.numPrototypes(); i++) {
    module *proto = (module *)(cfg.getPrototype(i)->copy());
    proto->cfg = this;
    prototypes.emplace_back(proto);
  }

  if (cfg.taskParams) {
    taskParams = std::make_unique<std::vector<std::unique_ptr<param>>>();
    for (i = 0; i < isize(*cfg.taskParams); i++) {
      taskParams->emplace_back(new param(*cfg.getTaskParam(i)));
    }
  }
}

configuration::~configuration(void) {
  int i;

  if (mech && mech->ds) ownedMech = mech->ds->removeMechanism(mech);
  ownedMech.reset();
  mech = NULL;

  blocks.clear();

  endPoints.clear();

  chains.clear();

  modules.clear();

  prototypes.clear();

  for (i = 0; i < numComponents(); i++) {
    cfgComponent *c = getComponent(i);
    logWarning("configuration::~configuration");
    logPrintf("cfgComponent %d (%s, label = %s)\n was not removed\n",
              c ? c->className() : "(nil)", c && c->label ? c->label : "(nil)");
    logPrintf("  from configuration's list by its creator.\n");
    logPrintf("  This may be a memory leak.\n");
  }
}

static bool jointSortFunc(const joint *jt1, const joint *jt2) {
  return jt1->ownerIdx < jt2->ownerIdx;
}

int configuration::instantiate(void) {
  int i, j;

  if (isize(prototypes) < 1) {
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

  if (base->isBase()) {
    baseType = getBase()->baseType;
  } else
    baseType = baseModule::FIXED_BASE;

  for (j = 0; j < base->as->numParts(); j++) {
    base->as->getPart(j)->owner = base;
  }

  // merge all module assemblies into one
  for (i = 1; i < isize(modules); i++) {
    module *m = getModule(i);

    for (j = 0; j < m->as->numParts(); j++) {
      m->as->getPart(j)->owner = m;
    }
    base->as->merge(m->as.get());
    m->as.reset();
  }

  mechanism::baseMotionType mechBaseType = mechanism::FIXED_BASE;

  if (baseType == baseModule::FREE_BASE)
    mechBaseType = mechanism::FREE_BASE;
  else if (baseType == baseModule::PLANAR_BASE) {
    mechBaseType = mechanism::PLANAR_BASE;
  }

  ownedMech =
      assembly::connectParts(std::move(base->as), mechBaseType, verboseLevel);
  mech = ownedMech.get();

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
  } else
    newRoot = mech->as->root->l;

  mech->setRoot(newRoot);

  if (!mech) {
    if (verboseLevel >= SO_ERRORS) {
      logError("configuration::instantiate");
      logPrintf("  Unable to create mechanism.\n");
    }
    return 0;
  }

  return 1;
}

// convention: tool on link l is identified with serial chain that
// has the highest index for l
int configuration::findLinkIndices(link *l, int &chainIndex, int &linkIndex) {
  int highestLinkIndex = -1;
  int goodChainIndex = -1;

  for (chainIndex = 0; chainIndex < numChains(); chainIndex++) {
    serialChain *c = getChain(chainIndex);

    for (linkIndex = c->numLinks() - 1; linkIndex >= 0; linkIndex--) {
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

void configuration::identifySerialChains(link *child, joint *jt,
                                         serialChain *chain) {
  int i;

  if (!child) {
    // initially, child is NULL so set to root link
    child = mech->root;
    jt = NULL;
    chain = NULL;
  }

  if (jt) {
    chain->numDOFs += jt->dim();
    chain->joints.push_back(jt);
    chain->links.push_back(child);
  }  // else this is the first link of the robot; no chain yet, so do nothing

  for (i = 0; i < isize(child->children); i++) {
    link *c = child->getChild(i);
    joint *j2 = c->parentJoint;

    if (isize(child->children) >= 2 || !chain) {
      // need to create new serial chain and recurse
      serialChain *chain2 = new serialChain(this);
      chains.emplace_back(chain2);
      chain2->parent = chain;
      chain2->links.push_back(child);  // start it off
      if (chain) {
        chain->children.push_back(chain2);
      }
      identifySerialChains(c, j2, chain2);
    } else {
      // recurse w/ current chain
      identifySerialChains(c, j2, chain);
    }
  }

  if (isize(chains) == 0) {
    // no serial chains found; just the base
    chain = new serialChain(this);
    chain->parent = NULL;
    chain->links.push_back(mech->root);
    chains.emplace_back(chain);
  }
}

void configuration::addEndpoint(toolModule *tool) {
  endPointRec *newPt = new endPointRec;

  newPt->userData = NULL;
  newPt->tool = tool;
  newPt->chainIndex = newPt->linkIndex = -1;
  newPt->l = NULL;
  newPt->c = NULL;
  newPt->tipForce = newPt->tipTorque = 0;
  newPt->pl = NULL;
  newPt->usePayload = 0;
  newPt->useAppliedForce = 0;
  newPt->rowOffset = isize(endPoints) * 6;
  newPt->plConstraint = NULL;

  endPoints.emplace_back(newPt);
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
      c->endPoints.push_back(endPt);
    } else {
      endPt->c = NULL;
      endPt->l = mech->root;
    }
  }

  return retval;
}

int configuration::init(dynamicSystem *ds) {
  int i, j, offset;
  int retval = 1;

  if (!instantiate()) {
    if (verboseLevel >= SO_ERRORS) {
      logError("configuration::init");
      logPrintf("  configuration::instantiate() failed.\n");
    }
    return 0;
  }

  // The columns of the Jacobian follow the chains, and the mechanism's state
  // follows its joints, so both need the same order.  They differ if the root
  // isn't the first link, as for a virtualBase.
  identifySerialChains();
  std::vector<joint *> chainJoints;
  for (i = 0; i < numChains(); i++) {
    const std::vector<joint *> &jts = getChain(i)->joints;
    chainJoints.insert(chainJoints.end(), jts.begin(), jts.end());
  }
  mech->setJointOrder(chainJoints);

  if (!addDynamicJointFriction) {
    for (i = 0; i < mech->numJoints(); i++) {
      mech->getJoint(i)->dryFriction = 0;
      mech->getJoint(i)->viscousFriction = 0;
    }
  }

  // build the DOF-to-joint mapping
  for (i = 0; i < mech->rootDOFs; i++) {
    dofToJoint.push_back(NULL);
  }
  for (i = 0; i < mech->numJoints(); i++) {
    joint *jt = mech->getJoint(i);
    if (jt->owner && IS_OF_TYPE(jt->owner, dofModule, 1)) {
      dofModule *dmod = (dofModule *)(jt->owner);
      dmod->joints.push_back(jt);
    }

    for (j = 0; j < jt->dim(); j++) {
      dofToJoint.push_back(jt);
      if (jt->useLimits(j)) {
        jt->pos(j) = (jt->min(j) + jt->max(j)) / 2;
      }
    }
  }

  for (i = 0; i < numModules(); i++) {
    if (!IS_OF_TYPE(getModule(i), dofModule, 1)) continue;
    dofModule *dmod = (dofModule *)getModule(i);
    std::stable_sort(dmod->joints.begin(), dmod->joints.end(), jointSortFunc);
  }

  if (isize(dofToJoint) != mech->numDOFs) {
    logError("configuration::init");
    logPrintf("  inconsistent DOF-to-joint mapping: mech has %d DOFs,\n",
              mech->numDOFs);
    logPrintf("  but dofToJoint only has %d entries.\n", isize(dofToJoint));
    return 0;
  }

  numDOFs = mech->numDOFs;
  // keep our own copies of the mechanism's lists links and joints, since
  // the mechanism may later join or split and we want to keep track
  // of things
  for (i = 0; i < mech->numJoints(); i++) {
    joints.push_back(mech->getJoint(i));
  }
  for (i = 0; i < mech->numLinks(); i++) {
    links.push_back(mech->getLink(i));
  }

  identifyTools();

  for (i = 0; i < isize(chains); i++) {
    serialChain *c = getChain(i);
    c->allocateForceVariables();
  }

  mode = ALL;
  allocateCommands();
  allocateJacobian();

  if (!ds) {
    logError("configuration::init");
    logPrintf("  dynamicSystem is NULL.\n");
    return 0;
  }
  if (!ds->addMechanism(std::move(ownedMech))) {
    logError("configuration::init");
    logPrintf("  failed to add mechanism to dynamicSystem.\n");
    return 0;
  }

  for (i = 0; i < isize(modules); i++) {
    if (!getModule(i)->postInstantiationInit()) {
      if (verboseLevel >= SO_WARNINGS) {
        logWarning("configuration::init");
        logPrintf("%s::postInstantiationInit() returned 0 (module ref = %d)\n",
                  getModule(i)->className(), getModule(i)->ref);
      }
      retval = 0;
    }
  }

  // this emulates a bug in some old simulations, in which the joint
  // poses set by postInstantiationInit() were ignored
  if (preventInitialPose) {
    if (verboseLevel >= SO_INFO) {
      logWarning("configuration::init");
      logPrintf("  ignoring initial joint poses\n");
    }

    for (i = 0; i < mech->numJoints(); i++) {
      mech->getJoint(i)->pos = 0;
    }
  }
  mech->setPoseFromJoints();
  updateStateFromMech();

  for (i = 0; i < isize(modules); i++) {
    module *m = getModule(i);
    if (m->hasDynamicConstraints()) {
      if (!m->enforceConstraints()) {
        logError("configuration::init");
        logPrintf("  module %d (%s)->enforceConstraints() failed\n", i,
                  m->className());
        retval = 0;
      }
      if (!m->addDynamicConstraints()) {
        logError("configuration::init");
        logPrintf("  module %d (%s)->addDynamicConstraints() failed\n", i,
                  m->className());
        retval = 0;
      }
      if (!constrainingModules) {
        constrainingModules = std::make_unique<std::vector<module *>>();
      }
      constrainingModules->push_back(m);
    }
  }
  updatePose();

  auto limiter = std::make_unique<cfgLimiter>(this);
  limiter->verboseLevel = SO_WARNINGS;

  if (!ds->addObject(std::move(limiter))) {
    logError("configuration::init");
    logPrintf("  failed to create & add cfgLimiter\n");
    retval = 0;
  }

  if (addJointLimitConstraints) {
    if (!addJointConstraints(mech)) {
      logError("configuration::init");
      logPrintf("  failed to add joint constraints\n");
      retval = 0;
    }
  }
  if (addStaticJointFriction && !addJointStiction(mech)) {
    logError("configuration::init");
    logPrintf("  failed to add static friction\n");
    retval = 0;
  }

  return retval;
}

void configuration::countDOFs(void) {
  int i;
  serialChain *c;

  if (endpointsCurrent) return;

  blocks.clear();

  endpointDOFs = 6;

  outputDOFs = numEndPoints() * endpointDOFs;

  int blockIndex = 0;
  int startCol = 0;

  if (baseIsMobile()) {
    // count base DOFs

    blockRec *baseBlock = new blockRec;
    baseBlock->c = NULL;
    baseBlock->width = getBase()->numDOF();
    baseBlock->startCol = 0;

    blocks.emplace_back(baseBlock);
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

    blockRec *block = new blockRec;
    block->c = c;
    block->startCol = startCol;
    block->width = c->numDOFs;
    blocks.emplace_back(block);

    blockIndex++;
    startCol += block->width;
  }
  endpointsCurrent = 1;
}

void configuration::allocateJacobian(void) {
  countDOFs();
  if (J && (J->nrows() != outputDOFs || J->ncols() != mech->numDOFs)) {
    J.reset();
  }

  if (!J) J = std::make_unique<matrix>(outputDOFs, mech->numDOFs);
}

void configuration::allocateCommands(void) {
  countDOFs();
  if (vel.size() != mech->numDOFs) {
    vel.resize(mech->numDOFs);
  }
  if (pos.size() != mech->numDOFs) {
    pos.resize(mech->numDOFs);
  }
}

int configuration::computeJacobian(void) {
  int pt, row;
  endPointRec *endPt;
  serialChain *c;

  if (!J || !endpointsCurrent) allocateJacobian();

  // loop over all points, filling in rows for each
  row = 0;

  *J = 0;

  for (pt = 0; pt < numEndPoints(); pt++) {
    endPt = getEndPoint(pt);

    // go up chain from tip to root
    for (c = endPt->c; c; c = c->parent) {
      if (isize(c->joints) < 1) continue;

      // compute Jacobian
      if (!c->computeJacobian(*J, endPt->l, endPt->xworld, row, 1)) {
        logError("configuration::computeJacobian");
        logPrintf("  serialChain::computeJacobian failed\n");
        return 0;
      }
    }

    // if base is mobile, add block for base
    if (baseIsMobile()) {
      if (mode != CHAINS_ONLY) {
        baseModule *b = (baseModule *)base;
        if (!b->J) b->allocateJacobian();

        // compute Jacobian
        b->computeJacobian(*b->J, endPt->l, endPt->xworld, 1);

        // cout << "base jacobian: " << *b->J << "\n\n";

        // put base's Jacobian into master Jacobian
        putBlockIntoJacobian(*J, *(b->J), row, getBlock(0)->startCol);
      } else {
        // moving chains only, so need to zero the base's block
        clearBlockInJacobian(*J, row, getBlock(0)->startCol, 6,
                             getBlock(0)->width);
      }
    }

    // move to next row for next endpoint
    row += endpointDOFs;
  }

  return 1;
}

int configuration::computeJacobian(matrix &Jc, serialChain *c, link *l,
                                   const triple &xlink, int includeRotations) {
  if (!includeRotations) {
    logError("configuration::computeJacobian");
    logPrintf("  includeRotations = 0 is currently disabled.\n");
    return 0;
  }

  triple xworld = l->T(xlink);

  Jc = 0;

  // go up chain from tip to root
  for (; c; c = c->parent) {
    if (isize(c->joints) < 1) continue;

    // compute Jacobian
    if (!c->computeJacobian(Jc, l, xworld, 0, includeRotations)) {
      logError("configuration::computeJacobian");
      logPrintf("  serialChain::computeJacobian failed\n");
      return 0;
    }
  }

  // if base is mobile, add block for base
  if (baseIsMobile()) {
    if (mode != CHAINS_ONLY) {
      baseModule *b = (baseModule *)base;

      // compute Jacobian
      if (!b->computeJacobian(Jc, l, xworld, includeRotations)) {
        logError("configuration::computeJacobian");
        logPrintf("  baseModule::computeJacobian failed\n");
        return 0;
      }
    } else {
      // moving chains only, so need to zero the base's block
      Jc.clearBlock(0, 0, includeRotations ? 6 : 3, getBlock(0)->width);
    }
  }

  return 1;
}

void configuration::computeLimitGradient(vector &v) const {
  v = 0;
  for (int i = 0; i < numBlocks(); i++) {
    const blockRec *b = getBlock(i);
    if (b->c)
      b->c->computeLimitGradient(v, b->startCol);
    else
      ((baseModule *)base)->computeLimitGradient(v, b->startCol);
  }
}

void configuration::getCostVector(vector &v) const {
  if (v.size() != mech->numDOFs) v.resize(mech->numDOFs);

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

void configuration::getMaxVelocityVector(vector &v) {
  if (v.size() != numDOFs) v.resize(numDOFs);

  for (int i = 0; i < numDOFs;) {
    joint *jt = getJointByDOF(i);

    if (jt) {
      for (int j = 0; j < jt->dim(); j++, i++) {
        v(i) = maxVel(jt, j);
      }
    } else {
      if (baseIsMobile())
        v(i) = getBase()->maxVel(NULL, i);
      else
        v(i) = 0;
      i++;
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

  if (pos.size() != mech->numDOFs) pos.resize(mech->numDOFs);

  for (i = 0; i < numBlocks(); i++) {
    blockRec *b = getBlock(i);
    if (b->c) b->c->getJointVector(pos, b->startCol);
  }
}
#endif

double configuration::computeMass(void) const {
  double mass = 0;
  int i;

  for (i = 0; i < mech->numLinks(); i++) {
    mass += mech->getLink(i)->mass;
  }

  return mass;
}

double configuration::computeEnergyStability(const triple &gravity) const {
  triple r;
  triple cg, ug, edge;
  triple sv,  // vector from stable point to vertex of spt. poly
      sc,     // vector from stable point to cg
      sr;     // radial vector from stable point to edge of poly
  triple scr;
  double m, e, min;
  baseModule *b;
  int i;

  if (!baseIsMobile()) return 0;

  ug = gravity / abs(gravity);

  computeCG(m, cg);

  b = (baseModule *)base;
  b->computeSupportPolygon();

  // find edge of support polygon closest to cg, and put radial vector
  // from edge to cg in r
  // cout << "support pts: " << endl;
  for (i = 0; i < isize(b->supportPts); i++) {
    // cout << "  " << i << "  "<< b->supportPts[i].xworld << endl;
    if (i == isize(b->supportPts) - 1) {
      edge = b->supportPts[0].xworld - b->supportPts[i].xworld;
    } else {
      edge = b->supportPts[i + 1].xworld - b->supportPts[i].xworld;
    }
    triple v = cg - b->supportPts[i].xworld;
    // cout << "      v: " << v << endl;

    // normalize the edge vector
    edge /= abs(edge);

    // subtract off component of v in edge's direction; this gives a vector
    // from the cg to the edge, which is normal to the edge.  Do the same
    // for sv, the vector from a known stable point to supportPt[i]
    r = v - (v * edge) * edge;

    // find component of r in the direction opposite of gravity - this is
    // the cg's height above the support polygon
    double h = -(r * ug);

    // h is the height of the cg above the support polygon;
    // abs(r) is the distance fron the cg to the edge of the polygon
    // and is therefore the radius of the arc the cg travels as
    // the machine rotates about the edge.  at the boundary between
    // stability and instability, the cg will be at height r directly
    // above the edge; thus, the energy require to unstabilize the
    // machine is equal to the energy required to move the cg from height
    // h to height r, or m*abs(g)*(abs(r)-h)

    e = m * abs(gravity) * (abs(r) - h);

    //
    // figure out if the point is inside the support polygon.
    //

    // first, compute vector from vertex of polygon to a known stable point
    sv = b->supportPts[i].xworld - b->stablePt.xworld;
    sc = cg - b->stablePt.xworld;

    // remove component of sv in edge's direction, yielding a radial vector
    sr = sv - (sv * edge) * edge;
    scr = sc - (sc * edge) * edge;

    // remove components parallel to gravity
    sr = sr - (sr * ug) * ug;
    scr = scr - (scr * ug) * ug;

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

int configuration::enforceConstraints(void) {
  int retval = 1;
  int i;

  for (i = 0; i < isize(modules); i++) {
    module *m = getModule(i);
    if (m->hasDynamicConstraints()) {
      if (!m->enforceConstraints()) {
        logError("configuration::init");
        logPrintf("  module %d (%s)->enforceConstraints() failed\n", i,
                  m->className());
        retval = 0;
      }
    }
  }

  return retval;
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

void configuration::computeTorques(const triple &gravity) {
  int i;
  serialChain *c;
  triple baseAcceleration = -gravity;
  triple baseOmega = 0;
  triple baseOmegaDot = 0;

  //
  // clear force accumulators in chains
  //
  for (i = 0; i < isize(chains); i++) {
    c = getChain(i);
    c->clearForceAccumulators();
  }

  //
  // do recursive computed torque method on each chain connected to base
  //
  for (i = 0; i < isize(chains); i++) {
    c = getChain(i);
    if (!c->parent) {
      c->computeTorque(baseAcceleration, baseOmega, baseOmegaDot);
    }
  }
}

double configuration::checkInternalForces(void) {
  int i;
  double minSafety = 100;

  for (i = 0; i < numModules(); i++) {
    double safety = getModule(i)->checkInternalForces();
    if (safety < minSafety) minSafety = safety;
  }

  return minSafety;
}

int configuration::computeDeflections(double &linearDeflection,
                                      double &angularDeflection) {
  int retval = 1;
  double cdist, cang;
  linearDeflection = angularDeflection = 0;

  for (int i = 0; i < isize(chains); i++) {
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
      cfg1.numTaskParams() != cfg2.numTaskParams())
    return 0;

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

#if 0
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
#endif

int configuration::clearLock(void) {
  // FINISH - do this for mech
  return 1;
}

int configuration::setLockFromEndpoint(endPointRec *endPt, int val,
                                       int recurse) {
  if (!endPt->c) return 0;
  endPt->c->setChainLock(val, recurse);

  return 1;
}

int configuration::setLockFromEndpoint(int endPtIdx, int val, int recurse) {
  if (endPtIdx < 0 || endPtIdx >= isize(endPoints)) return 0;
  endPointRec *endPt = getEndPoint(endPtIdx);

  return setLockFromEndpoint(endPt, val, recurse);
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
  int addConstraint = 0;

  // logPrintf("---set payload: %p, %s\n", pt, pl? pl->label : "<none>");

  if (pt->pl && pt->plConstraint && pl != pt->pl) {
    logPrintf("---removing constraint %p for payload %s, endpt %p\n",
              pt->plConstraint, pt->pl->label.c_str(), pt);
    mech->ds->deleteObject(pt->plConstraint);
    pt->plConstraint = NULL;
    if (pl && mech->ds->useDynamics()) addConstraint = 1;
  }
  if (pl) {
    pt->usePayload = 1;
    if (pl != pt->pl && mech->ds->useDynamics()) {
      logPrintf("planning to add constraint to payload %s, pt %p\n",
                pl->label.c_str(), pt);
      addConstraint = 1;
    }
  } else
    pt->usePayload = 0;
  pt->pl = pl;

  if (addConstraint && pl->m->ds) {
    // need to create a rigid attachment
    pt->plConstraint = mech->ds->addObject(std::make_unique<rigidClosure>(
        pt->l, pl->l, pt->tool->tcpPart, nullptr));
    logPrintf("added constraint %p to payload %s, pt %p\n", pt->plConstraint,
              pl->label.c_str(), pt);
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int configuration::addPayloadDynamics(matrix &M, vector &V)
//
//////////////////////////////////////////////////////////////////////
int configuration::addPayloadDynamics(matrix &M, vector &V) {
  matrix Jp(6, mech->numDOFs);

  for (int i = 0; i < numEndPoints(); i++) {
    const endPointRec *pt = getEndPoint(i);
    if (!pt->usePayload || !pt->plConstraint) continue;

    link *l = pt->l;
    const link *pl = pt->pl->l;
    if (!computeJacobian(Jp, pt->c, l, l->Tinv(pl->x), 1)) return 0;

    // the acceleration of the payload if the joints and the base don't
    // accelerate; it moves as if it were a part of the link
    triple vDot, omegaDot;
    for (int k = 0; k < 3; k++) {
      vDot(k) = l->vcDotS->v[k][0];
      omegaDot(k) = l->omegaDotS->v[k][0];
    }
    const triple r = pl->x - l->x;
    vDot += (omegaDot ^ r) + (l->omega ^ (l->omega ^ r));

    const matrix R(pl->Q);
    const matrix I = R * pl->Ibody * transpose(R);
    const triple force = pl->mass * vDot - pl->getFext();
    const triple torque =
        I * omegaDot + (l->omega ^ (I * l->omega)) - pl->getNext();

    // M += transpose(Jp)*(inertia)*Jp, and V += transpose(Jp)*(force, torque)
    const auto Jv = d2kMath::base(Jp).topRows(3);
    const auto Jw = d2kMath::base(Jp).bottomRows(3);
    M += matrix(pl->mass * Jv.transpose() * Jv +
                Jw.transpose() * d2kMath::base(I) * Jw);
    for (int c = 0; c < mech->numDOFs; c++) {
      for (int k = 0; k < 3; k++) {
        V(c) += Jp(k, c) * force(k) + Jp(k + 3, c) * torque(k);
      }
    }
  }
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
// int configuration::updatePose(void)
//
//////////////////////////////////////////////////////////////////////
int configuration::updatePose(void) {
  int i;
  int retval = 1;

  mech->setPoseFromJoints();

  for (i = 0; i < isize(endPoints); i++) {
    endPointRec *endPt = getEndPoint(i);
    endPt->xworld = endPt->l->T(endPt->tool->xlink);
    endPt->qworld = endPt->l->Q * endPt->tool->qlink;
    if (endPt->usePayload && (!mech->ds->useDynamics() || !endPt->pl->m->ds)) {
      endPt->pl->updatePose(endPt->xworld, endPt->qworld);
    }
  }

  return retval;
}

//////////////////////////////////////////////////////////////////////
//
// int configuration::updatePose(const quaternion &q, const triple &t)
//
//////////////////////////////////////////////////////////////////////
int configuration::updatePose(const quaternion &q, const triple &t) {
  int i;
  int retval = 1;

  mech->setPoseFromJoints(q, t);

  for (i = 0; i < isize(endPoints); i++) {
    endPointRec *endPt = getEndPoint(i);
    endPt->xworld = endPt->l->T(endPt->tool->xlink);
    endPt->qworld = endPt->l->Q * endPt->tool->qlink;
    if (endPt->usePayload && (!mech->ds->useDynamics() || !endPt->pl->m->ds)) {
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

  for (i = 0; i < mech->numLinks(); i++) {
    l = mech->getLink(i);
    cg += l->x * l->mass;
    m += l->mass;
  }

  for (i = 0; i < numEndPoints(); i++) {
    const endPointRec *endPt = getEndPoint(i);
    if (endPt->usePayload) {
      m += endPt->pl->l->mass;
      cg += endPt->pl->l->mass * (endPt->pl->l->x);
    }
  }

  cg /= m;
}

int configuration::updateStateFromMech(void) {
  int i, j;

  switch (mech->baseType) {
    case mechanism::FIXED_BASE:
      i = 0;
      break;

    case mechanism::PLANAR_BASE:
      i = 3;
      pos(0) = mech->root->x(0);
      pos(1) = mech->root->x(1);
      pos(2) = 2 * atan2(mech->root->Q.z(), mech->root->Q.w());

      vel(0) = mech->root->v(0);
      vel(1) = mech->root->v(1);
      vel(2) = mech->root->omega(2);
      break;

    case mechanism::FREE_BASE:
      i = 6;
      pos(0) = mech->root->x(0);
      pos(1) = mech->root->x(1);
      pos(2) = mech->root->x(2);

      mech->root->r.decompose(pos(3), pos(4), pos(5));

      vel(0) = mech->root->v(0);
      vel(1) = mech->root->v(1);
      vel(2) = mech->root->v(2);
      vel(3) = mech->root->omega(0);
      vel(4) = mech->root->omega(1);
      vel(5) = mech->root->omega(2);
      break;
  }

  for (; i < numDOFs;) {
    joint *jt = getJointByDOF(i);
    for (j = 0; j < jt->dim(); j++, i++) {
      pos(i) = jt->pos(j);
      vel(i) = jt->vel(j);
    }
  }

  for (i = 0; i < isize(endPoints); i++) {
    endPointRec *endPt = getEndPoint(i);
    endPt->xworld = endPt->l->T(endPt->tool->xlink);
    endPt->qworld = endPt->l->Q * endPt->tool->qlink;
    if (endPt->usePayload && (!mech->ds->useDynamics() || !endPt->pl->m->ds)) {
      endPt->pl->updatePose(endPt->xworld, endPt->qworld);
    }
  }

  return 1;
}

int configuration::updateMechFromState(void) {
  int i, j;

  switch (mech->baseType) {
    case mechanism::FIXED_BASE:
      i = 0;
      break;

    case mechanism::PLANAR_BASE:
      i = 3;
      mech->root->x(0) = pos(0);
      mech->root->x(1) = pos(1);
      mech->root->Q =
          quaternion(cos(pos(2) / 2), triple(0, 0, sin(pos(2) / 2)));

      mech->root->v(0) = vel(0);
      mech->root->v(1) = vel(1);
      mech->root->v(2) = 0;
      mech->root->omega(0) = 0;
      mech->root->omega(1) = 0;
      mech->root->omega(2) = vel(2);
      break;

    case mechanism::FREE_BASE:
      i = 6;
      mech->root->x(0) = pos(0);
      mech->root->x(1) = pos(1);
      mech->root->x(2) = pos(2);

      mech->root->r.compose(pos(3), pos(4), pos(5));
      mech->root->Q = mech->root->r;

      mech->root->v(0) = vel(0);
      mech->root->v(1) = vel(1);
      mech->root->v(2) = vel(2);
      mech->root->omega(0) = vel(3);
      mech->root->omega(1) = vel(4);
      mech->root->omega(2) = vel(5);
      break;
  }

  for (; i < numDOFs;) {
    joint *jt = getJointByDOF(i);
    for (j = 0; j < jt->dim(); j++, i++) {
      jt->pos(j) = pos(i);
      jt->vel(j) = vel(i);
    }
  }

  return mech->setPoseFromJoints();
}

int configuration::initComponents(void) {
  int i;
  int retval = 1;

  for (i = 0; i < isize(cfgComponents); i++) {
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

  for (i = 0; i < isize(cfgComponents); i++) {
    cfgComponent *c = getComponent(i);
    if (c->active) retval &= c->update(cviolated);
    if (cviolated < 0) {
      violated = -1;
    } else if (cviolated > 0)
      violated = 1;
  }

  if (!retval) {
    logError("configuration::updateComponents");
    logPrintf("  %s::update failed for cfgComponent %d\n",
              getComponent(i)->className(), i);
    retval = 0;
  }

  return retval;
}

int configuration::updateConstraintDynamicValues(void) {
  int i;
  int retval = 1;

  if (constrainingModules) {
    for (i = 0; i < isize(*constrainingModules); i++) {
      module *m = (*constrainingModules)[i];
      if (!m->updateConstraintDynamicValues()) {
        if (dynamicVerboseLevel >= SO_ERRORS) {
          logError("configuration::computeDynamics");
          logPrintf("%s->updateConstraintDynamicValues returned 0.\n",
                    m->className());
          retval = 0;
        }
      }
    }
  }

  return retval;
}

//######################################################################
//
// cfgLimiter
//
//######################################################################
int cfgLimiter::limitForces(void) {
  int i, j;
  int limited = 0;

  for (i = 0; i < cfg->numDOFs;) {
    joint *jt = cfg->getJointByDOF(i);

    if (jt) {
      for (j = 0; j < jt->dim(); j++, i++) {
        // don't limit passive joints--sometimes other dofInfluences act
        // on them
        if (cfg->isPassive(jt, j)) continue;

        int idx = jt->offset + j - jt->mech->offset;
        double t = cfg->mech->T(idx);
        double vel = jt->vel(j);
        limited = 0;

        if (vel >= 0) {  // positive velocity
          if (t > 0) {   // accelerating
            double max = cfg->maxTorque(jt, j, 0);
            if (t > max) {
              t = max;
              limited = 1;
            }
          } else {  // braking
            double max = -cfg->maxTorque(jt, j, 1);
            if (t < max) {
              t = max;
              limited = 1;
            }
          }
        } else {        // negative velocity
          if (t < 0) {  // accelerating
            double max = -cfg->maxTorque(jt, j, 0);
            if (t < max) {  // note: t and max are negative here
              t = max;
              limited = 1;
            }
          } else {  // braking
            double max = cfg->maxTorque(jt, j, 1);
            if (t > max) {
              t = max;
              limited = 1;
            }
          }
        }

        // verboseLevel = SO_DEBUG;
        if (limited) {
          if (verboseLevel >= SO_DEBUG) {
            logPrintf("limited T(%d): %g -> %g\n", idx, cfg->mech->T(idx), t);
          }
          cfg->mech->T(idx) = t;
        }
      }

    } else {
      // FINISH - torque limiting for bases
      i += cfg->getBase()->numDOF();
    }
  }

  return 1;
}
