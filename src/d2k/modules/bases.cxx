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
//   $Id: bases.cxx,v 1.21 2002/03/14 23:08:51 xrayjones Exp $
//
// Change history:
//   $Log: bases.cxx,v $
//   Revision 1.21  2002/03/14 23:08:51  xrayjones
//   Working on controller
//
//   Revision 1.20  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//////////////////////////////////////////////////////////////////////

#include <modLocal.h>
#pragma hdrstop
#include <bases.h>
#include <dynoConstraint.h>

int ptscount = 0;

DEFINE_CLASS_ID(nonComponentBase);
DEFINE_CLASS_ID(fixedBase);
DEFINE_CLASS_ID(testBase);
DEFINE_CLASS_ID(virtualBase);
DEFINE_CLASS_ID(offroadChassis);
DEFINE_CLASS_ID(offroadChassis4WS);
DEFINE_CLASS_ID(mechanumBase);
DEFINE_CLASS_ID(rockerBase);

paramSpec *fixedBase::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"x-loc", "m", "base X location (m)", 0.0, NULL, NULL, NULL},
      {"y-loc", "m", "base Y location (m)", 0.0, NULL, NULL, NULL},
      {"z-loc", "m", "base Z location (m)", 0.0, NULL, NULL, NULL},
      {"notused-1", "", "(dummy arg)", 0.0, NULL, NULL, NULL},
      {"notused-2", "", "(dummy arg)", 0.0, NULL, NULL, NULL},
      {"notused-3", "", "(dummy arg)", 0.0, NULL, NULL, NULL},
      {"x-size", "m", "base X location (m)", 1.0, NULL, NULL, NULL},
      {"y-size", "m", "base X location (m)", 1.0, NULL, NULL, NULL},
      {"z-size", "m", "base X location (m)", 1.0, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

connectorSpec *fixedBase::getConnectorSpec(void) const {
  static connectorSpec specs[] = {{"connector", "base attachment point"},
                                  {NULL, NULL}};
  return specs;
}

int fixedBase::createGeometry(handedness which) {
  part *p1 =
      createBlockPart(triple(getParam(X_SIZE)->val, getParam(Y_SIZE)->val,
                             getParam(Z_SIZE)->val),
                      0.0001, G_GREY1);
  p1->name = "fixedBase";
  transformPartCoords(p1,
                      triple(getParam(BASE_X)->val - getParam(X_SIZE)->val / 2,
                             getParam(BASE_Y)->val - getParam(Y_SIZE)->val / 2,
                             getParam(BASE_Z)->val),
                      quaternion(0));
  as = new assembly;

  as->addPart(p1);
  as->addConnector(p1->getConnector(0));
  as->root = p1;
  assignConnectorIDs();
  baseType = FIXED_BASE;

  return 1;
}

paramSpec *testBase::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"x-size", "m", "base X location (m)", 1.0, NULL, NULL, NULL},
      {"y-size", "m", "base X location (m)", 1.0, NULL, NULL, NULL},
      {"z-size", "m", "base X location (m)", 1.0, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL}};
  return specs;
}

connectorSpec *testBase::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"top-ctx", "connector at top of base (pointing out)"},
      {"bot-ctx", "connector at bottom of base (pointing out)"},
      {NULL, NULL}};
  return specs;
}

int testBase::createGeometry(handedness which) {
  baseType = FREE_BASE;
  as = new assembly;

  // create first block
  part *p1 = createBlockPart(
      triple(getParam(0)->val, getParam(1)->val, getParam(2)->val), 100,
      G_GREY1);
  p1->name = "testBase";
  as->addPart(p1);

  as->addConnector(p1->getConnector(0));
  as->addConnector(p1->getConnector(1));
  assignConnectorIDs();
  as->root = p1;

  numSupportPts = 0;
  numControlPts = 1;

  if (controlPts && verboseLevel >= SO_WARNINGS) {
    logWarning("testBase::createGeometry");
    logPrintf("  already allocated controlPts\n");
  }
  controlPts = new bodyPoint[1];
  ptscount++;

  controlPts[0].x = triple(getParam(0)->val / 2.0, getParam(1)->val / 2.0,
                           getParam(2)->val / 2.0);
  controlPts[0].p = p1;

  numBoundingPts = 0;

  return 1;
}

int testBase::computeJacobian(matrix &Jp, link *endLink, const triple &pt,
                              int includeRotations) {
  int i, j;

  triple v, axis(0, 0, 0), zero(0, 0, 0), center;

  if (useFullMotion()) {
    baseModule::computeJacobian(Jp, endLink, pt, includeRotations);
    return 1;
  }

  if (!endLink) endLink = cfg->mech->root;

  center = cfg->mech->root->T(triple(
      getParam(0)->val / 2.0, getParam(1)->val / 2.0, getParam(2)->val / 2.0));

  for (i = 0; i < 3; i++) {
    for (j = 0; j < 3; j++) {
      axis(j) = (i == j) ? 1.0 / cost : 0;
    }

    v = axis ^ (pt - center);
    if (includeRotations) {
      putColumnIntoJacobian(Jp, 0, i, axis, zero);

      putColumnIntoJacobian(Jp, 0, i + 3, v, axis);
    } else {
      Jp(0, i) = axis(0);
      Jp(1, i) = axis(1);
      Jp(2, i) = axis(2);
      Jp(0, i + 3) = v(0);
      Jp(1, i + 3) = v(1);
      Jp(2, i + 3) = v(2);
    }
  }

  return 1;
}

void testBase::followVelocity(triple &v, triple &omega) {}

void testBase::planPath(triple &p1, triple &p2, quaternion &q1,
                        quaternion &q2) {}

int testBase::update(void) { return 1; }

int testBase::computeCommands(void) { return 1; }

int testBase::integrateCommand(double *cmd, double *state, double *newState) {
  return 1;
}

paramSpec *virtualBase::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"root-idx", "",
       "indicates the endpoint that should be treated as the configuration's "
       "root link",
       0, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

connectorSpec *virtualBase::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"ctx-1", "connector -- no offset, no rotation"},
      {"ctx-2", "connector -- no offset, rotation=module::connectionRotation"},
      {NULL, NULL}};
  return specs;
}

int virtualBase::createGeometry(handedness which) {
  baseType = FREE_BASE;
  whichEndPoint = getParam(0)->ival;
  connector *c;

  as = new assembly;
  part *p = new part;
  p->name = "virtualBase";
  as->addPart(p);

  c = new connector(p, 0);
  as->addConnector(c);

  c = new connector(p, 1);
  c->frame = module::connectionRotation;
  as->addConnector(c);

  assignConnectorIDs();
  as->root = p;

  numBoundingPts = 0;
  numSupportPts = 0;
  numControlPts = 1;

  if (controlPts && verboseLevel >= SO_WARNINGS) {
    logWarning("virtualBase::createGeometry");
    logPrintf("  already allocated controlPts\n");
  }

  controlPts = new bodyPoint[1];
  ptscount++;

  controlPts[0].x = 0;
  controlPts[0].p = p;

  return 1;
}

link *virtualBase::getDesiredRootLink(void) {
  int i;
  int cnt = 0;
  desiredRoot = cfg->mech->root;

  for (i = 0; i < cfg->mech->numLinks(); i++) {
    link *l = cfg->mech->getLink(i);
    if (!l->parent && isize(l->children) == 1 || isize(l->children) == 0) {
      // found a leaf node
      desiredRoot = l;
      if (cnt++ >= whichEndPoint) {
        break;
      }
    }
  }

  return desiredRoot;
}

//
// Parameters:
//    0 - chassis length
//    1 - chassis width
//    2 - chassis height
//    3 - front-to-back location of connector
//    4 - wheel radius
paramSpec *offroadChassis::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"length", "m", "chassis length (m)", 1, NULL, NULL, NULL},
      {"width", "m", "chassis width (m)", 1, NULL, NULL, NULL},
      {"height", "m", "chassis height (m)", 1, NULL, NULL, NULL},
      {"connector-loc", "m", "front-to-back location of connector (m)", 0.5,
       NULL, NULL, NULL},
      {"radius", "m", "wheel radius (m)", 0.2, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

connectorSpec *offroadChassis::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"connector", "attachment point for manipulator"}, {NULL, NULL}};
  return specs;
}

int offroadChassis::createGeometry(handedness which) {
  int error = 0;
  baseType = FREE_BASE;
  part *wheels[4], *spars[4];
  double length = getParam(0)->val;
  double width = getParam(1)->val;
  double height = getParam(2)->val;

  wheelRadius = getParam(4)->val;

  as = new assembly;

  // create first block
  part *p1 = createBlockPart(triple(width / 2, length, height), 600, G_ORANGE2);
  // part *p1 = makeBoxBeam(length, width/2-0.08, width/2, height-0.08, height);
  p1->name = "offroadChassisBase";

  as->addPart(p1);

  stablePt.x = triple(width / 4, length / 2, -wheelRadius * 2 / 3);
  stablePt.p = p1;

  numSupportPts = 4;
  supportPts = new bodyPoint[4];

  numBoundingPts = 4;
  boundingPts = new bodyPoint[4];

  int i;
  for (i = 0; i < 4; i++) {
    boundingPts[i].p = p1;
  }
  boundingPts[0].x = triple(-width / 4, -2 * wheelRadius / 3, 0);
  boundingPts[1].x = triple(3 * width / 4, -2 * wheelRadius / 3, 0);
  boundingPts[2].x = triple(3 * width / 4, length + 2 * wheelRadius / 3, 0);
  boundingPts[3].x = triple(-width / 4, length + 2 * wheelRadius / 3, 0);

  // create wheels and spars
  for (i = 0; i < 4; i++) {
    wheels[i] = createDiscPart(wheelRadius, 0.3, 100, 16, G_GREY1, G_GREY2);
    wheels[i]->name = "offroadChassisWheel";
    supportPts[i].p = wheels[i];
    if (i == 0 || i == 2) {
      supportPts[i].x = triple(-wheelRadius, 0, 0.15);
    } else {
      supportPts[i].x = triple(wheelRadius, 0, 0.15);
    }

    spars[i] = createBlockPart(triple(wheelRadius * 2 / 3, wheelRadius * 2 / 3,
                                      width * (1 - 0.5 - 0.16)),
                               600, G_ORANGE2);
    spars[i]->name = "offroadChassisSpar";
    /*
    spars[i] = makeBoxBeam(width*(1-0.5-0.16),
                           wheelRadius*2/3-0.08, wheelRadius*2/3,
                           wheelRadius*2/3-0.08, wheelRadius*2/3);
                           */
    as->addPart(wheels[i]);
    as->addPart(spars[i]);
    wheels[i]->getConnector(0)->rotate(tmatrix::x, M_PI);

    new connection(wheels[i]->getConnector(0), spars[i]->getConnector(0), 0,
                   error);
  }

  // need to swap last 2 support points so that the points go around
  // the base, instead of zig-zagging
  bodyPoint tempPt;
  tempPt = supportPts[2];
  supportPts[2] = supportPts[3];
  supportPts[3] = tempPt;

  // attachment point for left rear wheel spar
  p1->getConnector(0)->frame =
      tmatrix(0, M_PI / 2, 0, 0, wheelRadius / 3, wheelRadius / 3);

  // attachment point for right rear wheel spar
  p1->getConnector(1)->frame =
      tmatrix(0, -M_PI / 2, 0, width / 2, wheelRadius / 3, wheelRadius / 3);

  // attachment point for left front wheel spar--need to create a
  // new connector
  connector *lfront = new connector(p1);
  lfront->frame =
      tmatrix(0, M_PI / 2, 0, 0, length - wheelRadius / 3, wheelRadius / 3);

  // attachment point for left front wheel spar--need to create a
  // new connector
  connector *rfront = new connector(p1);
  rfront->frame = tmatrix(0, -M_PI / 2, 0, width / 2, length - wheelRadius / 3,
                          wheelRadius / 3);

  // attachment point for manipulator
  connector *c = new connector(p1);
  c->frame = tmatrix(0, 0, 0, width / 4, length * getParam(3)->val, height);

  // attach wheel spars
  for (i = 0; i < 4; i++) {
    new connection(p1->getConnector(i), spars[i]->getConnector(1), 0, error);
  }

  as->addConnector(c);
  assignConnectorIDs();
  as->root = p1;

  // point between front wheels
  refPt = triple(width / 4, length - wheelRadius / 3, -2 * wheelRadius / 3);

  numControlPts = 2;
  controlPts = new bodyPoint[2];
  controlPts[0].x =
      triple(width / 4, length - wheelRadius / 3, -2 * wheelRadius / 3);
  controlPts[0].p = p1;
  controlPts[1].x = triple(width / 4, wheelRadius / 3, -2 * wheelRadius / 3);
  controlPts[1].p = p1;

  wheelbase = length - wheelRadius * 2.0 / 3.0;
  wheelSep = width;

  return (error == 0);
}

int offroadChassis::computeJacobian(matrix &Jp, link *endLink, const triple &pt,
                                    int includeRotations) {
#if 0	
  // FINISH - computeJacobian - use joint stuffs
  if (useFullMotion()) {
    baseModule::computeJacobian(Jp, endLink, pt, includeRotations);
    return 1;
  }

  triple v, axis, zero(0, 0, 0);

  if (!J) allocateJacobian();

  if (!endLink) endLink = mech->root;

  axis = mech->root->r*triple(0, 1.0/cost, 0);

  // under Jacobian control the steering angle is zero
  if (includeRotations) {
    putColumnIntoJacobian(Jp, 0, 0, axis, zero);
    putColumnIntoJacobian(Jp, 0, 1, zero, zero);
    if (Jp.ncols() == 3) {
      putColumnIntoJacobian(Jp, 0, 2, zero, zero);
    }
  } else {
    putColumnIntoJacobian(Jp, 0, 0, axis);
    putColumnIntoJacobian(Jp, 0, 1, zero);
    if (Jp.ncols() == 3) {
      putColumnIntoJacobian(Jp, 0, 2, zero);
    }
  }
#endif
  return 1;
}

int offroadChassis::computeCommands(void) {
  int i;
  double *d;

  for (i = 0; i < isize(cmdList); i++) {
    delete cmdList[i];
  }
  cmdList.clear();

  // straight forward
  d = new double[2];
  d[0] = cmdDist;
  d[1] = 0;
  cmdList.push_back(d);

  // straight reverse
  d = new double[2];
  d[0] = -cmdDist;
  d[1] = 0;
  cmdList.push_back(d);

  // forward + left
  d = new double[2];
  d[0] = cmdDist;
  d[1] = M_PI / 3.0;
  cmdList.push_back(d);

  // forward + right
  d = new double[2];
  d[0] = cmdDist;
  d[1] = -M_PI / 3.0;
  cmdList.push_back(d);

  // reverse + left
  d = new double[2];
  d[0] = -cmdDist;
  d[1] = M_PI / 3.0;
  cmdList.push_back(d);

  d = new double[2];
  d[0] = -cmdDist;
  d[1] = -M_PI / 3.0;
  cmdList.push_back(d);

  return 1;
}

int offroadChassis::integrateCommand(double *cmd, double *state,
                                     double *newState) {
  double sinPhi = sin(cmd[1]);
  double dtheta = cmd[0] * sinPhi / wheelbase;
  double alpha = cmd[1] + state[2];
  double dx, dy;

  // compute differential motion of origin
  if (fabs(sinPhi) > 0.005) {
    sinPhi = wheelbase / sinPhi;
    dx = sinPhi * (cos(alpha + dtheta) - cos(alpha));
    dy = sinPhi * (sin(alpha + dtheta) - sin(alpha));
  } else {
    dx = -cmd[0] * sin(state[2]);
    dy = cmd[0] * cos(state[2]);
  }

  // update heading
  newState[2] = state[2] + dtheta;

  // find world coordinates of refPt based on state
  triple refPtLink = as->root->convertToLinkCoords(refPt) - as->root->l->com;
  quaternion q1(cos(state[2] / 2), triple(0, 0, sin(state[2] / 2)));
  triple refPtWorld =
      triple(q1 * refPtLink * ~q1) + triple(state[0], state[1], 0);

  // compute new position of refPt
  refPtWorld(0) += dx;
  refPtWorld(1) += dy;

  //  logPrintf("x: %.3f  y: %.3f  theta: %.1f\n",
  // refPtWorld(0), refPtWorld(1), newState[2]);

  // find world coordinates of origin
  quaternion q2(cos(newState[2] / 2), triple(0, 0, sin(newState[2] / 2)));
  triple disp = q2 * refPtLink * ~q2;

  // update position of origin
  newState[0] = refPtWorld(0) - disp(0);
  newState[1] = refPtWorld(1) - disp(1);

  return 1;
}

int offroadChassis4WS::computeCommands(void) {
  int i;
  double *d;

  for (i = 0; i < isize(cmdList); i++) {
    delete cmdList[i];
  }
  cmdList.clear();

  // straight forward
  d = new double[3];
  d[0] = cmdDist;
  d[1] = 0;
  d[2] = 0;
  cmdList.push_back(d);

  // straight reverse
  d = new double[3];
  d[0] = -cmdDist;
  d[1] = 0;
  d[2] = 0;
  cmdList.push_back(d);

  // forward + left
  d = new double[3];
  d[0] = cmdDist;
  d[1] = M_PI / 4.0;
  d[2] = -M_PI / 4.0;
  cmdList.push_back(d);

  // forward + right
  d = new double[3];
  d[0] = cmdDist;
  d[1] = -M_PI / 4.0;
  d[2] = M_PI / 4.0;
  cmdList.push_back(d);

  // reverse + left
  d = new double[3];
  d[0] = -cmdDist;
  d[1] = M_PI / 4.0;
  d[2] = -M_PI / 4.0;
  cmdList.push_back(d);

  // reverse + right
  d = new double[3];
  d[0] = -cmdDist;
  d[1] = -M_PI / 4.0;
  d[2] = M_PI / 4.0;
  cmdList.push_back(d);

  // crab forward + left
  d = new double[3];
  d[0] = cmdDist;
  d[1] = M_PI / 4.0;
  d[2] = M_PI / 4.0;
  cmdList.push_back(d);

  // crab forward + right
  d = new double[3];
  d[0] = cmdDist;
  d[1] = -M_PI / 4.0;
  d[2] = -M_PI / 4.0;
  cmdList.push_back(d);

  // crab reverse + left
  d = new double[3];
  d[0] = -cmdDist;
  d[1] = -M_PI / 4.0;
  d[2] = -M_PI / 4.0;
  cmdList.push_back(d);

  // crab reverse + right
  d = new double[3];
  d[0] = -cmdDist;
  d[1] = M_PI / 4.0;
  d[2] = M_PI / 4.0;
  cmdList.push_back(d);

  return 1;
}

int offroadChassis4WS::integrateCommand(double *cmd, double *state,
                                        double *newState) {
  double sinPhiFR = sin(cmd[1] - cmd[2]);
  double LcosPhiR = wheelbase * cos(cmd[2]);
  double dtheta = cmd[0] * sinPhiFR / LcosPhiR;
  double alpha = cmd[1] + state[2];
  double dx, dy;

  // compute differential motion of origin
  if (fabs(sinPhiFR) > 0.005) {
    // wheels are not aligned; curved motion
    sinPhiFR = LcosPhiR / sinPhiFR;
    dx = sinPhiFR * (cos(alpha + dtheta) - cos(alpha));
    dy = sinPhiFR * (sin(alpha + dtheta) - sin(alpha));
  } else {
    // wheels are aligned; straight-line motion
    dx = -cmd[0] * sin(state[2] + cmd[1]);
    dy = cmd[0] * cos(state[2] + cmd[1]);
  }

  // update heading
  newState[2] = state[2] + dtheta;

  // find world coordinates of refPt based on state
  triple refPtLink = as->root->convertToLinkCoords(refPt) - as->root->l->com;
  quaternion q1(cos(state[2] / 2), triple(0, 0, sin(state[2] / 2)));
  triple refPtWorld =
      triple(q1 * refPtLink * ~q1) + triple(state[0], state[1], 0);

  // compute new position of refPt
  refPtWorld(0) += dx;
  refPtWorld(1) += dy;

  //  logPrintf("x: %.3f  y: %.3f  theta: %.1f\n",
  // refPtWorld(0), refPtWorld(1), newState[2]);

  // find world coordinates of origin
  quaternion q2(cos(newState[2] / 2), triple(0, 0, sin(newState[2] / 2)));
  triple disp = q2 * refPtLink * ~q2;

  // update position of origin
  newState[0] = refPtWorld(0) - disp(0);
  newState[1] = refPtWorld(1) - disp(1);

  return 1;
}

int mechanumBase::computeCommands(void) {
  int i;
  double *d;
  int x, y, theta;

  for (i = 0; i < isize(cmdList); i++) {
    delete[] cmdList[i];
  }
  cmdList.clear();

  for (x = -1; x <= 1; x++) {
    for (y = -1; y <= 1; y++) {
      for (theta = -1; theta <= 1; theta++) {
        if (!x && !y && !theta) continue;
        d = new double[3];
        d[0] = cmdDist * x;
        d[1] = cmdDist * y;
        d[2] = cmdAng * theta;
        cmdList.push_back(d);
      }
    }
  }

  return 1;
}

int mechanumBase::integrateCommand(double *cmd, double *state,
                                   double *newState) {
  newState[0] = state[0] + cmd[0];
  newState[1] = state[1] + cmd[1];
  newState[2] = state[2] + cmd[2];

  return 1;
}

//////////////////////////////////////////////////////////////////////
// rockerBase
//////////////////////////////////////////////////////////////////////

paramSpec *rockerBase::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"length", "m", "base length (m)", 1, NULL, NULL, NULL},
      {"width", "m", "base width (m)", 1, NULL, NULL, NULL},
      {"height", "m", "base height (m)", 1, NULL, NULL, NULL},
      {"thickness", "m", "base thickness (m)", 0.2, NULL, NULL, NULL},
      {"rocker-hloc", "",
       "front-to-back location of rocker (relative to length)", 0.5, NULL, NULL,
       NULL},
      {"rocker-vloc", "", "vertical location of rocker (relative to height)",
       0.5, NULL, NULL, NULL},
      {"tube-diameter", "m", "rocker tube diameter (m)", 0.2, NULL, NULL, NULL},
      {"tube-thickness", "m", "rocker tube thickness (m)", 0.2, NULL, NULL,
       NULL},
      {"tube-length", "m", "rocker tube length (m)", 0.2, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

connectorSpec *rockerBase::getConnectorSpec(void) const {
  static connectorSpec specs[] = {
      {"front-connector", "attachment point at front of chassis (??)"},
      {"back-connector", "attachment point at back of chassis (??)"},
      {"_int-ctx-1", "DON'T USE (connection to left rocker)"},
      {"_int-ctx-2", "DON'T USE (connection to right rocker)"},
      {NULL, NULL}};
  return specs;
}

int rockerBase::createGeometry(handedness which) {
  int errors = 0;
  baseType = FREE_BASE;
  double l = getParam(0)->val;
  double w = getParam(1)->val;
  double h = getParam(2)->val;
  double t = getParam(3)->val;

  as = new assembly;
  // origin is at center rear of part
  // x axis points left
  // y axis points up
  // z axis points from rear to front (origin at rear)
  // two connectors, one at each end
  part *p = makeBoxBeam(l, w - 2 * t, w, h - 2 * t, h, 2700, 1, G_BLUE1);
  as->addPart(p);
  as->root = p;
  p->name = "rockerBase";

  transformPartCoords(
      p, triple(0, 0, h / 2),
      quaternion(cos(-M_PI / 4), sin(-M_PI / 4) * triple(1, 0, 0)));
  p->getConnector(0)->rotate(tmatrix::x, M_PI);
  as->addConnector(p->getConnector(0));
  as->addConnector(p->getConnector(1));
  // now, x is right
  // y points from rear to front
  // z is up

  // add 2 connectors for tubes
  double connectorDist = getParam(4)->val;
  if (connectorDist < 0)
    connectorDist = 0;
  else if (connectorDist > 1)
    connectorDist = 1;
  double connectorHeight = getParam(5)->val;
  double x = w / 2;
  double y = l * connectorDist;
  double z = h * connectorHeight;

  // create the left-hand connector
  connector *leftConnector = new connector(p);
  leftConnector->frame = tmatrix(0, M_PI / 2, 0, -x, y, z);

  // create the right-hand connector
  connector *rightConnector = new connector(p);
  rightConnector->frame = tmatrix(0, -M_PI / 2, 0, x, y, z);

  // now, origin is at center of base part
  transformPartCoords(p, triple(0, -l / 2, 0), 0);

  double tubeRadius = getParam(6)->val / 2;
  double tubeThickness = getParam(7)->val;  // not currently used
  double tubeLength = getParam(8)->val;

  part *tubePart[2];
  for (int i = 0; i < 2; i++) {
    tubePart[i] = new part;
    mpoly *poly = makeRegularPrism(lowDetailTubeNumSides, tubeLength,
                                   tubeRadius, 2700, G_BLUE2);
    tubePart[i]->addMPoly(poly);
    as->addPart(tubePart[i]);

    // connector 0 connects to base
    connector *c1 = new connector(tubePart[i]);
    c1->frame = tmatrix(0, M_PI, 0, 0, 0, 0);

    // connector 1 gets added to assembly
    connector *c2 = new connector(tubePart[i]);
    c2->frame = tmatrix(0, 0, 0, 0, 0, tubeLength);
    as->addConnector(c2);
  }
  leftTubePart = tubePart[0];
  rightTubePart = tubePart[1];

  leftTubePart->name = "leftRockerShaft";
  rightTubePart->name = "rightRockerShaft";

  // make a rotating connection for the left tube
  joint *jt = new joint(leftConnector, tubePart[0]->getConnector(0), 0,
                        joint::REVOLUTE, errors, this);
  jt->limits[0] = 0;
  jt->dryFriction(0) = 1;
  jt->viscousFriction(0) = 1;

  // make a rotating connection for the right tube
  jt = new joint(rightConnector, tubePart[1]->getConnector(0), 1,
                 joint::REVOLUTE, errors, this);
  jt->limits[0] = 0;
  jt->dryFriction(0) = 1;
  jt->viscousFriction(0) = 1;

  assignConnectorIDs();
  jc = NULL;

  return (errors == 0);
}

int rockerBase::postInstantiationInit(void) {
  leftTubeLink = leftTubePart->l;
  rightTubeLink = rightTubePart->l;
  return 1;
}

int rockerBase::addDynamicConstraints(void) {
  int c1 = -1, c2 = -1;
  int j1, j2;
  joint *jt1, *jt2;

  for (int i = 0; i < cfg->numChains() && (c1 < 0 || c2 < 0); i++) {
    serialChain *c = cfg->getChain(i);

    for (int j = 0; j < c->numJoints(); j++) {
      joint *jt = c->getJoint(j);
      if (jt->owner == this) {
        if (jt->ownerIdx == 0) {
          c1 = i;
          j1 = j;
          jt1 = jt;
          break;
        } else if (jt->ownerIdx == 1) {
          c2 = i;
          j2 = j;
          jt2 = jt;
          break;
        } else {
          logWarning("rockerBase::addDynamicConstraints");
          logPrintf("  unknown joint id %d!  programmer error.\n",
                    jt->ownerIdx);
        }
      }
    }
  }

  if (c1 < 0 || c2 < 0) {
    logError("rockerBase::addDynamicConstraints");
    logPrintf("  couldn't find chains: c1 index = %d c2 index = %d\n", c1, c2);
    return 0;
  }

  int sense = 1;
  if (jt1->axis[0] * jt2->axis[0] > 0) {
    // axes point in same direction; joint vel/acc should oppose
    sense = -1;
  }

  jc = jt1->mech->ds->addObject(
      std::make_unique<simpleJointConstraint>(jt1, jt2, 0, 0, sense));
  return jc ? 1 : 0;
}

int rockerBase::enforceConstraints(void) { return 1; }
