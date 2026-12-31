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
//   $Id: stackModules.cxx,v 1.5 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: stackModules.cxx,v $
//   Revision 1.5  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <math.h>
#include <globals.h>
#include <configuration.h>
#include <components.h>
#include <dynoGeometry.h>
#include <matrixAux.h>
#include <stackModules.h>
#include <synDB.h>

DEFINE_CLASS_ID(stackerBase);
DEFINE_CLASS_ID(stackerGantry);
DEFINE_CLASS_ID(stackerTranslator);
DEFINE_CLASS_ID(stackerVTranslator);
DEFINE_CLASS_ID(stackerGripper);

std::vector<std::vector<int>> stackerGantry::depTab;
std::vector<std::vector<int>> stackerTranslator::depTab;
std::vector<std::vector<int>> stackerVTranslator::depTab;

namespace {

const double aluminumDensity = 2700;

/// the least distance between the end of a beam and a shuttle
const double beamMargin = 0.006;
const double shuttleLength = 0.2;

/// joins connectors, and counts errors
class Connector {
 public:
  explicit Connector(synObject *Owner) : owner(Owner) {}

  void rigid(connector *c0, connector *c1) {
    int error = 0;
    connection::create(c0, c1, 0, error, owner);
    errors += error != 0;
  }

  /** makes a shuttle slide along a beam
   * @param idx the number of the joint in the module
   * @param length the length of the beam */
  void slide(connector *beam, connector *shuttle, int idx, double length,
             const componentLimits &lim) {
    int error = 0;
    joint *jt =
        joint::create(beam, shuttle, idx, joint::PRISMATIC, error, owner);
    errors += error != 0;
    if (!jt) return;
    jt->limits[0] = 1;
    jt->min(0) = beamMargin;
    jt->max(0) = length - shuttleLength - beamMargin;
    jt->pos(0) = (jt->min(0) + jt->max(0)) / 2;
    jt->dryFriction(0) = lim.dryFriction;
    jt->viscousFriction(0) = lim.damping;
    jt->inertia(0) = lim.actI;
  }

  int errors = 0;

 private:
  synObject *owner;
};

/// the limits of an actuator with a rack and pinion
void computeLinearLimits(componentLimits &lim, rotaryActuator *act,
                         gearBox *gbx) {
  lim.computeLimits(act, gbx);
  lim.adjustPowerForEfficiency(0.9);
  lim.adjustTorqueForRatio(1.0 / gantryCogRadius, 1e6, 1e6);
}

// Note that the frames of two connectors coincide if they connect parts of a
// module, while those that connect modules face each other.

/// a part with a motor and its gearbox. z points from its output to the motor.
part *addActuator(assembly *as, rotaryActuator *act, gearBox *gbx,
                  const char *name) {
  part *p = as->addPart(std::make_unique<part>());
  p->name = name;
  auto motorPoly = createMotorPoly(act);
  transformPolyCoords(*motorPoly, triple(0, 0, gbx->length), quaternion(0));
  p->addMPoly(std::move(motorPoly));
  p->addMPoly(createGearheadPoly(gbx));
  p->addConnector(0)->frame = tmatrix::identity;
  return p;
}

part *addBeam(assembly *as, double length, double iw, double ow, double ih,
              double oh, const char *name) {
  part *p = as->addPart(
      makeBoxBeam(length, iw, ow, ih, oh, aluminumDensity, 1, G_GREY1));
  p->name = name;
  return p;
}

part *addSupport(assembly *as, double height, const char *name) {
  part *p = as->addPart(
      createBlockPart(triple(0.22, 0.05, height), aluminumDensity, G_GREY2));
  p->name = name;
  return p;
}

/** returns the stackerBase of a module's configuration, or NULL. Prototypes
 * have no geometry, so this has to be the module made from the prototype. */
const stackerBase *getStackerBase(module *m) {
  module *base =
      m->cfg && m->cfg->numModules() > 0 ? m->cfg->getModule(0) : NULL;
  if (!base || !IS_OF_TYPE(base, stackerBase, 1)) {
    logError("getStackerBase");
    logPrintf("  %s: the base must be a stackerBase.\n", m->className());
    return NULL;
  }
  return (const stackerBase *)base;
}

}  // namespace

//////////////////////////////////////////////////////////////////////
// stackerBase
//////////////////////////////////////////////////////////////////////
paramSpec *stackerBase::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"num-bins", "", "number of bins", 20, NULL, NULL, NULL},
      {"num-rows", "", "number of rows of bins", 4, NULL, NULL, NULL},
      {"robot-x", "m", "distance from the bins to the robot (m)", 1, NULL, NULL,
       NULL},
      {"robot-y", "", "relative position of the robot along the rack", 0.5,
       NULL, NULL, NULL},
      {"goal-x", "m", "distance from the bins to the platform (m)", 1.5, NULL,
       NULL, NULL},
      {"goal-y", "", "relative position of the platform along the rack", 0.5,
       NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

void stackerBase::computeRack(int bins, int rows, int &ny, int &nz) {
  if (bins < 1) bins = 1;
  nz = rows;
  if (nz < 1) nz = 1;
  if (nz > bins) nz = bins;
  ny = bins / nz;
  // add a column, or if that's too much, rows
  if (nz * ny < bins && nz * (ny + 1) == bins) ny++;
  while (nz * ny < bins) nz++;
}

int stackerBase::createGeometry(handedness which) {
  computeRack((int)floor(getParam(NUM_BINS)->val + 0.5),
              (int)floor(getParam(NUM_ROWS)->val + 0.5), ny, nz);
  totalBins = nz * ny;

  xc = getParam(ROBOT_X)->val;
  yc = (getParam(ROBOT_Y)->val * (ny + 4) - 2) * stackerBinWidth;

  xgoal = getParam(GOAL_X)->val;
  ygoal = (getParam(GOAL_Y)->val * (ny + 3) - 1.5) * stackerBinWidth;

  as = std::make_unique<assembly>();
  part *p = as->addPart(std::make_unique<part>());
  p->name = "stackerBins";
  as->root = p;
  baseType = FIXED_BASE;

  // it doesn't move, so that its mass doesn't matter, but has to be > 0
  const double density = 1e-4;

  // create shelves
  triple dim(stackerBinDepth, ny * stackerBinWidth, 0.005);
  for (int i = 0; i <= nz; i++) {
    p->addMPoly(createBlock(
        dim, triple(-stackerBinDepth, 0, -0.005 + stackerBinHeight * (i + 1)),
        density, G_GREY1));
  }

  // create dividers
  dim = triple(stackerBinDepth, 0.005, nz * stackerBinHeight);
  for (int i = 0; i <= ny; i++) {
    p->addMPoly(
        createBlock(dim,
                    triple(-stackerBinDepth, -0.005 + stackerBinWidth * i,
                           stackerBinHeight),
                    density, G_GREY2));
  }

  // create goal platform
  p->addMPoly(
      createBlock(triple(stackerBinDepth, stackerBinWidth, 0.005),
                  triple(xgoal - stackerBinDepth / 2,
                         ygoal - stackerBinWidth / 2, stackerBinHeight - 0.006),
                  density, G_BLUE2));

  connector *c1 = p->addConnector(0);
  c1->frame = tmatrix(0, 0, 0, xc, yc, 0);

  // the axes of the two connectors point the same way along the rack
  connector *c2 = p->addConnector(1);
  c2->frame = tmatrix(0, M_PI, 0, xc, yc,
                      stackerBaseHeight * 2 + nz * stackerBinHeight);

  as->addConnector(c1);
  as->addConnector(c2);
  assignConnectorIDs();

  return 1;
}

void stackerBase::getBinGoalPosition(int y, int z, triple &pos,
                                     quaternion &q) const {
  pos(0) = -stackerBinDepth / 2;
  pos(1) = (y + 0.5) * stackerBinWidth;
  pos(2) = (z + 2) * stackerBinHeight - 0.05;
  q = quaternion(0);
}

void stackerBase::getBinApproachPosition(int y, int z, triple &pos,
                                         quaternion &q) const {
  getBinGoalPosition(y, z, pos, q);
  pos(0) = stackerBinDepth / 2;
}

void stackerBase::getGoalPosition(triple &pos, quaternion &q) const {
  pos(0) = xgoal;
  pos(1) = ygoal;
  pos(2) = stackerBinHeight * 2 - 0.05;
  q = quaternion(cos(M_PI / 2), sin(M_PI / 2) * triple(0, 0, 1));
}

//////////////////////////////////////////////////////////////////////
// stackerGantry
//////////////////////////////////////////////////////////////////////
paramSpec *stackerGantry::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor-0", "", "motor selection -- horizontal (int)", 0.0, NULL,
       NULL, "rotaryActuator"},
      {"sel-gearbox-0", "", "gearbox selection -- horizontal (int)", 0.0, NULL,
       NULL, "gearBox"},
      {"sel-motor-1", "", "motor selection -- vertical (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox-1", "", "gearbox selection -- vertical (int)", 0.0, NULL,
       NULL, "gearBox"},
      {"extra-length", "m", "length beyond the rack (m)", 0, NULL, NULL, NULL},
      {"extra-height", "m", "height above the rack (m)", 0, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int stackerGantry::createGeometry(handedness which) {
  const component *temp;
  int errors = 0;
  const stackerBase *base = getStackerBase(this);
  if (!base) return 0;

  if (!context) {
    logError("stackerGantry::createGeometry");
    logPrintf("  component context required.\n");
    return 0;
  }
  GET_COMPONENT(act[0], rotaryActuator, 0);
  GET_COMPONENT(gbx[0], gearBox, 1);
  GET_COMPONENT(act[1], rotaryActuator, 2);
  GET_COMPONENT(gbx[1], gearBox, 3);
  if (errors) return 0;
  for (int i = 0; i < 2; i++) computeLinearLimits(lim[i], &act[i], &gbx[i]);

  // get some dimensions from the stackerBase
  len = (base->ny + 3) * stackerBinWidth + getParam(4)->val;
  height = (base->nz + 2) * stackerBinHeight + getParam(5)->val;

  as = std::make_unique<assembly>();
  Connector connect(this);

  // The supports, at both ends of the rack. The module's
  // connector is at the robot's position, and the first support 1.5 bins before
  // the start of the rack.
  part *support1 = addSupport(as.get(), height + 0.705, "gantrySupport1");
  as->root = support1;
  support1->getConnector(0)->frame = tmatrix(
      0, M_PI, 0, 0.11, base->yc + stackerBinWidth * 1.5, stackerBaseHeight);
  support1->getConnector(1)->frame = tmatrix(-M_PI / 2, 0, 0, 0.11, 0.05, 0.25);
  connector *top1 = support1->addConnector();
  top1->frame = tmatrix(-M_PI / 2, 0, 0, 0.11, 0.05, height + 0.705 - 0.15);
  connector *motorMount = support1->addConnector();
  motorMount->frame = tmatrix(M_PI / 2, 0, 0, 0.11, 0, 0.25);

  part *support2 = addSupport(as.get(), height + 0.705, "gantrySupport2");
  support2->getConnector(0)->frame = tmatrix(-M_PI / 2, 0, 0, 0.11, 0, 0.25);

  // the horizontal beams
  part *beam = addBeam(as.get(), len, 0.18, 0.19, 0.29, 0.3, "gantryBeam");
  part *beam2 = addBeam(as.get(), len, 0.18, 0.19, 0.29, 0.3, "gantryBeam2");
  connector *beamTrack = beam->addConnector();
  beamTrack->frame = tmatrix::identity;

  // the shuttle that slides along the beam. In its coordinates, z points along
  // the rack, and -y up.
  part *shuttle =
      addBeam(as.get(), shuttleLength, 0.2, 0.21, 0.3, 0.31, "gantryShuttle");
  shuttle->getConnector(1)->frame = tmatrix(M_PI / 2, 0, 0, 0, -0.155, 0.1);
  connector *shuttleMotor = shuttle->addConnector();
  shuttleMotor->frame = tmatrix(0, M_PI / 2, 0, 0.105, 0, 0.1);

  // the vertical beam, and what guides it at the top
  part *vbeam =
      addBeam(as.get(), height, 0.184, 0.19, 0.184, 0.19, "gantryVBeam");
  connector *vbeamTrack = vbeam->addConnector();
  vbeamTrack->frame = tmatrix::identity;
  part *shuttle2 =
      addBeam(as.get(), shuttleLength, 0.2, 0.21, 0.3, 0.31, "gantryShuttle2");
  shuttle2->getConnector(0)->frame = tmatrix(M_PI / 2, 0, 0, 0, 0.155, 0.1);

  // The shuttle that moves up and down. The rest of the robot is on the side
  // that faces the end of the rack.
  part *shuttle3 =
      addBeam(as.get(), shuttleLength, 0.2, 0.21, 0.2, 0.21, "gantryShuttle3");
  shuttle3->getConnector(1)->frame = tmatrix(-M_PI / 2, 0, 0, 0, 0.105, 0.1);

  part *actuator0 = addActuator(as.get(), &act[0], &gbx[0], "gantryActuator0");
  part *actuator1 = addActuator(as.get(), &act[1], &gbx[1], "gantryActuator1");

  // connect parts
  connect.rigid(support1->getConnector(1), beam->getConnector(0));
  connect.rigid(top1, beam2->getConnector(0));
  connect.rigid(beam->getConnector(1), support2->getConnector(0));
  connect.slide(beamTrack, shuttle->getConnector(0), 0, len, lim[0]);
  connect.rigid(shuttle->getConnector(1), vbeam->getConnector(0));
  connect.rigid(vbeam->getConnector(1), shuttle2->getConnector(0));
  connect.slide(vbeamTrack, shuttle3->getConnector(0), 1, height, lim[1]);
  connect.rigid(motorMount, actuator0->getConnector(0));
  connect.rigid(shuttleMotor, actuator1->getConnector(0));

  as->addConnector(support1->getConnector(0));
  as->addConnector(shuttle3->getConnector(1));
  assignConnectorIDs();

  return connect.errors == 0;
}

int stackerGantry::initializeDependencyTable(void) {
  if (!depTab.empty()) return 0;
  // the gearboxes depend on the motors; the lengths don't depend on anything
  depTab = {{}, {0}, {}, {2}, {}, {}};
  return 1;
}

//////////////////////////////////////////////////////////////////////
// stackerTranslator
//////////////////////////////////////////////////////////////////////
paramSpec *stackerTranslator::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor", "", "motor selection (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox", "", "gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"extra-length", "m", "length beyond the rack (m)", 0, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int stackerTranslator::createGeometry(handedness which) {
  const component *temp;
  int errors = 0;
  const stackerBase *base = getStackerBase(this);
  if (!base) return 0;

  if (!context) {
    logError("stackerTranslator::createGeometry");
    logPrintf("  component context required.\n");
    return 0;
  }
  GET_COMPONENT(act, rotaryActuator, 0);
  GET_COMPONENT(gbx, gearBox, 1);
  if (errors) return 0;
  computeLinearLimits(lim, &act, &gbx);

  // get some dimensions from the stackerBase
  len = (base->ny + 3) * stackerBinWidth + getParam(2)->val;

  as = std::make_unique<assembly>();
  Connector connect(this);

  // the supports; see stackerGantry
  part *support1 = addSupport(as.get(), 0.4, "translatorSupport1");
  as->root = support1;
  support1->getConnector(0)->frame = tmatrix(
      0, M_PI, 0, 0.11, base->yc + stackerBinWidth * 1.5, stackerBaseHeight);
  support1->getConnector(1)->frame = tmatrix(-M_PI / 2, 0, 0, 0.11, 0.05, 0.25);
  connector *motorMount = support1->addConnector();
  motorMount->frame = tmatrix(M_PI / 2, 0, 0, 0.11, 0, 0.25);

  part *support2 = addSupport(as.get(), 0.4, "translatorSupport2");
  support2->getConnector(0)->frame = tmatrix(-M_PI / 2, 0, 0, 0.11, 0, 0.25);

  part *beam = addBeam(as.get(), len, 0.18, 0.19, 0.28, 0.29, "translatorBeam");
  connector *beamTrack = beam->addConnector();
  beamTrack->frame = tmatrix::identity;

  // The shuttle that slides along the beam. z points along the rack, and -y
  // away from the floor (or ceiling), where connector 1 is. The other two are
  // on the side of the motor, and on the opposite one.
  part *shuttle = addBeam(as.get(), shuttleLength, 0.2, 0.21, 0.3, 0.31,
                          "translatorShuttle");
  shuttle->getConnector(1)->frame = tmatrix(M_PI / 2, 0, 0, 0, -0.155, 0.1);
  connector *side1 = shuttle->addConnector();
  side1->frame = tmatrix(0, M_PI / 2, 0, 0.105, 0, 0.1);
  connector *side2 = shuttle->addConnector();
  side2->frame = tmatrix(0, -M_PI / 2, 0, -0.105, 0, 0.1);

  part *actuator = addActuator(as.get(), &act, &gbx, "translatorActuator");

  connect.rigid(support1->getConnector(1), beam->getConnector(0));
  connect.rigid(beam->getConnector(1), support2->getConnector(0));
  connect.slide(beamTrack, shuttle->getConnector(0), 0, len, lim);
  connect.rigid(motorMount, actuator->getConnector(0));

  as->addConnector(support1->getConnector(0));
  as->addConnector(shuttle->getConnector(1));
  as->addConnector(side1);
  as->addConnector(side2);
  assignConnectorIDs();

  return connect.errors == 0;
}

int stackerTranslator::initializeDependencyTable(void) {
  if (!depTab.empty()) return 0;
  depTab = {{}, {0}, {}};  // the gearbox depends on the motor
  return 1;
}

//////////////////////////////////////////////////////////////////////
// stackerVTranslator
//////////////////////////////////////////////////////////////////////
paramSpec *stackerVTranslator::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"sel-motor", "", "motor selection (int)", 0.0, NULL, NULL,
       "rotaryActuator"},
      {"sel-gearbox", "", "gearbox selection (int)", 0.0, NULL, NULL,
       "gearBox"},
      {"extra-height", "m", "height above the rack (m)", 0, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int stackerVTranslator::createGeometry(handedness which) {
  const component *temp;
  int errors = 0;
  const stackerBase *base = getStackerBase(this);
  if (!base) return 0;

  if (!context) {
    logError("stackerVTranslator::createGeometry");
    logPrintf("  component context required.\n");
    return 0;
  }
  GET_COMPONENT(act, rotaryActuator, 0);
  GET_COMPONENT(gbx, gearBox, 1);
  if (errors) return 0;
  computeLinearLimits(lim, &act, &gbx);

  // get some dimensions from the stackerBase
  height = (base->nz + 2) * stackerBinHeight + getParam(2)->val;

  as = std::make_unique<assembly>();
  Connector connect(this);

  part *beam =
      addBeam(as.get(), height, 0.18, 0.19, 0.28, 0.29, "vTranslatorBeam");
  as->root = beam;
  beam->getConnector(0)->frame = tmatrix(M_PI, 0, 0, 0, 0, 0);
  connector *beamTrack = beam->addConnector();
  beamTrack->frame = tmatrix::identity;

  part *shuttle = addBeam(as.get(), shuttleLength, 0.2, 0.21, 0.3, 0.31,
                          "vTranslatorShuttle");
  shuttle->getConnector(1)->frame = tmatrix(-M_PI / 2, 0, 0, 0, 0.155, 0.1);

  part *actuator = addActuator(as.get(), &act, &gbx, "vTranslatorActuator");

  connect.slide(beamTrack, shuttle->getConnector(0), 0, height, lim);
  connect.rigid(beam->getConnector(1), actuator->getConnector(0));

  as->addConnector(beam->getConnector(0));
  as->addConnector(shuttle->getConnector(1));
  assignConnectorIDs();

  return connect.errors == 0;
}

int stackerVTranslator::initializeDependencyTable(void) {
  if (!depTab.empty()) return 0;
  depTab = {{}, {0}, {}};  // the gearbox depends on the motor
  return 1;
}

//////////////////////////////////////////////////////////////////////
// stackerGripper
//////////////////////////////////////////////////////////////////////
paramSpec *stackerGripper::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"extra-length", "m", "length in addition to 0.26 m", 0.1, NULL, NULL,
       NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int stackerGripper::createGeometry(handedness which) {
  as = std::make_unique<assembly>();
  part *p = as->addPart(std::make_unique<part>());
  p->name = "stackerGripper";
  as->root = p;

  const double len = 0.26 + getParam(0)->val;

  // the blade, and a rib that supports it
  p->addMPoly(createBlock(triple(0.04, 0.006, len - 0.02), triple(0, 0, 0),
                          aluminumDensity, G_YELLOW2));
  p->addMPoly(createBlock(triple(0.005, 0.006, len - 0.07),
                          triple(0.0175, -0.006, 0), aluminumDensity,
                          G_YELLOW2));
  // the hooks
  for (const double x : {-0.01, 0.04}) {
    p->addMPoly(createBlock(triple(0.01, 0.006, 0.07), triple(x, 0, len - 0.04),
                            aluminumDensity, G_YELLOW2));
  }

  connector *c = p->addConnector(0);
  c->frame = tmatrix(0, M_PI, 0, 0.02, 0, 0);
  as->addConnector(c);

  // on top of the blade, for a joint with a vertical axis
  c = p->addConnector(1);
  c->frame = tmatrix(-M_PI / 2, 0, 0, 0.02, 0.006, 0);
  as->addConnector(c);
  assignConnectorIDs();

  // The blade points along the -x axis of the TCP, whose z axis points up from
  // the blade.
  tcpPart = p;
  q = quaternion(cos(M_PI / 4), sin(M_PI / 4) * triple(0, 1, 0)) *
      quaternion(cos(M_PI / 4), sin(M_PI / 4) * triple(-1, 0, 0));
  x = triple(0.02, 0.006, len);

  return 1;
}

void addStackerModules(void) {
  ADD_DB_TYPE(module, stackerBase, NULL);
  ADD_DB_TYPE(module, stackerGantry, stackerGantry::initializeDependencyTable);
  ADD_DB_TYPE(module, stackerTranslator,
              stackerTranslator::initializeDependencyTable);
  ADD_DB_TYPE(module, stackerVTranslator,
              stackerVTranslator::initializeDependencyTable);
  ADD_DB_TYPE(module, stackerGripper, NULL);
}
