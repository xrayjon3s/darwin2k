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
//   $Id: payload.cxx,v 1.4 2005/08/16 17:50:55 xrayjones Exp $
//
// Change history:
//   $Log: payload.cxx,v $
//   Revision 1.4  2005/08/16 17:50:55  xrayjones
//   Fixing payload stuff
//
//   Revision 1.3  2003/02/12 21:17:00  xrayjones
//   Fixing header dependencies.
//
//   Revision 1.2  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.14  2002/01/28 06:24:11  xrayjones
//   More fixes for free-flyer demo
//
//   Revision 1.13  2002/01/25 23:27:10  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.12  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//////////////////////////////////////////////////////////////////////

#include <d2kLocal.h>
#include <payload.h>
#include <paramParser.h>
#include <dynoCollision.h>
#include <dynoGeometry.h>
#include <d2kSimulator.h>

DEFINE_CLASS_ID(payload);

payload::payload(void) {
  l = NULL;
  m = NULL;
  initialQ = 0;
  originPos = 0;
  collisionFlags = 0;
  dc = NULL;
  addToDS = 1;
}

payload::~payload(void) = default;

int payload::readParams(paramParser *ps) {
  const char *geometryFilename;

  ps->QGET_INT(verboseLevel);
  if (readFromFile() && !ps->GET_STRING(geometryFilename)) {
    if (verboseLevel >= SO_ERRORS) {
      logError("Couldn't read geometryFilename from parser.\n");
    }

    return 0;
  }
  ps->QGET_QUANTITY(originPos, "m");
  ps->QGET_QUATERNION(initialQ);
  ps->QGET_INT(collisionFlags);
  if (!ps->GET_INT(addToDS)) {
    logPrintf("'int addToDS' must be specified for payloads.\n");
    return 0;
  }
  normalize(initialQ);

  return (!readFromFile() || initFromFile(geometryFilename));
}

//////////////////////////////////////////////////////////////////////
//
// int payload::setVariables(const std::vector<param *> *taskParams)
//
//////////////////////////////////////////////////////////////////////
int payload::setVariables(const std::vector<taskParamRecord *> *taskParams) {
  for (int i = 0; i < isize(*taskParams); i++) {
    const taskParamRecord *taskParam = (*taskParams)[i];
    const param *p = taskParam->p;
    const char *varname = taskParam->varName.c_str();

    if (!strcmp(varname, "originX")) {
      originPos(0) = p->val;
    } else if (!strcmp(varname, "originY")) {
      originPos(1) = p->val;
    } else if (!strcmp(varname, "originZ")) {
      originPos(2) = p->val;
    } else if (!strcmp(varname, "initialR")) {
      initialQ.w() = p->val;
    } else if (!strcmp(varname, "initialI")) {
      initialQ.x() = p->val;
    } else if (!strcmp(varname, "initialJ")) {
      initialQ.y() = p->val;
    } else if (!strcmp(varname, "initialK")) {
      initialQ.z() = p->val;
    }
  }

  normalize(initialQ);
  if (m) m->setPoseFromJoints(initialQ, originPos);
  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//  void payload::updatePose(triple &xtool, quaternion &qtool)
//
//  update x and q given (xtool, qtool) and (xrel, qrel) using the
//  the following formulae:
//
//   x = xtool + Rtool*Rrel*xrel
//   R = Rtool*Rrel    (q = qtool*qrel)
//
//  also computes I given q and Ibody
//
//////////////////////////////////////////////////////////////////////
void payload::updatePose(triple &xtool, quaternion &qtool) {
  // l->r is still the previous orientation, so it can't be used here
  quaternion q = qtool * qrel;
  setComPose(q, xtool + q * xrel * (~q));
}

//////////////////////////////////////////////////////////////////////
//
//  void payload::computeToolCoords(triple &xtool, quaternion &qtool) {
//
//   given current x and q, and xtool and qtool, compute xrel and qrel
//   (x and q relative to tool frame) w/ the following formulae:
//
//   x = xtool + Rtool*Rrel*xrel
//   R = Rtool*Rrel    (Q = qtool*qrel)
//
//   --> qrel = (qtool^-1) * Q
//   --> xrel = (Rtool*Rrel)^-1 * (x-xtool)
//            = R^-1 * (x-xtool)
//            = (Q^-1)*(x-xtool)*Q
//
//////////////////////////////////////////////////////////////////////
void payload::computeToolCoords(triple &xtool, quaternion &qtool) {
  qrel = (~qtool) * l->Q;
  xrel = (~l->Q) * (l->x - xtool) * l->Q;
}

//////////////////////////////////////////////////////////////////////
//
// int payload::alignConnectorToPose(triple &xtool, quaternion &qtool,
//                                   int cnId)
//
//   compute x, q, qrel, and xrel such that connector cnId is aligned
//   to xtool, qtool.  this should be called once when the payload is
//   to be aligned to a new tool; update() can then be called to update
//   the payload's pose (i.e. x and q) as the tool moves
//
//////////////////////////////////////////////////////////////////////
int payload::alignConnectorToPose(triple &xtool, quaternion &qtool, int cnId) {
  connector *c = getConnectorById(cnId);

  if (!c) {
    if (verboseLevel >= SO_ERRORS) {
      logError("payload::alignConnectorToPose");
      logPrintf("  Couldn't find connector (id = %d) in\n", cnId);
    }
    return 0;
  }

  // Tc = c's frame relative to link's x
  tmatrix Tc = c->frame;
  // Tc is now relative to the origin; adjust it to be relative to x
  Tc[0][3] -= l->com(0);
  Tc[1][3] -= l->com(1);
  Tc[2][3] -= l->com(2);

  if (verboseLevel >= SO_INFO) {
    logPrintf("Tc: \n");
    Tc.print(stdout);
  }

  // compose Ttool from xtool and qtool
  tmatrix Ttool;
  Ttool = qtool;  // matrixToTmatrix(Ttool, matrix(qtool));
  Ttool[0][3] = xtool(0);
  Ttool[1][3] = xtool(1);
  Ttool[2][3] = xtool(2);
  if (verboseLevel >= SO_INFO) {
    logPrintf("Ttool: \n");
    Ttool.print(stdout);
  }

  // we want (x, R(q)) = Ttool*(Tc^-1);
  Tc.invert();
  Ttool = Ttool * Tc;

  l->r = Ttool;
  decomposeTmatrix(l->Q, l->x, Ttool);

  decomposeTmatrix(qrel, xrel, Tc);

  computeWorldspaceInertia(l->r, l->I, l->Ibody);

  computeToolCoords(xtool, qtool);

  setComPose(l->Q, l->x);

  return 1;
}

// setPoseFromJoints() expects the position of the link's origin
void payload::setComPose(const quaternion &q, const triple &x) {
  if (m) m->setPoseFromJoints(q, x - q * l->com * (~q));
}

connector *payload::getConnectorById(int id) {
  for (int i = 0; i < isize(connectors); i++) {
    if (connectors[i]->id == id) {
      return connectors[i];
    }
  }
  return NULL;
}

int payload::initFromFile(const char *filename) {
  int i, k, numConnectors, numPolys;
  double density;

  auto as = std::make_unique<assembly>();
  part *p = as->addPart(std::make_unique<part>());
  as->root = p;

  FILE *fp = fopen(filename, "r");
  if (!fp) {
    if (verboseLevel >= SO_ERRORS) {
      logError("payload::initFromFile");
      logPrintf("  couldn't open payload file %s\n", filename);
    }
    return 0;
  }

  // create & read connectors
  if (fscanf(fp, "%d", &numConnectors) != 1) {
    if (verboseLevel >= SO_ERRORS) {
      logError("payload::initFromFile");
      logPrintf("  couldn't read number of connectors from payload file %s.\n",
                filename);
    }
    return 0;
  }

  for (i = 0; i < numConnectors; i++) {
    connector *c = p->addConnector(i);
    if (!c->frame.read(fp)) {
      if (verboseLevel >= SO_ERRORS) {
        logError("payload::initFromFile");
        logPrintf(
            "  couldn't read connector %d's frame from payload file %s.\n", i,
            filename);
      }
    }
    connectors.push_back(c);
    as->addConnector(c);
  }

  // create & read polyhedra
  if (fscanf(fp, "%d", &numPolys) != 1) {
    if (verboseLevel >= SO_ERRORS) {
      logError("payload::initFromFile");
      logPrintf("  couldn't read number of polyhedra from payload file %s.\n",
                filename);
    }
    return 0;
  }

  for (k = 0; k < numPolys; k++) {
    std::unique_ptr<mpoly> mp = readMPoly(fp);

    if (!mp) {
      logError("payload::initFromFile");
      logPrintf("  couldn't mpoly %d from file %s.\n", k, filename);
      return 0;
    }
    p->addMPoly(std::move(mp));
  }

  ownedMech = assembly::connectParts(std::move(as), mechanism::FREE_BASE);
  m = ownedMech.get();
  l = m->root;

  if (verboseLevel >= SO_INFO) {
    logPrintf("payload %s mass = %g\n", label.c_str(), l->mass);
  }
  return 1;
}

int payload::simInit(d2kSimulator *sim) { return d2kComponent::simInit(sim); }

int payload::init(std::vector<configuration *> *Cfgs) {
  int i;

  if (!d2kComponent::init(Cfgs)) {
    return 0;
  }

  m->setPoseFromJoints(initialQ, originPos);

  if (addToDS) {
    if (!sim->ds->addMechanism(std::move(ownedMech))) {
      logError("payload::init");
      logPrintf("  error adding mechanism to dynamic system\n");
      return 0;
    }
  }

  dc = NULL;

  for (i = 0; i < sim->ds->numObjects(); i++) {
    dynoObject *obj = sim->ds->getObject(i);
    if (IS_OF_TYPE(obj, dynoContactor, 1)) {
      dc = (dynoContactor *)obj;
    }
  }

  if (collisionFlags && dc) {
    dc->addLink(l, dynoContactor::POINT, 0, 0, collisionFlags);
  }

  return 1;
}

int payload::cleanup(void) {
  if (m && m->ds) {
    ownedMech = m->ds->removeMechanism(m);
    if (!ownedMech) {
      logError("payload::cleanup");
      logPrintf("  error removing mechanism from dynamicSystem\n");
      return 0;
    }
  }
  return 1;
}
