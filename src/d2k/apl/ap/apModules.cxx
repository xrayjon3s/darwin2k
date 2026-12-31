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
//   $Id: apTypes.cxx,v 1.6 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: apTypes.cxx,v $
//   Revision 1.6  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <configuration.h>
#include <dynoGeometry.h>
#include <matrixAux.h>
#include <apModules.h>
#include <synDB.h>

DEFINE_CLASS_ID(antennaChassis);

paramSpec *antennaChassis::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"chassis-type", "", "conventional, Nomad, or rocker-bogie", 0, NULL,
       NULL, NULL},
      {"wheelbase", "m", "distance between front and rear wheels (m)", 1.5,
       NULL, NULL, NULL},
      {"radius", "", "relative wheel radius, from 0 to 1", 0.5, NULL, NULL,
       NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int antennaChassis::createGeometry(handedness which) {
  int errors = 0;
  baseType = FREE_BASE;
  whichType = getParam(0)->ival % 3;
  wheelbase = getParam(1)->val;
  wheelSep = wheelbase;

  const int numWheels = whichType == 2 ? 6 : 4;
  if (numWheels == 6) {
    wheelRadius = (getParam(2)->val * 0.15 + 0.1) * wheelbase;
  } else {
    wheelRadius = (getParam(2)->val * 0.2 + 0.2) * wheelbase;
  }

  const double length = wheelbase + wheelRadius * 2.0 / 3.0;
  const double width = (wheelSep - wheelRadius) * 0.8;
  const double height = wheelbase * 0.2;

  as = std::make_unique<assembly>();
  part *p1 =
      as->addPart(createBlockPart(triple(width, length, height), 600, G_GREY1));
  p1->name = "antennaChassisBase";
  as->root = p1;

  stablePt.x = triple(width / 2, length / 2, -wheelRadius * 2 / 3);
  stablePt.p = p1;

  // The wheels, from the rear to the front; those with even numbers are on the
  // left side. A block has two connectors.
  supportPts.resize(numWheels);
  while (p1->numConnectors() < numWheels) p1->addConnector();
  for (int i = 0; i < numWheels; i++) {
    const bool isLeft = i % 2 == 0;
    const double y =
        wheelRadius / 3 + wheelbase * (i / 2) / (numWheels / 2 - 1);
    p1->getConnector(i)->frame =
        tmatrix(0, isLeft ? M_PI / 2 : -M_PI / 2, 0, isLeft ? 0 : width, y,
                wheelRadius / 3);

    part *wheel = as->addPart(
        createDiscPart(wheelRadius, wheelRadius, 100, 16, G_YELLOW1, G_GREY2));
    wheel->name = "antennaChassisWheel";
    part *spar = as->addPart(
        createBlockPart(triple(wheelRadius * 2 / 3, wheelRadius * 2 / 3,
                               wheelSep / 2 - wheelRadius / 2 - width / 2),
                        600, G_GREY1));
    spar->name = "antennaChassisSpar";
    spar->getConnector(0)->rotate(tmatrix::x, M_PI);
    connection::create(wheel->getConnector(0), spar->getConnector(0), 0,
                       errors);
    connection::create(p1->getConnector(i), spar->getConnector(1), 0, errors);

    // go around the base
    bodyPoint &pt = supportPts[isLeft ? i / 2 : numWheels - 1 - i / 2];
    pt.p = p1;
    pt.x = triple(isLeft ? width / 2 - wheelSep / 2 : width / 2 + wheelSep / 2,
                  y, -2 * wheelRadius / 3);
  }

  // attachment point for the antenna
  connector *c = p1->addConnector();
  c->frame = tmatrix(0, 0, 0, width / 2, length / 2, height);
  as->addConnector(c);
  assignConnectorIDs();

  // point between front wheels
  refPt = triple(width / 2, length - wheelRadius / 3, -2 * wheelRadius / 3);

  controlPts.resize(2);
  controlPts[0].x = refPt;
  controlPts[0].p = p1;
  controlPts[1].x = triple(width / 2, wheelRadius / 3, -2 * wheelRadius / 3);
  controlPts[1].p = p1;

  return errors == 0;
}

int initializeUserapPMDB(void) {
  printf("Adding antenna pointing types.\n");
  fflush(stdout);
  ADD_DB_TYPE(module, antennaChassis, NULL);
  return 1;
}

MAKE_C_DB_COVER(apPM);
