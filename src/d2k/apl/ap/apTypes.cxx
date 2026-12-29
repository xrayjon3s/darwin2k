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

#include <globals.h>
#include <configuration.h>
#include <dynoGeometry.h>
#include <matrixAux.h>
#include <bases.h>
#include <apTypes.h>
#include <synDB.h>

DEFINE_CLASS_ID(antennaChassis)

//////////////////////////////////////////////////////////////////////
//
// void antennaChassis::createGeometry(handedness which)
//   parameters:
//   0 - type (ival).  0 = conventional, 1 = nomad, 2 = rocker-bogie
//   1 - wheelbase
//   2 - wheel radius (depends on wheelbase & type, ranges from 0 to 1)
//
//////////////////////////////////////////////////////////////////////
int antennaChassis::createGeometry(handedness which) {
  int numWheels;

  wheelbase = getParam(1)->val;
  wheelSep = wheelbase;

  switch ((getParam(0)->ival) % 3) {
    case 0:
      numWheels = 4;
      whichType = conventional;
      wheelRadius = ((getParam(2)->val) * 0.2 + 0.2) * wheelbase;
      break;
    case 1:
      numWheels = 4;
      whichType = nomad;
      wheelRadius = ((getParam(2)->val) * 0.2 + 0.2) * wheelbase;
      break;
    case 2:
      numWheels = 6;
      whichType = rockerBogie;
      wheelRadius = ((getParam(2)->val) * 0.15 + 0.1) * wheelbase;
      break;
  }
  part **wheels = new part *[numWheels];
  part **spars = new part *[numWheels];

  double length = wheelbase + wheelRadius * 2.0 / 3.0;
  double width = (wheelSep - wheelRadius) * 0.8;
  double height = getParam(1)->val * 0.2;

  printf("type: %d\n", whichType);
  printf("# wheels: %d\n", numWheels);
  printf("wheelbase: %.1f\n", wheelbase);
  printf("length:    %.1f\n", length);
  printf("wheelSep: %.1f\n", wheelSep);
  printf("wheelRadius: %.1f\n", wheelRadius);

  as = new assembly;

  // create first block
  part *p1 = createBlockPart(triple(width, length, height), 600, G_GREY1);

  as->addPart(p1);

  stablePt.x = triple(width / 2, length / 2, -wheelRadius * 2 / 3);
  stablePt.p = p1;

  numSupportPts = 0;
  numBoundingPts = 0;

  // create wheels and spars
  for (int i = 0; i < numWheels; i++) {
    wheels[i] = createDiscPart(wheelRadius, wheelRadius, 100, 16, G_YELLOW1);

    spars[i] =
        createBlockPart(triple(wheelRadius * 2 / 3, wheelRadius * 2 / 3,
                               wheelSep / 2 - wheelRadius / 2 - width / 2),
                        600, G_GREY1);
    spars[i]->getConnector(0)->rotate(tmatrix::x, M_PI);
    as->addPart(wheels[i]);
    as->addPart(spars[i]);

    connection::makeConnection(connection::RIGID, wheels[i]->getConnector(0),
                               spars[i]->getConnector(0));
  }

  // attachment point for left rear wheel spar
  p1->getConnector(0)->frame =
      tmatrix(0, M_PI / 2, 0, 0, wheelRadius / 3, wheelRadius / 3);

  // attachment point for right rear wheel spar
  p1->getConnector(1)->frame =
      tmatrix(0, -M_PI / 2, 0, width, wheelRadius / 3, wheelRadius / 3);

  // attachment point for left front wheel spar--need to create a
  // new connector
  connector *lfront = new connector(p1);
  lfront->frame =
      tmatrix(0, M_PI / 2, 0, 0, length - wheelRadius / 3, wheelRadius / 3);

  // attachment point for left front wheel spar--need to create a
  // new connector
  connector *rfront = new connector(p1);
  rfront->frame = tmatrix(0, -M_PI / 2, 0, width, length - wheelRadius / 3,
                          wheelRadius / 3);

  if (numWheels == 6) {
    // attachment point for left front wheel spar--need to create a
    // new connector
    connector *lmiddle = new connector(p1);
    lmiddle->frame = tmatrix(0, M_PI / 2, 0, 0, length / 2, wheelRadius / 3);

    // attachment point for left front wheel spar--need to create a
    // new connector
    connector *rmiddle = new connector(p1);
    rmiddle->frame =
        tmatrix(0, -M_PI / 2, 0, width, length / 2, wheelRadius / 3);
  }

  // attachment point for antenna
  connector *c = new connector(p1);
  c->frame = tmatrix(0, 0, 0, width / 2, length * 0.5, height);

  // attach wheel spars
  for (i = 0; i < numWheels; i++) {
    connection::makeConnection(connection::RIGID, p1->getConnector(i),
                               spars[i]->getConnector(1));
  }

  as->addConnector(c);
  as->root = p1;

  // point between front wheels
  refPt = triple(width / 2, length - wheelRadius / 3, -2 * wheelRadius / 3);

  numControlPts = 2;
  controlPts = new bodyPoint[2];
  controlPts[0].x =
      triple(width / 2, length - wheelRadius / 3, -2 * wheelRadius / 3);
  controlPts[0].p = p1;
  controlPts[1].x = triple(width / 2, wheelRadius / 3, -2 * wheelRadius / 3);
  controlPts[1].p = p1;

  wheelbase = length - wheelRadius * 2.0 / 3.0;
  wheelSep = width;

  delete[] wheels;
  delete[] spars;

  assignConnectorIDs();

  return 1;
}

int initializeUserPMDB(void) {
  printf("Adding classes for antenna evaluator.\n");
  fflush(stdout);

  ADD_DB_TYPE(module, antennaChassis, NULL);

  return 1;
}
