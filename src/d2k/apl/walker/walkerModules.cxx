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
//   $Id: walkerModules.cxx,v 1.11 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: walkerModules.cxx,v $
//   Revision 1.11  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#define D2K_INTERNAL
#include <globals.h>
#include <dyno.h>
#include <walkerModules.h>
#include <synDB.h>
#include <dynoGeometry.h>
#include <matrixAux.h>

DEFINE_CLASS_ID(walkerGripper);

paramSpec *walkerGripper::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"notused", "", "not used", 0.0, NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

int walkerGripper::createGeometry(handedness which) {
  gripDiameter = 0.1;
  wristLength = 0.05;
  wristDiameter = 0.08;
  gripperWidth = 0.005;
  gripperThickness = 0.02;
  triple pts[5];
  mpoly *poly;

  part *wrist = createDiscPart(wristDiameter / 2, wristLength, 1700, 8,
                               G_PURPLE1, G_PURPLE1);
  connector *c = wrist->getConnector(0);

  c->frame = tmatrix(0, M_PI, 0, 0, 0, 0);
  c = new connector(wrist, 1);
  c->frame = tmatrix(M_PI, 0, -M_PI / 2, 0, 0, wristLength + gripDiameter);

  // add first portion of left finger
  pts[0] = triple(-gripperThickness / 2, 0, wristLength);
  pts[1] = triple(-gripperThickness / 2, 0, wristLength + gripDiameter / 4);
  pts[2] = triple(-gripperThickness / 2, -gripDiameter / 2,
                  wristLength + gripDiameter / 2);
  pts[3] = triple(-gripperThickness / 2, -gripDiameter / 2 - gripperWidth * 2,
                  wristLength + gripDiameter / 2);
  pts[4] = triple(-gripperThickness / 2, -wristDiameter / 2, wristLength);
  poly = extrudePolygon(5, pts, triple(gripperThickness, 0, 0), 1700, G_YELLOW2,
                        0);
  wrist->addMPoly(poly);

  // add first portion of right finger
  pts[0] = triple(gripperThickness / 2, 0, wristLength);
  pts[1] = triple(gripperThickness / 2, 0, wristLength + gripDiameter / 4);
  pts[2] = triple(gripperThickness / 2, gripDiameter / 2,
                  wristLength + gripDiameter / 2);
  pts[3] = triple(gripperThickness / 2, gripDiameter / 2 + gripperWidth * 2,
                  wristLength + gripDiameter / 2);
  pts[4] = triple(gripperThickness / 2, wristDiameter / 2, wristLength);
  poly = extrudePolygon(5, pts, triple(-gripperThickness, 0, 0), 1700,
                        G_YELLOW2, 0);
  wrist->addMPoly(poly);

  // add second portion of left finger
  pts[0] = triple(-gripperThickness / 2, -gripDiameter / 2 - gripperWidth * 2,
                  wristLength + gripDiameter / 2);
  pts[1] = triple(-gripperThickness / 2, -gripDiameter / 2,
                  wristLength + gripDiameter / 2);
  pts[2] = triple(-gripperThickness / 2, -gripDiameter / 2,
                  wristLength + gripDiameter * 1.5);
  pts[3] = triple(-gripperThickness / 2, -gripDiameter / 2 - gripperWidth,
                  wristLength + gripDiameter * 1.5);
  poly = extrudePolygon(4, pts, triple(gripperThickness, 0, 0), 1700, G_YELLOW2,
                        0);
  wrist->addMPoly(poly);

  // add second portion of right finger
  pts[0] = triple(gripperThickness / 2, gripDiameter / 2 + gripperWidth * 2,
                  wristLength + gripDiameter / 2);
  pts[1] = triple(gripperThickness / 2, gripDiameter / 2,
                  wristLength + gripDiameter / 2);
  pts[2] = triple(gripperThickness / 2, gripDiameter / 2,
                  wristLength + gripDiameter * 1.5);
  pts[3] = triple(gripperThickness / 2, gripDiameter / 2 + gripperWidth,
                  wristLength + gripDiameter * 1.5);
  poly = extrudePolygon(4, pts, triple(-gripperThickness, 0, 0), 1700,
                        G_YELLOW2, 0);
  wrist->addMPoly(poly);

  as = new assembly;

  as->addPart(wrist);

  as->addConnector(wrist->getConnector(0));
  assignConnectorIDs();

  tcpPart = wrist;
  tmatrix &frame = wrist->getConnector(1)->frame;
  decomposeTmatrix(q, x, frame);
  /*
  q = tmatrixToQuaternion(frame);
  x = triple(frame[0][3], frame[1][3], frame[2][3]);
  */
  as->root = wrist;

  return 1;
}

int initializeUserPMDB(void) {
  printf("Adding walker types.\n");
  fflush(stdout);
  ADD_DB_TYPE(module, walkerGripper, NULL);
  return 1;
}

MAKE_C_DB_COVER(PM);
