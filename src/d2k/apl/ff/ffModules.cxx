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
//   $Id: ffModules.cxx,v 1.9 2002/01/31 07:51:44 xrayjones Exp $
//
// Change history:
//   $Log: ffModules.cxx,v $
//   Revision 1.9  2002/01/31 07:51:44  xrayjones
//   Plugin changes and some stuff for gcc3
//
//   Revision 1.8  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <ffLocal.h>
#pragma hdrstop

#include <synDB.h>
#include <dynoGeometry.h>
#include <components.h>
#include <matrixAux.h>

DEFINE_CLASS_ID(ffBase);
DEFINE_CLASS_ID(MEETool);

paramSpec *ffBase::getParamSpec(void) const {
  static paramSpec specs[] = {
      {"z-offset", "m", "offset of the connectors along the z axis (m)", 0.0,
       NULL, NULL, NULL},
      {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

//////////////////////////////////////////////////////////////////////
//
//  int ffBase::createGeometry(handedness which)
//
//////////////////////////////////////////////////////////////////////
int ffBase::createGeometry(handedness which) {
  double zoffset = getParam(0)->val;

  baseType = FREE_BASE;
  as = std::make_unique<assembly>();

  // create first block
  auto poly1 = createBlock(triple(0.3, 0.3, 0.3),
                           triple(-0.15, -0.15, -0.3 + zoffset), 1200, G_WHITE);
  auto poly2 = createBlock(triple(0.3, 0.3, 0.9),
                           triple(-0.15, -0.15, -1.2 + zoffset), 1200, G_BLUE2);

  poly2->pts[0] += triple(-0.15, -0.15, 0);
  poly2->pts[1] += triple(0.15, -0.15, 0);
  poly2->pts[2] += triple(0.15, 0.15, 0);
  poly2->pts[3] += triple(-0.15, 0.15, 0);
  part *p = as->addPart(std::make_unique<part>());
  p->addMPoly(std::move(poly1));
  p->addMPoly(std::move(poly2));
  p->name = "ffBase";
  connector *c = p->addConnector(0);
  c->frame = tmatrix(M_PI / 2, 0, 0, 0, -0.15, -0.15 + zoffset);

  c = p->addConnector(1);
  c->frame = tmatrix(-M_PI / 2, 0, 0, 0, 0.15, -0.15 + zoffset);
  c->rotate(tmatrix::z, M_PI);

  as->addConnector(p->getConnector(0));
  as->addConnector(p->getConnector(1));
  assignConnectorIDs();
  as->root = p;

  return 1;
}

//////////////////////////////////////////////////////////////////////
//
//  void ffBase::getInertialProperties(matrix &I, double &m, triple &com)
//
//////////////////////////////////////////////////////////////////////
void ffBase::getInertialProperties(matrix &I, double &m, triple &com) {
  I = cfg->mech->root->I;
  m = cfg->mech->root->mass;
  com = cfg->mech->root->x;
}

int MEETool::createGeometry(handedness which) {
  auto poly = makeRegularPrism(8, 0.3, 0.035, 4000, G_BLUE2);
  as = std::make_unique<assembly>();
  part *p = as->addPart(std::make_unique<part>());
  p->addMPoly(std::move(poly));
  connector *c = p->addConnector(0);
  c->frame = tmatrix(0, M_PI, 0, 0, 0, 0);
  p->name = "MEETool";

  as->root = p;
  as->addConnector(c);
  assignConnectorIDs();

  tcpPart = p;
  q = quaternion(1, 0, 0, 0);
  x = triple(0, 0, 0.300);

  return 1;
}

int initializeUserffPMDB(void) {
  printf("Adding free-flyer types.\n");
  fflush(stdout);
  ADD_DB_TYPE(module, ffBase, NULL);
  ADD_DB_TYPE(module, MEETool, NULL);
  return 1;
}

MAKE_C_DB_COVER(ffPM);
