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
//   $Id: tools.cxx,v 1.8 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: tools.cxx,v $
//   Revision 1.8  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <modLocal.h>
#pragma hdrstop
#include <tools.h>

DEFINE_CLASS_ID(simpleTool);
DEFINE_CLASS_ID(palletFork);

paramSpec *simpleTool::getParamSpec(void) const {
  static paramSpec specs[] = {{"dim", "m", "size (m)", 1.0, NULL, NULL, NULL},
                              {NULL, NULL, NULL, 0.0, NULL, NULL, NULL}};
  return specs;
}

const connectorSpec *simpleTool::getConnectorSpec(void) const {
  static connectorSpec specs[] = {{"connector", "connector to tether"},
                                  {NULL, NULL}};
  return specs;
}

int simpleTool::createGeometry(handedness which) {
  double dim = getParam(0)->val;

  as = std::make_unique<assembly>();
  part *block =
      as->addPart(createBlockPart(triple(dim / 2, dim / 2, dim), 400, G_BLUE2));
  block->name = "simpleTool";

  as->addConnector(block->getConnector(1));
  assignConnectorIDs();

  tcpPart = block;
  q = quaternion(1, 0, 0, 0);
  x = triple(dim / 4, dim / 4, dim);
  as->root = block;

  return 1;
}

const connectorSpec *palletFork::getConnectorSpec(void) const {
  static connectorSpec specs[] = {{"connector", "connector to palletFork"},
                                  {NULL, NULL}};
  return specs;
}

int palletFork::createGeometry(handedness which) {
  int errors = 0;
  as = std::make_unique<assembly>();
  part *leftFork =
      as->addPart(createBlockPart(triple(0.25, 0.05, 1.5), 1400, G_ORANGE2));
  part *rightFork =
      as->addPart(createBlockPart(triple(0.25, 0.05, 1.5), 1400, G_ORANGE2));
  part *plate =
      as->addPart(createBlockPart(triple(1.6, 1.2, 0.02), 500, G_ORANGE2));

  plate->name = "palletForkPlate";
  leftFork->name = "palletForkLeft";
  rightFork->name = "palletForkRight";

  as->root = plate;

  connector *leftForkConnector = plate->addConnector();
  connector *rightForkConnector = plate->addConnector();

  leftForkConnector->frame = tmatrix(0, M_PI, 0, 0.3, 0.025, 0.02);
  rightForkConnector->frame = tmatrix(0, M_PI, 0, 1.3, 0.025, 0.02);

  connection::create(leftForkConnector, leftFork->getConnector(0), 0, errors);
  connection::create(rightForkConnector, rightFork->getConnector(0), 1, errors);

  plate->getConnector(0)->frame = tmatrix(0, M_PI, 0, 0.8, 0.15, 0);
  as->addConnector(plate->getConnector(0));
  assignConnectorIDs();

  tcpPart = plate;
  matrix3 rot;

  for (int i = 0; i < 3; i++) {
    for (int j = 0; j < 3; j++) {
      rot(i, j) = 0.0;
    }
  }
  rot(2, 0) = 1.0;
  rot(0, 1) = 1.0;
  rot(1, 2) = 1.0;

  q = rot;
  x = triple(0.8, 0.05, 1.5);

  return (errors == 0);
}
