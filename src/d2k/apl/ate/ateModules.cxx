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

#include <systemIncs.h>
#include <configuration.h>
#include <geometry.h>
#include <ateModules.h>

DEFINE_CLASS_ID(srrWheel);

int srrWheel::createGeometry(module::handedness which) {
  float width = 0.0762;
  float radius = 0.2015/2;
  float thickness = 0.01;
  float density = 500;  // wild guess!

  ptrList *rim = makeRegularHollowPrism(16, width, radius, thickness, density,
				   G_GREY1, 1);
  mpoly *lowDetail = makeRegularPrism(16, width, radius, density,
				     G_GREY1, 1, 0);
  part *p = new part;

  p->addMPolyList(rim);
  p->addLowDetailMPoly(lowDetail);

  connector *c = new connector(p);
  c->frame = tmatrix(0, 0, 0, 0, 0, thickness);
  p->numConnectors = 1;

  as = new assembly;
  as->addPart(p);
  as->root = p;
  tcpPart = p;
  as->connectors->addPtr(p->getConnector(0));
  assignConnectorIDs();

  return 1;
}

void srrWheel::computeWheelTransforms(void) {
  // get the link->world transformation; use worldToWheel as temp variable
  tcpPart->l->getOriginPose(worldToWheel);
  wheelToWorld = worldToWheel*tcpPart->toOrigin;

  worldToWheel = wheelToWorld;
  worldToWheel.invert();
}

