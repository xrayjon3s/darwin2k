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
//   $Id: oldcode.cxx,v 1.3 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: oldcode.cxx,v $
//   Revision 1.3  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

  double r = act.diameter > gbx.diameter ? act.diameter/2 : gbx.diameter/2;
  double l = act.length + gbx.length;
  double t = getParam(4)->val;
  double or = computeOuterRadius(8, r, t);
  double ir;

  double ol = getParam(5)->val;  // overall length
  if (ol
    l = getParam(5)->val - t;
  }

  if (getParam(3)->val > 2*or) {
    or = getParam(3)->val/2;
    ir = or-t;
  } else ir = r;
  
  mpoly *motorPoly = makeRegularPrism(8, act.length, act.diameter/2);
  mpoly *gearboxPoly = makeRegularPrism(8, gbx.length, gbx.diameter/2);
  ptrList *tubePolys1 = makeRegularHollowPrism(8, l, or, t);
  ptrList *tubePolys2 = makeRegularHollowPrism(8, ol, or, t);
  mpoly *cap = makeRegularPrism(8, t, or);
  mpoly *lowDetailCap = makeRegularPrism(8, t, or);
  mpoly *lowDetailTube = makeRegularPrism(8, l, or);

  transformPolyCoords(cap, triple(0, 0, -t), quaternion(0));
  transformPolyCoords(lowDetailCap, triple(0, 0, -t), quaternion(0));
  transformPolyCoords(motorPoly, triple(0, 0, gbx.length), quaternion(0));

  part *p1 = new part;
  part *p2 = new part;

  as = new assembly;
  as->addPart(p1);
  as->addPart(p2);
  as->root = p1;

  p1->addMPoly(cap, mat.density);
  p1->addMPoly(gearboxPoly, gbx.density);
  p1->addMPoly(motorPoly, act.density);

  p1->addLowDetailPoly(lowDetailCap);

  for (int i = 0; i < tubePolys->n; i++) {
    p2->addMPoly((mpoly *)(tubePolys->list[i]), mat.density);
  }
  delete tubePolys;
  p2->addLowDetailPoly(lowDetailTube);

  connector *c1 = new connector(p1, 0);
  c1->frame = tmatrix(0, 0, 0, 0, 0, 0);

  connector *c2 = new connector(p2, 0);
  c2->frame = tmatrix(0, 0, 0, 0, 0, 0);

