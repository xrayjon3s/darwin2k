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
//   $Id: visPath.cxx,v 1.6 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: visPath.cxx,v $
//   Revision 1.6  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#include <globals.h>
#include <dyno.h>
#include <path.h>
#include <visPath.h>
#include <Inventor/nodes/SoSeparator.h>
#include <Inventor/nodes/SoPointSet.h>
#include <Inventor/nodes/SoLineSet.h>
#include <Inventor/nodes/SoMaterial.h>
#include <Inventor/nodes/SoCoordinate3.h>
#include <Inventor/nodes/SoDrawStyle.h>

pointDisplay::pointDisplay(void) {
  sep = new SoSeparator;
  coords = new SoCoordinate3;
  pointSet = new SoPointSet;
  material = new SoMaterial;

  sep->ref();
  sep->addChild(material);
  sep->addChild(coords);
  sep->addChild(pointSet);

  material->diffuseColor.setValue(1.0, 0.0, 0.0);
  pointSet->startIndex = 0;
  pointSet->numPoints = 0;

  coords->point.setNum(100);
}

pointDisplay::~pointDisplay(void) {
  sep->unref();
}

void pointDisplay::addPoint(triple &p) {
  int n = pointSet->numPoints.getValue();
  if (pointSet->numPoints.getValue() >= n) {
    coords->point.setNum(2*pointSet->numPoints.getValue());
  }
  coords->point.set1Value(n, p(0), p(1), p(2));
  pointSet->numPoints = n+1;
}

pathDisplay::pathDisplay(path *P) {
  sep = new SoSeparator;
  coords = new SoCoordinate3;
  lineSet = new SoLineSet;
  material = new SoMaterial;
  style = new SoDrawStyle;
  pointSet = new SoPointSet;
  p = P;

  sep->ref();
  sep->addChild(material);
  sep->addChild(coords);
  sep->addChild(lineSet);
  sep->addChild(style);
  sep->addChild(pointSet);


  material->diffuseColor.setValue(1.0, 0.8, 0.0);
  material->ambientColor.setValue(1.0, 0.8, 0.0);
  lineSet->startIndex = 0;
  lineSet->numVertices = 0;

  pointSet->startIndex = 0;
  pointSet->vertexProperty = coords;

  style->pointSize = 4;
  style->lineWidth = 2;

  //lineSet->vertexProperty = coords;
  if (p) setPath(p);
}

pathDisplay::~pathDisplay(void) {
  sep->unref();
}

void pathDisplay::setPath(path *P) {
  p = P;
  coords->point.setNum(p->np);
  lineSet->numVertices = p->np;
  pointSet->numPoints = p->np;

  update();
}

int pathDisplay::update(int &violated) {
  triple t;
  quaternion q;

  violated = 0;

  if (p->active) {
    if (p->np != coords->point.getNum()) {
      coords->point.setNum(p->np);
      lineSet->numVertices = p->np;
      pointSet->numPoints = p->np;
    }
    
    for (int i = 0; i < p->np; i++) {
      p->getPoint(i, t, q); 
      coords->point.set1Value(i, t(0), t(1), t(2));  
    }
  } else {
    coords->point.setNum(0);
  }

  return 1;
}
