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

#include <mechLocal.h>
#pragma hdrstop


//////////////////////////////////////////////////////////////////////////
// part class functions
//////////////////////////////////////////////////////////////////////////

/////////////////////////////////////////////////////////////////////////////
//
// Constructor.  Creates empty lists and initializes important fields.
//
/////////////////////////////////////////////////////////////////////////////
part::part(void) {
  numConnectors = 0;
  as = NULL;
  parent = NULL;
  root = NULL;
  l = NULL;
  name = NULL;
  mod = NULL;

  bpolyList = NULL;
  dpolyList = NULL;
  mpolys = new ptrList(2);
  seps = new ptrList(2);
  children = new ptrList(2);
  connectors = new ptrList(2);
}

/////////////////////////////////////////////////////////////////////////////
//
// Destructor.  Frees lists allocated by constructor, and the elements
// in the lists.
//
/////////////////////////////////////////////////////////////////////////////
part::~part(void) {
  int i;
  connector *c;

  for (i = 0; i < connectors->n; i++) {
    c = getConnector(i);
    delete c;
    i--; // connector destructor removes the connector from the list
  }


  for (i = 0; i < children->n; i++) {
    getPart(children, i)->parent = NULL;
  }

  if (mpolys) {
    for (i = 0; i < mpolys->n; i++) {
      delete getMPoly(i);
    }
  }

  if (boundingPolys) {
    for (i = 0; i < boundingPolys->n; i++) {
      delete getLowDetailMPoly(i);
    }

    delete boundingPolys;
  }

  if (displayPolys) {
    for (i = 0; i < displayPolys->n; i++) {
      delete getBoundingPoly(i);
    }

    delete displayPolys;
  }

  if (parent) parent->children->removePtr(this);
  if (as) as->parts->removePtr(this);
  if (l) l->parts->removePtr(this);

  if (mpolys) delete mpolys; 
  if (seps) delete seps;
  delete children;
  delete connectors;
}

quaternion part::convertToLinkCoords(quaternion &partQ) {
  tmatrix rot(partQ); 
  rot = toOrigin*rot;

  quaternion toOriginQ(toOrigin);
  quaternion qlink2 = toOriginQ*partQ;

  quaternion qlink(rot); 
  if (abs(qlink2-qlink) > 1e-6) {
    logPrintf("ARGH - convertToLinkCoords\n");
    PRINT_QUATERNION(qlink);
    PRINT_QUATERNION(qlink2);
  }
  return qlink;
}
