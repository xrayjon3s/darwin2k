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

#ifndef INClinks_h
#define INClinks_h

#ifdef D2K_INTERNAL
# include <components.h>
#else
# include <darwin2k/components.h>
#endif

extern int lowDetailTubeNumSides; // used for low-detail model (joints too)

class virtualLink : public linkModule {
public:
  MAKE_COVER_FUNCTIONS(virtualLink);
  DECLARE_PARENT_CLASS(linkModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 0; }
  virtual int numConnectors(void) const { return 2; }
  virtual int requiresContext(void) const { return 0; }
};

class squarePrism : public linkModule {
public:
  MAKE_COVER_FUNCTIONS(squarePrism);
  DECLARE_PARENT_CLASS(linkModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 2; }
  virtual int numConnectors(void) const { return 2; }
  virtual int requiresContext(void) const { return 0; }
};

class elbowLink : public linkModule {
public:
  MAKE_COVER_FUNCTIONS(elbowLink);
  DECLARE_PARENT_CLASS(linkModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 1; }
  virtual int numConnectors(void) const { return 2; }
  virtual int requiresContext(void) const { return 0; }
};

class counterWeight : public linkModule {
public:
  MAKE_COVER_FUNCTIONS(counterWeight);
  DECLARE_PARENT_CLASS(linkModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 3; }
  virtual int numConnectors(void) const { return 2; }
  virtual int requiresContext(void) const { return 0; }
};

// parameters:  0 - material
//              1 - length
//              2 - outer diameter
//              3 - wall thickness

class hollowTube : public linkModule {
public:
  MAKE_COVER_FUNCTIONS(hollowTube);
  DECLARE_PARENT_CLASS(linkModule);
  material mat;
  double I, J, A;    // moments used for computing deflections
  part *p;
  double od;

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 4; }
  virtual paramSpec * getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual connectorSpec * getConnectorSpec(void) const;
  virtual int requiresContext(void) const { return 1; }
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
				 triple &trans, quaternion &rot);
  virtual double checkInternalForces(void);
};

// parameters: 0 - material
//             1 - length
//             2 - outer diameter
//             3 - wall thickness
class elbowLink2 : public linkModule {
public:
  MAKE_COVER_FUNCTIONS(elbowLink2);
  DECLARE_PARENT_CLASS(linkModule);

  material mat;
  double I, J, A;    // moments used for computing deflections

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 4; }
  virtual paramSpec * getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual connectorSpec * getConnectorSpec(void) const;
  virtual int requiresContext(void) const { return 1; }
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
				 triple &trans, quaternion &rot);
};

// parameters:  0 - material
//              1 - length
//              2 - outer diameter
//              3 - wall thickness
//              4 - fraction of length where connector is located
class rockerTube : public hollowTube {
public:
  MAKE_COVER_FUNCTIONS(rockerTube);
  DECLARE_PARENT_CLASS(hollowTube);
  
  connection *internalConnection;
  part *p2;

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 5; }
  virtual paramSpec * getParamSpec(void) const;
  virtual int numConnectors(void) const { return 3; }
  virtual connectorSpec * getConnectorSpec(void) const;
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
				 triple &trans, quaternion &rot);
  virtual double checkInternalForces(void);
};

#endif /* INClinks_h */
