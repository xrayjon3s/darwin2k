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
//   $Id: links.h,v 1.17 2003/07/08 05:54:02 xrayjones Exp $
//
// Change history:
//   $Log: links.h,v $
//   Revision 1.17  2003/07/08 05:54:02  xrayjones
//   foo
//
//   Revision 1.16  2003/02/12 19:11:09  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.15  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INClinks_h
#define INClinks_h

#ifdef D2K_INTERNAL
#include <dyno.h>
#include <components.h>
#include <configuration.h>
#else
#include <darwin2k/dyno.h>
#include <darwin2k/components.h>
#include <darwin2k/configuration.h>
#endif

/** @name links.h
 * @memo Darwin2k modules for links (internal robot parts with no degrees
 * of freedom)
 */

//@{

/** A link with no geometry, allowing multiple references to subgraphs
 * that can be varied by the synthesizer.  This module is useful when
 * the user wants to force the synthesizer to duplicate a particular
 * subgraph (e.g. a leg in a walking robot), but does not want to force
 * the synthesizer to use any particular module as the root of the subgraph.
 * The virtualLink can be used as the root of the subgraph (with multiple
 * incoming const attachments), allowing the child module(s) of the virtual
 * link to be replaced by the synthesizer.  This module is not needed when
 * only performing simulations, not synthesis.
 */
class virtualLink : public linkModule {
 public:
  MAKE_COVER_FUNCTIONS(virtualLink);
  DECLARE_PARENT_CLASS(linkModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 0; }
  virtual int numConnectors(void) const { return 2; }
  virtual int requiresContext(void) const { return 0; }
};

/** A link with no geometry, but with 3 connectors to form a T-junction.
 * Parameters:
 * <ul>
 * <li>0 - bend angle between left and right connectors
 * </ul>
 */
class virtualTee : public linkModule {
 public:
  MAKE_COVER_FUNCTIONS(virtualTee);
  DECLARE_PARENT_CLASS(linkModule);

  double bendAngle;

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 1; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 3; }
  virtual int requiresContext(void) const { return 0; }
};

/** A link with no geometry, but with 2 connectors at an angle.
 * Parameters:
 * <ul>
 * <li>0 - bend angle between connectors
 * </ul>
 */
class virtualElbow : public linkModule {
 public:
  MAKE_COVER_FUNCTIONS(virtualElbow);
  DECLARE_PARENT_CLASS(linkModule);

  double bendAngle;

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 1; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual int requiresContext(void) const { return 0; }
};

/**
 * A link that reads its geometry from a file.
 * Parameters:
 * <ul>
 * <li> 0 - fileGeometry component selection
 * <li> 1 - material selection
 * </ul>
 */
class genericLink : public linkModule {
 public:
  fileGeometry geo;
  material mat;
  std::vector<connectorSpec> specs;
  std::vector<std::string> specNames;
  int _numConnectors;

  MAKE_COVER_FUNCTIONS(genericLink);
  DECLARE_PARENT_CLASS(linkModule);

  genericLink(void);
  ~genericLink(void);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 2; }
  virtual int numConnectors(void) const { return _numConnectors; }
  virtual int requiresContext(void) const { return 1; }
  virtual paramSpec *getParamSpec(void) const;
  virtual const connectorSpec *getConnectorSpec(void) const;
};

/// Not yet finished
class squarePrism : public linkModule {
 public:
  MAKE_COVER_FUNCTIONS(squarePrism);
  DECLARE_PARENT_CLASS(linkModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 2; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual int requiresContext(void) const { return 0; }
};

/// Not yet finished
class elbowLink : public linkModule {
 public:
  MAKE_COVER_FUNCTIONS(elbowLink);
  DECLARE_PARENT_CLASS(linkModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 1; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual int requiresContext(void) const { return 0; }
};

/// parameters: 0 - x size (m)
///             1 - y size (m)
///             2 - z size (m)
///             3 - mass (kg)
class counterWeight : public linkModule {
 public:
  MAKE_COVER_FUNCTIONS(counterWeight);
  DECLARE_PARENT_CLASS(linkModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 4; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual int requiresContext(void) const { return 0; }
};

// parameters:  0 - material
//              1 - length
//              2 - outer diameter
//              3 - wall thickness

/** A hollow link with cylindrical cross-section.  The hollowTube class
 * can compute deflections and structural safety factors during simulation.
 * <br>
 * Parameters:
 * <ul>
 * <li>0 - material (component selection)
 * <li>1 - length
 * <li>2 - outer diameter
 * <li>3 - wall thickness
 * </ul>
 */

class hollowTube : public linkModule {
 public:
  MAKE_COVER_FUNCTIONS(hollowTube);
  DECLARE_PARENT_CLASS(linkModule);
  material mat;
  double I, J, A;  // moments used for computing deflections
  part *p;
  double od;

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 4; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int requiresContext(void) const { return 1; }
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                 triple &trans, quaternion &rot);
  virtual double checkInternalForces(void);
};

/** A hollow link with cylindrical cross-section, and with variable connector
 * orientations. This class can compute deflections and structural
 * safety factors during simulation.
 * <br>
 * Parameters:
 * <ul>
 * <li>0 - material (component selection)
 * <li>1 - length
 * <li>2 - outer diameter
 * <li>3 - wall thickness
 * <li>4 - tilt angle of connector at base
 * <li>5 - tilt angle of connector at tip
 * <li>6 - twist angle between connectors
 * <li>7 - indicates whether tip tilt angle is absolute (0) or relative to base
 * tilt angle (1)
 * </ul>
 */

class angledHollowTube : public hollowTube {
 public:
  MAKE_COVER_FUNCTIONS(angledHollowTube);
  DECLARE_PARENT_CLASS(hollowTube);

  double baseTiltAngle;
  double tipTiltAngle;
  double twistAngle;
  int tilt2IsRelative;

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 8; }
  virtual paramSpec *getParamSpec(void) const;
};

/** A module representing a link with a 90 degree bend.
 * <p>
 * Parameters:
 * <ul>
 * <li>0 - material
 * <li>1 - length
 * <li>2 - outer diameter
 * <li>3 - wall thickness
 * </ul>
 */
class elbowLink2 : public linkModule {
 public:
  MAKE_COVER_FUNCTIONS(elbowLink2);
  DECLARE_PARENT_CLASS(linkModule);

  material mat;
  double I, J, A;  // moments used for computing deflections

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 4; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 2; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int requiresContext(void) const { return 1; }
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                 triple &trans, quaternion &rot);
};

/** A tube with three connectors, useful for rover suspensions.
 * <p>
 * Parameters:
 * <ul>
 * <li>0 - material
 * <li>1 - length
 * <li>2 - outer diameter
 * <li>3 - wall thickness
 * <li>4 - fraction of length where center connector is located
 * <ul>
 */
class rockerTube : public hollowTube {
 public:
  MAKE_COVER_FUNCTIONS(rockerTube);
  DECLARE_PARENT_CLASS(hollowTube);

  connection *internalConnection;
  part *p2;

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 5; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numConnectors(void) const { return 3; }
  virtual const connectorSpec *getConnectorSpec(void) const;
  virtual int computeDeflections(ownerSegment *ms, linkForceContext *lf,
                                 triple &trans, quaternion &rot);
  virtual double checkInternalForces(void);
};

//@}
#endif /* INClinks_h */
