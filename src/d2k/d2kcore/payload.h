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
//   $Id: payload.h,v 1.2 2003/02/12 18:45:18 xrayjones Exp $
//
// Change history:
//   $Log: payload.h,v $
//   Revision 1.2  2003/02/12 18:45:18  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.11  2002/01/28 06:24:11  xrayjones
//   More fixes for free-flyer demo
//
//   Revision 1.10  2002/01/25 23:27:10  xrayjones
//   Massive changes - multi-cfg
//
//   Revision 1.9  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//////////////////////////////////////////////////////////////////////

/*MAKEDOC++*/

#ifndef INCpayload_h
#define INCpayload_h

#ifdef D2K_INTERNAL
#include <d2kComponent.h>
#include <configuration.h>
#else
#include <darwin2k/d2kComponent.h>
#include <darwin2k/configuration.h>
#endif

class cdBody;
class dynoContactor;
class d2kSimulator;

/** A class for single-rigid-body payloads.
 * The payload class represents payloads that can be attached to
 * a robot's end effector.  Each payload is a single rigid body
 * (though possibly composed of multiple polyhedra) with one or more
 * coordinate frames defining grasp or connector locations.  The
 * initFromFile() method can be used to read payload geometry (mpolys
 * and connector frames), while the alignConnectorToPose() method
 * sets the payloads current world-space position so that one of the
 * payload's connectors is aligned with the provided tool control point.
 * The payload can then be rigidly attached to the robot's end effector
 * by using configuration::setPayload(). */
class payload : public d2kComponent {
 public:
  /// the link representing the payload
  link *l;

  /// the mechanism representing the payload
  mechanism *m;

  /// owns m while it is not in a dynamicSystem
  std::unique_ptr<mechanism> ownedMech;

  /// the dynoContactor
  dynoContactor *dc;

  /// a list of connectors for the payload
  std::vector<connector *> connectors;

  /// payload position relative to TCP
  triple xrel;

  /// payload orientation relative to TCP
  quaternion qrel;

  /// initial position of origin
  triple originPos;

  /// initial orientation
  quaternion initialQ;

  /** indicates whether the payload should be added to the dynamicSystem.
   * This isn't necessary unless accurate physical simulation of the payload
   * is desired, and dynamic simulation is being used.
   */
  int addToDS;

  int collisionFlags;

  MAKE_COVER_FUNCTIONS(payload);
  DECLARE_PARENT_CLASS(d2kComponent);

  /// constructor
  payload(void);

  /// destructor
  ~payload(void);

  /** reads payload variables from a p-file.
   * The variables read are:
   * <ul>
   * <li>int verboseLevel - desired level of output
   * <li>char geometryFilename[] - file describing payload geometry
   * <li>triple originPos - initial location of the payload's origin
   * <li>quaternion initialQ - initial payload orientation
   * </ul>
   */
  virtual int readParams(paramParser *parser);
  virtual int simInit(d2kSimulator *sim);
  virtual int init(std::vector<configuration *> *Cfgs);
  virtual int cleanup(void);
  virtual int minCfgs(void) const { return 0; }

  /** sets variables from any task parameters associated with the
   * payload.  The variables that are used by the payload class are:
   * <ul>
   * <li>originX, originY, originZ - initial location of the payload's
   * origin
   * <li>initialR, initialI, initialJ, initialK - initial payload
   * orientation.
   * </ul>
   */
  virtual int setVariables(const std::vector<taskParamRecord *> *taskParams);

  /** indicates whether the class should read payload geometry
   * from a file.  This returns 1 for the payload base class;
   * derived classes can override this to return 0 if geometry should
   * not be read from a file in the readParams() method. */
  virtual int readFromFile(void) { return 1; }

  /** reads a payload's geometry from a file.
   * The file is stored as text and is in the following format:
   * <ul>
   *<li>number of connectors
   *<li>16 floats specifying a 4x4 matrix for each connector
   *<li>number of mpolys
   *<li>description for each mpoly; see readMPoly() for details
   *</ul>
   */
  int initFromFile(const char *filename);

  /** given current pose and tool pose (xtool, qtool), compute
   * pose relative to tool
   */
  void computeToolCoords(triple &xtool, quaternion &qtool);

  /** update x and q given (xrel, qrel) and (xtool, qtool).  also
   * compute I from Ibody.
   */
  void updatePose(triple &xtool, quaternion &qtool);

  /// moves the payload so that its center of mass is at x
  void setComPose(const quaternion &q, const triple &x);

  /// set (x, q) to align connector c (id = cnId) with (xtool, qtool)
  int alignConnectorToPose(triple &xtool, quaternion &qtool, int cnId);

  /// returns the number of connectors
  inline int numConnectors(void) { return isize(connectors); }

  /// returns the i'th connector
  inline connector *getConnector(int n) { return connectors[n]; }

  /// returns the connector with the specified id (if any match)
  connector *getConnectorById(int id);
};

#endif /* INCpayload_h */
