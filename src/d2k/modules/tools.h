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

#ifndef INCtools_h
#define INCtools_h

/*MAKEDOC++ */

/** @name tools.h
 * @memo Darwin2k modules for end-effectors (tools)
 */

//@{

/** A class for a simple end effector consisting of a small block with
 * an associated tool control point (TCP)
 */
class simpleTool : public toolModule {
public:
  MAKE_COVER_FUNCTIONS(simpleTool);
  DECLARE_PARENT_CLASS(toolModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 1; }
  virtual paramSpec * getParamSpec(void) const;
  virtual int numConnectors(void) const { return 1; }
  virtual connectorSpec * getConnectorSpec(void) const;
  virtual int requiresContext(void) const { return 0; }
};

/// A tool module for pallet forks, like those used on forklifts.
class palletFork : public toolModule {
public:
  MAKE_COVER_FUNCTIONS(palletFork)
  DECLARE_PARENT_CLASS(toolModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 0; }
  virtual int numConnectors(void) const { return 1; }
  virtual connectorSpec * getConnectorSpec(void) const;
  virtual int requiresContext(void) const { return 0; }
};

//@}
#endif /* INCtools_h */
