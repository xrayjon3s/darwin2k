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
//   $Id: ffModules.h,v 1.6 2001/12/13 18:26:36 xrayjones Exp $
//
// Change history:
//   $Log: ffModules.h,v $
//   Revision 1.6  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCffModules_h
#define INCffModules_h

#ifdef D2K_INTERNAL
#include <configuration.h>
#include <components.h>
#else
#include <darwin2k/configuration.h>
#include <darwin2k/components.h>
#endif

class ffBase : public baseModule {
 public:
  MAKE_COVER_FUNCTIONS(ffBase);
  DECLARE_PARENT_CLASS(baseModule);

  // methods from module
  virtual int numParams(void) const { return 1; }
  virtual paramSpec *getParamSpec(void) const;
  virtual int numDOF(void) const { return 6; };
  virtual int requiresContext(void) const { return 0; }
  virtual int createGeometry(handedness which);
  virtual int numConnectors(void) const { return 2; }

  // methods from baseModule
  // new methods for baseModule
  virtual int isHolonomic(void) const { return 1; }

  void getInertialProperties(matrix &I, double &m, triple &com);
};

class MEETool : public toolModule {
 public:
  MAKE_COVER_FUNCTIONS(MEETool);
  DECLARE_PARENT_CLASS(toolModule);

  virtual int createGeometry(handedness which);
  virtual int numParams(void) const { return 0; }
  virtual int numConnectors(void) const { return 1; }
  virtual int requiresContext(void) const { return 0; }
};

#endif /* INCffModules_h */
