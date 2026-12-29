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
//   $Id: cfgComponent.h,v 1.2 2003/02/12 18:45:16 xrayjones Exp $
//
// Change history:
//   $Log: cfgComponent.h,v $
//   Revision 1.2  2003/02/12 18:45:16  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.5  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

/*MAKEDOC++*/

#ifndef INCcfgComponent_h
#define INCcfgComponent_h

#ifdef D2K_INTERNAL
#include <synObject.h>
#include <configuration.h>
#else
#include <darwin2k/synObject.h>
#include <darwin2k/configuration.h>
#endif

class ptrList;
class paramParser;
class configuration;
class d2kSimulator;
class param;

/** cfgComponent - runtime objects that are created by d2kComponents or
 * modules.  For example, a sensor that is part of a module can be
 * implemented as a cfgComponent, and the sensor will be updated at
 * each simulation timestep. */

class cfgComponent : public synObject {
 protected:
  cfgComponent(configuration *Cfg, synObject *Owner) {
    cfg = Cfg;
    owner = Owner;
    label = NULL;
    ev = NULL;
    active = 1;
    cfg->addCfgComponent(this);
  }

 public:
  /// the creator or owner of the component
  synObject *owner;

  /// the configuration of which the cfgComponent is a part
  configuration *cfg;

  /// the d2kSimulator simulating the configuration
  d2kSimulator *ev;

  /// an optional name for the component
  const char *label;

  /// indicates whether the cfgComponent is currently active
  int active;

  MAKE_COVER_FUNCTIONS_NO_CONS(cfgComponent);
  DECLARE_PARENT_CLASS(synObject);

  /// destructor
  ~cfgComponent(void) { cfg->removeCfgComponent(this); }

  /**   performs class-specific initialization.
   * This method is called after modules and all cfgComponents
   * have been instantiated, and after d2kComponent::init() is called.
   * This allows d2kComponents to create cfgComponents too.
   *
   *  @return Returns 1 on success, 0 on failure
   */
  virtual int init(void) { return 1; }

  /** This function is called each time step of simulation to
   * allow the cfgComponent to update state-dependent variables.
   * If a condition is detected that requires the simulation to
   * be backed up to a previous timestep, violated should be
   * set to -1 by this method.  Otherwise, it should be set to
   * 0.
   */
  virtual int update(int &violated) {
    violated = 0;
    return 1;
  }
};

#endif /* INCcfgComponent_h */
