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

#ifndef INCcfgComponent_h
#define INCcfgComponent_h

#ifdef D2K_INTERNAL
# include <synObject.h>
#else
# include <darwin2k/synObject.h>
#endif

class ptrList;
class paramParser;
class configuration;
class evaluator;
class param;

class cfgComponent : public synObject {
protected:
  cfgComponent(configuration *Cfg, synObject *Owner) { 
    cfg = Cfg; owner = Owner; label = NULL; ev = NULL; active = 1; 
    cfg->addCfgComponent(this);
  }

public:
  synObject *owner;
  evaluator *ev;
  configuration *cfg;
  const char *label;
  int active;

  MAKE_COVER_FUNCTIONS_NO_CONS(cfgComponent);
  DECLARE_PARENT_CLASS(synObject);

  ~cfgComponent(void) {
    cfg->removeCfgComponent(this);
  }

  //////////////////////////////////////////////////////////////////////
  // virtual int init(void)
  //   performs initialization; called after modules and all cfgComponents
  //   have been instantiated, and after evComponent::init() is called.
  //   this allows evComponents to create cfgComponents too.
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int init(void) { return 1; }

  //////////////////////////////////////////////////////////////////////
  // virtual int update(int &violated) { return 1; }
  //   this function is called each time step of simulation to 
  //   allow the cfgComponent to update state-dependent variables
  //////////////////////////////////////////////////////////////////////
  virtual int update(int &violated) { violated = 0; return 1; }
};

#endif /* INCcfgComponent_h */
