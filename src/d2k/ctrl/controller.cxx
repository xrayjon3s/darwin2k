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

#include <ctrlLocal.h>
#pragma hdrstop

DEFINE_CLASS_ID(controller);

controller::controller(void) {
  cfg = NULL;

  _maxDt = 0.06;
}

controller::~controller(void) {
  cfg = NULL;
}

int controller::init(configuration *Cfg) {
  cfg = Cfg;
  
  accCmd.resize(cfg->acc->size());
  Tcmd.resize(cfg->acc->size());

  accCmd = 0;
  Tcmd = 0;

  return 1;
}

int controller::readParams(paramParser *parser) {
  parser->QGET_INT(verboseLevel);
  if (!parser->getDouble("maxDt", _maxDt) && verboseLevel >= SO_WARNINGS) {
    logWarning("controller::readParams");
    logPrintf("  no maxDt supplied; using default of %g\n", _maxDt);
  }
  return 1;
}

