//######################################################################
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
//   $Id: d2kComponent.cxx,v 1.1 2002/01/26 03:01:16 xrayjones Exp $
//
// Change history:
//   $Log: d2kComponent.cxx,v $
//   Revision 1.1  2002/01/26 03:01:16  xrayjones
//   added
//
//
//######################################################################

#define D2K_INTERNAL
#include <globals.h>   
#include <dyno.h>
#include <synDB.h>
#include <configuration.h>
#include <d2kComponent.h>

int d2kComponent::init(ptrList *Cfgs) {
  cfgs.clear();
  cfgs = *Cfgs;
  
  if (cfgs.n < 0) {
    logError("d2kSimulator::init");
    logPrintf("  empty configuration list\n");
    return 0;
  } else if (cfgs.n == 1) {
    cfg = getCfg(0);
  } else cfg = NULL;
  
  if (cfgs.n < minCfgs() ||
      (maxCfgs() >= 0 && cfgs.n > maxCfgs())) {
    logError("d2kComopnent::init");
    logPrintf("  number of configurations is outside allowable range\n");
    logPrintf("  for class %s.\n", className());
    if (maxCfgs() >= 0) {
      logPrintf("  (must be between %d and %d, inclusive)\n",
		minCfgs(), maxCfgs());
    } else {
      logPrintf("  (must be greater than %d)\n", minCfgs());
    }
    return -1;
  }
      
  return 1;
}

