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
// $Id: darwin2k.h,v 1.5 2003/02/12 18:45:18 xrayjones Exp $
//
// Change history:
//   $Log: darwin2k.h,v $
//   Revision 1.5  2003/02/12 18:45:18  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.4  2002/01/31 08:07:35  xrayjones
//   Fixed plugins
//
//   Revision 1.3  2002/01/29 06:04:26  xrayjones
//   Reorganizing
//
//   Revision 1.2  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   
//######################################################################

/*MAKEDOC++ -- this comment causes doc++ to be run on this file */

#ifndef INCdarwin2k_h
#define INCdarwin2k_h


#ifdef D2K_INTERNAL
#include <dyno.h>
#include <dynoUser.h>
#include <globals.h>
#include <mathClasses.h>
#include <ptrList.h>
#include <synObject.h>
#include <configuration.h>
#include <cfgComponent.h>
#include <cfgInline.h>
#include <componentDB.h>
#include <d2kComponent.h>
#include <d2kSimulator.h>
#include <metric.h>
#include <evaluator.h>
#include <d2kDisplayHook.h>
#include <dynamicLibs.h>
#include <linkForce.h>
#include <parseCfg.h>
#include <payload.h>
#include <pmComponent.h>
#include <synDB.h>

#else

#include <darwin2k/dyno.h>
#include <darwin2k/dynoUser.h>
#include <darwin2k/globals.h>
#include <darwin2k/mathClasses.h>
#include <darwin2k/ptrList.h>
#include <darwin2k/synObject.h>
#include <darwin2k/configuration.h>
#include <darwin2k/cfgComponent.h>
#include <darwin2k/cfgInline.h>
#include <darwin2k/componentDB.h>
#include <darwin2k/d2kComponent.h>
#include <darwin2k/d2kSimulator.h>
#include <darwin2k/metric.h>
#include <darwin2k/evaluator.h>
#include <darwin2k/d2kDisplayHook.h>
#include <darwin2k/dynamicLibs.h>
#include <darwin2k/linkForce.h>
#include <darwin2k/parseCfg.h>
#include <darwin2k/payload.h>
#include <darwin2k/pmComponent.h>
#include <darwin2k/synDB.h>

#endif

#endif /* INCdarwin2k_h */
