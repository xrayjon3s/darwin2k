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
//   $Id: modules.h,v 1.7 2001/12/12 22:49:27 xrayjones Exp $
//
// Change history:
//   $Log: modules.h,v $
//   Revision 1.7  2001/12/12 22:49:27  xrayjones
//   Adding log/id info to headers
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCmodules_h
#define INCmodules_h

/*MAKEDOC++ */

/** @name Modules
 * @memo modules.h: Header file for core Darwin2K module classes.
 * @doc This header includes a number of other header files
 * for specific module types.  The module classes are roughly grouped by
 * type into header files.
 * @see links.h
 * @see joints.h
 * @see componentJoints.h
 * @see bases.h
 * @see tools.h
 * @see locomotion.h
 * @see components.h
 */

//@{
//@Include: links.h
//@Include: joints.h
//@Include: bases.h
//@Include: tools.h
//@Include: components.h
//@Include: componentJoints.h
//@Include: locomotion.h

#ifdef D2K_INTERNAL
#include <links.h>
#include <joints.h>
#include <componentJoints.h>
#include <bases.h>
#include <tools.h>
#include <locomotion.h>
#include <tether.h>
#else
#include <darwin2k/links.h>
#include <darwin2k/joints.h>
#include <darwin2k/componentJoints.h>
#include <darwin2k/bases.h>
#include <darwin2k/tools.h>
#include <darwin2k/locomotion.h>
#include <darwin2k/tether.h>
#endif

//@}

#endif /* INCmodules_h */
