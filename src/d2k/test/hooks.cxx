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
//   $Id: hooks.cxx,v 1.3 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: hooks.cxx,v $
//   Revision 1.3  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

/*
 * IMPORTANT NOTE:  This is a user-modifiable file (see below).
 * See "userhooks.h" for further information.
 */

/*
 * COPYRIGHT (c) 1996 Physical Effects, Inc.  All rights reserved.
 * Use of copyright notice is precautionary and does not imply publication.
 */

#define __CORIOLIS_KERNEL__
#include    <coriolis/kernel.h>

EntityHook::EntityHook()
{
    bs = 0;			// DO NOT REMOVE/ALTER THIS LINE
    entity_name = 0;		// DO NOT REMOVE/ALTER THIS LINE
    user_data = 0;		// all yours...
}

EntityHook::~EntityHook()
{
}

void EntityHook::display()
{
}

bool EntityHook::input()
{
    return true;
}

bool EntityHook::output()
{
    return true;
}

bool EntityHook::is_handle(ctriple, double)
{
    return false;
}

BodyHook::BodyHook()
{
}

ContactHook::ContactHook()
{
}

void ContactHook::display()
{
}

EConstraintHook::EConstraintHook()
{
#ifdef sgi
    display_tag = 0;
#endif
}

InfluenceHook::InfluenceHook()
{
}

BarrierHook::BarrierHook()
{
}

ShapeHook::ShapeHook()
{
#ifdef sgi
    display_tag = shadow_tag = 0;
#endif
}


