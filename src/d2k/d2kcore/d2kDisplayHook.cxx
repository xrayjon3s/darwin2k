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
//   $Id: d2kDisplayHook.cxx,v 1.1 2002/01/29 05:52:33 xrayjones Exp $
//
// Change History:
//   $Log: d2kDisplayHook.cxx,v $
//   Revision 1.1  2002/01/29 05:52:33  xrayjones
//   Reorganizing
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//
//######################################################################

#include <d2kLocal.h>
#include <d2kComponent.h>
#include <d2kDisplayHook.h>
#include <paramParser.h>

DEFINE_CLASS_ID(d2kDisplayHook);

int d2kDisplayHook::readParams(paramParser *parser) {
  parser->QGET_INT(startPaused);
  return d2kComponent::readParams(parser);
}
