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
//   $Id: pmComponent.h,v 1.1 2002/01/29 04:27:59 xrayjones Exp $
//
// Change history:
//   $Log: pmComponent.h,v $
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.4  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCpmComponent_h
#define INCpmComponent_h

#ifdef D2K_INTERNAL
# include <synObject.h>
#else
# include <darwin2k/synObject.h>
#endif

class ptrList;
class paramParser;
class configuration;
class param;

class pmComponent : public synObject {
protected:
  pmComponent(void) { label = NULL; }
  
public:
  const char *label;

  //////////////////////////////////////////////////////////////////////
  // virtual int readParams(paramParser *parser) 
  //   reads parameters which don't depend on cfg.
  //
  //   returns 1 on success, 0 on failure
  //////////////////////////////////////////////////////////////////////
  virtual int readParams(paramParser *parser) { return 1; }
};

#endif /* INCpmComponent_h */
