//######################################################################
//
// dyno - dynamic simulation for rigid bodies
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
//   $Id: simUpdateHook.h,v 1.2 2003/02/12 18:45:18 xrayjones Exp $
//
// Change history:
//   $Log: simUpdateHook.h,v $
//   Revision 1.2  2003/02/12 18:45:18  xrayjones
//   Fixed include dependencies (I think...)
//
//   Revision 1.1  2002/01/29 04:27:59  xrayjones
//   Massive reorg
//
//   Revision 1.3  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//######################################################################

#ifndef INCsimUpdateHook_h
#define INCsimUpdateHook_h

/*MAKEDOC++ */

#ifdef D2K_INTERNAL
# include <dyno.h>
# include <d2kSimulator.h>
#else
# include <darwin2k/dyno.h>
# include <darwin2k/d2kSimulator.h>
#endif

class simUpdateHook : public dynoComponent {
 public:
  MAKE_COVER_FUNCTIONS_NO_CONS(simUpdateHook);
  DECLARE_PARENT_CLASS(dynoComponent);

  d2kSimulator *sim;

  simUpdateHook(d2kSimulator *SIM) {
    sim = SIM;
  }

  int update(int &violated, int shortCircuit) { 
    return sim->update(violated, shortCircuit);
  }
};

#endif /* INCsimUpdateHook_h */
