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
//   $Id: d2kSimulatorDisp.h,v 1.1 2002/01/26 19:37:23 xrayjones Exp $
//
// Change history:
//   $Log: d2kSimulatorDisp.h,v $
//   Revision 1.1  2002/01/26 19:37:23  xrayjones
//   Changes for multiple modules, and updated plugin stuff
//
//   Revision 1.4  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCevaluatorDisp_h
#define INCevaluatorDisp_h

#include <forms.h>
#ifdef D2K_INTERNAL
# include <evaluatorGUI.h>
#else
# include <darwin2k/evaluatorGUI.h>
#endif

class simDisplayGUI {
public:
  ptrList sdMetrics;
  FD_evalGUI *gui;
  double lastUpdateTime;
  d2kSimulator *eval;
  int paused;
  int punt;

  simDisplayGUI(d2kSimulator *e) { 
    eval = e; gui = NULL; lastUpdateTime = -1e6; punt = 0;
  }
  ~simDisplayGUI(void);
  
  void setCfgID(int id);
  void init(ptrList *metrics);
  int update(double time = -1.0);
  void close(void);
  void setPauseState(int paused);

  stateDependentMetric *getMetric(int i) { 
    return (stateDependentMetric *)(sdMetrics.list[i]); 
  }
};

void saveViewpoint(void);
int restoreViewpoint(void); // returns 1 if successful

#endif /* INCd2kSimulatorDisp_h */

