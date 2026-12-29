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
//   $Id: guiControl.h,v 1.5 2003/02/12 21:17:06 xrayjones Exp $
//
// Change history:
//   $Log: guiControl.h,v $
//   Revision 1.5  2003/02/12 21:17:06  xrayjones
//   Fixing header dependencies.
//
//   Revision 1.4  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef INCguiControl_h
#define INCguiControl_h

class configuration;
class synDisplay;

void initCfgGUI(int &argc, char *argv[], configuration *Cfg,
                const char *filename, const char *baseName, synDisplay *disp);

void checkGUI(void);

#endif /* INCguiControl_h */
