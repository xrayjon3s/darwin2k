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
//   $Id: evaluatorGUI.h,v 1.1 2002/01/29 19:30:47 xrayjones Exp $
//
// Change history:
//   $Log: evaluatorGUI.h,v $
//   Revision 1.1  2002/01/29 19:30:47  xrayjones
//   adding
//
//   Revision 1.3  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef FD_evalGUI_h_
#define FD_evalGUI_h_
/* Header file generated with fdesign. */

/**** Callback routines ****/

/**** Forms and Objects ****/

typedef struct {
  FL_FORM *evalGUI;
  void *vdata;
  long ldata;
  FL_OBJECT *metricChart;
  FL_OBJECT *cfgIDGroup;
  FL_OBJECT *cfgIDNumber;
  FL_OBJECT *timeGroup;
  FL_OBJECT *timeText;
  FL_OBJECT *pauseButton;
  FL_OBJECT *puntButton;
} FD_evalGUI;

extern FD_evalGUI *create_form_evalGUI(void);

#endif /* FD_evalGUI_h_ */
