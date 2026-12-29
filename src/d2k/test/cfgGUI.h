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
//   $Id: cfgGUI.h,v 1.3 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: cfgGUI.h,v $
//   Revision 1.3  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

#ifndef FD_cfgGui_h_
#define FD_cfgGui_h_
/* Header file generated with fdesign. */

/**** Callback routines ****/

extern void jointSliderCB(FL_OBJECT *, long);
extern void saveButtonCB(FL_OBJECT *, long);
extern void quitButtonCB(FL_OBJECT *, long);
extern void viewpointButtonCB(FL_OBJECT *, long);
extern void chainSelectorCB(FL_OBJECT *, long);
extern void jointSelectorCB(FL_OBJECT *, long);
extern void basenameInputCB(FL_OBJECT *, long);
extern void frameInputCB(FL_OBJECT *, long);
extern void jointValueInputCB(FL_OBJECT *, long);

/**** Forms and Objects ****/

typedef struct {
  FL_FORM *cfgGui;
  void *vdata;
  long ldata;
  FL_OBJECT *jointSlider;
  FL_OBJECT *moduleName;
  FL_OBJECT *cfgFilename;
  FL_OBJECT *buttonGroup;
  FL_OBJECT *saveButton;
  FL_OBJECT *quitButton;
  FL_OBJECT *viewpointButton;
  FL_OBJECT *dofSelectGroup;
  FL_OBJECT *chainSelector;
  FL_OBJECT *jointSelector;
  FL_OBJECT *outputNameGroup;
  FL_OBJECT *basenameInput;
  FL_OBJECT *frameInput;
  FL_OBJECT *jointValueInput;
} FD_cfgGui;

extern FD_cfgGui *create_form_cfgGui(void);

#endif /* FD_cfgGui_h_ */
