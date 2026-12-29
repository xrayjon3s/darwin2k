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
//   $Id: cfgGUI.cxx,v 1.3 2001/12/13 18:26:37 xrayjones Exp $
//
// Change history:
//   $Log: cfgGUI.cxx,v $
//   Revision 1.3  2001/12/13 18:26:37  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

/* Form definition file generated with fdesign. */

#include "forms.h"
#include <stdlib.h>
#include "cfgGUI.h"

FD_cfgGui *create_form_cfgGui(void) {
  FL_OBJECT *obj;
  FD_cfgGui *fdui = (FD_cfgGui *)fl_calloc(1, sizeof(*fdui));

  fdui->cfgGui = fl_bgn_form(FL_NO_BOX, 370, 250);
  obj = fl_add_box(FL_UP_BOX, 0, 0, 370, 250, "");
  fdui->jointSlider = obj =
      fl_add_valslider(FL_HOR_SLIDER, 90, 130, 270, 30, "");
  fl_set_object_callback(obj, jointSliderCB, 0);
  fdui->moduleName = obj = fl_add_frame(FL_ENGRAVED_FRAME, 10, 90, 350, 30, "");
  fl_set_object_lstyle(obj, FL_FIXED_STYLE);
  fdui->cfgFilename = obj =
      fl_add_frame(FL_ENGRAVED_FRAME, 10, 10, 350, 30, "");
  fl_set_object_lstyle(obj, FL_FIXEDBOLD_STYLE);

  fdui->buttonGroup = fl_bgn_group();
  fdui->saveButton = obj =
      fl_add_button(FL_NORMAL_BUTTON, 10, 210, 94, 30, "Save image");
  fl_set_object_callback(obj, saveButtonCB, 0);
  fdui->quitButton = obj =
      fl_add_button(FL_NORMAL_BUTTON, 266, 210, 94, 30, "Quit");
  fl_set_object_callback(obj, quitButtonCB, 0);
  fdui->viewpointButton = obj =
      fl_add_button(FL_NORMAL_BUTTON, 126, 210, 118, 30, "Print Viewpoint");
  fl_set_object_callback(obj, viewpointButtonCB, 0);
  fl_end_group();

  fdui->dofSelectGroup = fl_bgn_group();
  fdui->chainSelector = obj =
      fl_add_choice(FL_NORMAL_CHOICE2, 10, 50, 163, 30, "");
  fl_set_object_callback(obj, chainSelectorCB, 0);
  fdui->jointSelector = obj =
      fl_add_choice(FL_NORMAL_CHOICE2, 197, 50, 163, 30, "");
  fl_set_object_callback(obj, jointSelectorCB, 0);
  fl_end_group();

  fdui->outputNameGroup = fl_bgn_group();
  fdui->basenameInput = obj =
      fl_add_input(FL_NORMAL_INPUT, 120, 170, 138, 30, "Output basename");
  fl_set_object_callback(obj, basenameInputCB, 0);
  fdui->frameInput = obj =
      fl_add_input(FL_NORMAL_INPUT, 321, 170, 39, 30, "Frame");
  fl_set_object_callback(obj, frameInputCB, 0);
  fl_end_group();

  fdui->jointValueInput = obj =
      fl_add_input(FL_NORMAL_INPUT, 40, 130, 50, 30, "Value");
  fl_set_object_callback(obj, jointValueInputCB, 0);
  fl_end_form();

  fdui->cfgGui->fdui = fdui;

  return fdui;
}
/*---------------------------------------*/
