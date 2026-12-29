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
//   $Id: evaluatorGUI.cxx,v 1.1 2002/01/29 19:30:47 xrayjones Exp $
//
// Change history:
//   $Log: evaluatorGUI.cxx,v $
//   Revision 1.1  2002/01/29 19:30:47  xrayjones
//   adding
//
//   Revision 1.3  2001/12/13 18:26:36  xrayjones
//   Adding CVS info to comment blocks
//
//
//////////////////////////////////////////////////////////////////////

/* Form definition file generated with fdesign. */
#pragma hdrstop
#include "forms.h"
#include <stdlib.h>
#include "evaluatorGUI.h"

FD_evalGUI *create_form_evalGUI(void) {
  FL_OBJECT *obj;
  FD_evalGUI *fdui = (FD_evalGUI *)fl_calloc(1, sizeof(*fdui));

  fdui->evalGUI = fl_bgn_form(FL_NO_BOX, 340, 260);
  obj = fl_add_box(FL_UP_BOX, 0, 0, 340, 260, "");
  fdui->metricChart = obj = fl_add_chart(FL_BAR_CHART, 10, 120, 320, 130, "");

  fdui->cfgIDGroup = fl_bgn_group();
  obj = fl_add_text(FL_NORMAL_TEXT, 20, 10, 100, 30, "Configuration ID:");
  fl_set_object_lsize(obj, FL_TINY_SIZE);
  fl_set_object_lalign(obj, FL_ALIGN_LEFT | FL_ALIGN_INSIDE);
  fl_set_object_lstyle(obj, FL_BOLDITALIC_STYLE);
  fdui->cfgIDNumber = obj = fl_add_text(FL_NORMAL_TEXT, 110, 10, 70, 30, "");
  fl_set_object_boxtype(obj, FL_DOWN_BOX);
  fl_set_object_lsize(obj, FL_NORMAL_SIZE);
  fl_set_object_lalign(obj, FL_ALIGN_LEFT | FL_ALIGN_INSIDE);
  fl_end_group();

  fdui->timeGroup = fl_bgn_group();
  obj = fl_add_text(FL_NORMAL_TEXT, 200, 10, 50, 30, "Time:");
  fl_set_object_lsize(obj, FL_TINY_SIZE);
  fl_set_object_lalign(obj, FL_ALIGN_LEFT | FL_ALIGN_INSIDE);
  fl_set_object_lstyle(obj, FL_BOLDITALIC_STYLE);
  fdui->timeText = obj = fl_add_text(FL_NORMAL_TEXT, 250, 10, 60, 30, "");
  fl_set_object_boxtype(obj, FL_DOWN_BOX);
  fl_set_object_lalign(obj, FL_ALIGN_LEFT | FL_ALIGN_INSIDE);
  fl_end_group();

  fdui->pauseButton = obj =
      fl_add_lightbutton(FL_PUSH_BUTTON, 20, 60, 100, 30, "Pause");
  fdui->puntButton = obj =
      fl_add_button(FL_NORMAL_BUTTON, 220, 60, 90, 30, "Punt");
  fl_end_form();

  fdui->evalGUI->fdui = fdui;

  return fdui;
}
/*---------------------------------------*/
