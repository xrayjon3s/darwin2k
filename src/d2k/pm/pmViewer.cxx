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
//////////////////////////////////////////////////////////////////////

/* Form definition file generated with fdesign. */

#include "forms.h"
#include <stdlib.h>
#include "pmViewer.h"

FD_pmViewer *create_form_pmViewer(void)
{
  FL_OBJECT *obj;
  FD_pmViewer *fdui = (FD_pmViewer *) fl_calloc(1, sizeof(*fdui));

  fdui->pmViewer = fl_bgn_form(FL_NO_BOX, 410, 370);
  obj = fl_add_box(FL_UP_BOX,0,0,410,370,"");
  fdui->pmParamFilenameText = obj = fl_add_text(FL_NORMAL_TEXT,10,10,390,30,"");
    fl_set_object_boxtype(obj,FL_FRAME_BOX);
    fl_set_object_lsize(obj,FL_NORMAL_SIZE);
    fl_set_object_lalign(obj,FL_ALIGN_LEFT|FL_ALIGN_INSIDE);
    fl_set_object_lstyle(obj,FL_BOLDITALIC_STYLE);
    fl_set_object_callback(obj,pmParamFilenameCB,0);

  fdui->rateGroup = fl_bgn_group();
  fdui->parameterCrossoverInput = obj = fl_add_input(FL_NORMAL_INPUT,140,110,60,30,"Parameter Crossover");
    fl_set_object_lsize(obj,FL_NORMAL_SIZE);
    fl_set_object_lstyle(obj,FL_BOLD_STYLE);
    fl_set_object_callback(obj,parameterCrossoverCB,0);
  fdui->deletionRateInput = obj = fl_add_input(FL_NORMAL_INPUT,140,140,60,30,"Deletion Rate");
    fl_set_object_lsize(obj,FL_NORMAL_SIZE);
    fl_set_object_lstyle(obj,FL_BOLD_STYLE);
    fl_set_object_callback(obj,deletionRateCB,0);
  fdui->insertionRateInput = obj = fl_add_input(FL_NORMAL_INPUT,140,170,60,30,"Insertion Rate");
    fl_set_object_lsize(obj,FL_NORMAL_SIZE);
    fl_set_object_lstyle(obj,FL_BOLD_STYLE);
    fl_set_object_callback(obj,insertionRateCB,0);
  fdui->moduleCrossoverInput = obj = fl_add_input(FL_NORMAL_INPUT,140,80,60,30,"Module Crossover");
    fl_set_object_lsize(obj,FL_NORMAL_SIZE);
    fl_set_object_lstyle(obj,FL_BOLD_STYLE);
    fl_set_object_callback(obj,moduleCrossoverCB,0);
  fdui->replacementRateInput = obj = fl_add_input(FL_NORMAL_INPUT,140,200,60,30,"Replacement Rate");
    fl_set_object_lsize(obj,FL_NORMAL_SIZE);
    fl_set_object_lstyle(obj,FL_BOLD_STYLE);
    fl_set_object_callback(obj,replacementRateCB,0);
  fdui->parameterMutationInput = obj = fl_add_input(FL_NORMAL_INPUT,140,230,60,30,"Parameter Mutation");
    fl_set_object_lsize(obj,FL_NORMAL_SIZE);
    fl_set_object_lstyle(obj,FL_BOLD_STYLE);
    fl_set_object_callback(obj,parameterMutationCB,0);
  fdui->attachmentMutationInput = obj = fl_add_input(FL_NORMAL_INPUT,140,260,60,30,"Attachment Mutation");
    fl_set_object_lsize(obj,FL_NORMAL_SIZE);
    fl_set_object_lstyle(obj,FL_BOLD_STYLE);
    fl_set_object_callback(obj,attachmentMutationCB,0);
  fl_end_group();

  fdui->viewFitnessButton = obj = fl_add_button(FL_NORMAL_BUTTON,230,50,160,40,"View Fitness");
    fl_set_object_callback(obj,viewFitnessCB,0);
  fdui->statusBar = obj = fl_add_text(FL_NORMAL_TEXT,10,330,390,30,"");
    fl_set_object_boxtype(obj,FL_DOWN_BOX);
    fl_set_object_lsize(obj,FL_NORMAL_SIZE);
    fl_set_object_lalign(obj,FL_ALIGN_LEFT|FL_ALIGN_INSIDE);
  fdui->permutationInput = obj = fl_add_input(FL_NORMAL_INPUT,140,290,60,30,"Permutation");
    fl_set_object_lsize(obj,FL_NORMAL_SIZE);
    fl_set_object_lstyle(obj,FL_BOLD_STYLE);
    fl_set_object_callback(obj,permutationCB,0);
  fdui->evaluateCfgInput = obj = fl_add_input(FL_NORMAL_INPUT,350,110,50,30,"Evaluate Configuration");
    fl_set_object_lsize(obj,FL_NORMAL_SIZE);
    fl_set_object_lstyle(obj,FL_BOLD_STYLE);
    fl_set_object_callback(obj,evaluateCfgCB,0);
  fdui->previousButton = obj = fl_add_button(FL_NORMAL_BUTTON,220,170,70,30,"Previous");
    fl_set_object_callback(obj,previousButtonCB,0);
  fdui->nextButton = obj = fl_add_button(FL_NORMAL_BUTTON,320,170,70,30,"Next");
    fl_set_object_callback(obj,nextButtonCB,0);
  fdui->CPCrossoverInput = obj = fl_add_input(FL_NORMAL_INPUT,140,50,60,30,"CP Crossover");
    fl_set_object_lsize(obj,FL_NORMAL_SIZE);
    fl_set_object_lstyle(obj,FL_BOLD_STYLE);
    fl_set_object_callback(obj,CPCrossoverCB,0);
  fl_end_form();

  fdui->pmViewer->fdui = fdui;

  return fdui;
}
/*---------------------------------------*/

