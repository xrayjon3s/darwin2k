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

#ifndef FD_pmViewer_h_
#define FD_pmViewer_h_
/* Header file generated with fdesign. */

/**** Callback routines ****/

extern void pmParamFilenameCB(FL_OBJECT *, long);
extern void parameterCrossoverCB(FL_OBJECT *, long);
extern void deletionRateCB(FL_OBJECT *, long);
extern void insertionRateCB(FL_OBJECT *, long);
extern void moduleCrossoverCB(FL_OBJECT *, long);
extern void replacementRateCB(FL_OBJECT *, long);
extern void parameterMutationCB(FL_OBJECT *, long);
extern void attachmentMutationCB(FL_OBJECT *, long);
extern void viewFitnessCB(FL_OBJECT *, long);
extern void permutationCB(FL_OBJECT *, long);
extern void evaluateCfgCB(FL_OBJECT *, long);
extern void previousButtonCB(FL_OBJECT *, long);
extern void nextButtonCB(FL_OBJECT *, long);
extern void CPCrossoverCB(FL_OBJECT *, long);


/**** Forms and Objects ****/

typedef struct {
	FL_FORM *pmViewer;
	void *vdata;
	long ldata;
	FL_OBJECT *pmParamFilenameText;
	FL_OBJECT *rateGroup;
	FL_OBJECT *parameterCrossoverInput;
	FL_OBJECT *deletionRateInput;
	FL_OBJECT *insertionRateInput;
	FL_OBJECT *moduleCrossoverInput;
	FL_OBJECT *replacementRateInput;
	FL_OBJECT *parameterMutationInput;
	FL_OBJECT *attachmentMutationInput;
	FL_OBJECT *viewFitnessButton;
	FL_OBJECT *statusBar;
	FL_OBJECT *permutationInput;
	FL_OBJECT *evaluateCfgInput;
	FL_OBJECT *previousButton;
	FL_OBJECT *nextButton;
	FL_OBJECT *CPCrossoverInput;
} FD_pmViewer;

extern FD_pmViewer * create_form_pmViewer(void);

#endif /* FD_pmViewer_h_ */
