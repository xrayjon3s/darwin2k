/** Header file generated with fdesign on Tue Apr 24 17:18:45 2001.**/

#ifndef FD_pmViewer_h_
#define FD_pmViewer_h_

/** Callbacks, globals and object handlers **/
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
extern void nextGroupButtonCB(FL_OBJECT *, long);

/**** Forms and Objects ****/
typedef struct {
  FL_FORM *pmViewer;
  void *vdata;
  char *cdata;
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
  FL_OBJECT *nextGroupButton;
} FD_pmViewer;

extern FD_pmViewer *create_form_pmViewer(void);

#endif /* FD_pmViewer_h_ */
