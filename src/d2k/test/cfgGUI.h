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

extern FD_cfgGui * create_form_cfgGui(void);

#endif /* FD_cfgGui_h_ */
