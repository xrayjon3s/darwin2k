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

extern FD_evalGUI * create_form_evalGUI(void);

#endif /* FD_evalGUI_h_ */
