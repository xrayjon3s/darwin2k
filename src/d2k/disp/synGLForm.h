/** Header file generated with fdesign on Fri May 19 11:27:38 2000.**/

#ifndef FD_synGLForm_h_
#define FD_synGLForm_h_

/** Callbacks, globals and object handlers **/
extern void glSceneCB(FL_OBJECT *, long);


/**** Forms and Objects ****/
typedef struct {
	FL_FORM *synGLForm;
	void *vdata;
	char *cdata;
	long  ldata;
	FL_OBJECT *glScene;
} FD_synGLForm;

extern FD_synGLForm * create_form_synGLForm(void);

#endif /* FD_synGLForm_h_ */
