/* Form definition file generated with fdesign. */

#include "forms.h"
#include <stdlib.h>
#include "synGLForm.h"

FD_synGLForm *create_form_synGLForm(void)
{
  FL_OBJECT *obj;
  FD_synGLForm *fdui = (FD_synGLForm *) fl_calloc(1, sizeof(*fdui));

  fdui->synGLForm = fl_bgn_form(FL_NO_BOX, 525, 385);
  obj = fl_add_box(FL_UP_BOX,0,0,525,385,"");
  fdui->glScene = obj = fl_add_glcanvas(FL_NORMAL_CANVAS,0,0,525,380,"");
    fl_set_object_boxtype(obj,FL_NO_BOX);
    fl_set_object_callback(obj,glSceneCB,0);
  fl_end_form();

  fdui->synGLForm->fdui = fdui;

  return fdui;
}
/*---------------------------------------*/

