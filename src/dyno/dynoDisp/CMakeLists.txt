# Stand-in for programs without graphics
d2k_add_library(dynoNoDisp
  SOURCES dynoDisp.cxx
  HEADERS dynoDisp.h
  DEPENDS dyno)

if(D2K_WITH_XFORMS)
  d2k_add_library(dynoGLDisp
    SOURCES
      Ball.cxx
      BallAux.cxx
      BallMath.cxx
      dynoDisp.cxx
      dynoFormsGLDisp.cxx
      dynoGLDisp.cxx
      dynoGLForm.cxx
    HEADERS
      dynoFormsGLDisp.h
      dynoGLDisp.h
    DEPENDS
      dyno
      XForms::XForms)
endif()
