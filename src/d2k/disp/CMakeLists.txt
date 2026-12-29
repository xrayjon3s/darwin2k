# Stand-in for programs without graphics
d2k_add_library(synNoDisp
  SOURCES synDisp.cxx
  HEADERS synDisp.h
  DEPENDS ctrl d2k terrain)

if(D2K_WITH_XFORMS)
  d2k_add_library(synGLDisp
    SOURCES
      Ball.cxx
      BallAux.cxx
      BallMath.cxx
      evaluatorGUI.cxx
      glDisplayHook.cxx
      synDisp.cxx
      synGLDisp.cxx
      synGLForm.cxx
    HEADERS
      glDisplayHook.h
      synGLDisp.h
      synGLForm.h
    DEPENDS
      ctrl
      d2k
      terrain
      XForms::XForms)

  # Parameter files name glDisplayInit() for lookup at run time, so programs
  # have to keep the whole library rather than only what they refer to.
  add_library(synGLDispWhole INTERFACE)
  target_link_libraries(synGLDispWhole INTERFACE
    $<LINK_LIBRARY:WHOLE_ARCHIVE,synGLDisp>)
endif()
