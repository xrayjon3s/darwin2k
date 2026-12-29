# Finds the XForms toolkit and its GL canvas; defines XForms::XForms.
find_path(XForms_INCLUDE_DIR forms.h PATH_SUFFIXES X11)
find_path(XForms_GL_INCLUDE_DIR glcanvas.h PATH_SUFFIXES X11)
find_library(XForms_LIBRARY forms)
find_library(XForms_GL_LIBRARY formsGL)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(XForms REQUIRED_VARS
  XForms_LIBRARY XForms_GL_LIBRARY XForms_INCLUDE_DIR XForms_GL_INCLUDE_DIR)

if(XForms_FOUND AND NOT TARGET XForms::XForms)
  add_library(XForms::XForms INTERFACE IMPORTED)
  target_include_directories(XForms::XForms INTERFACE
    ${XForms_INCLUDE_DIR} ${XForms_GL_INCLUDE_DIR})
  target_link_libraries(XForms::XForms INTERFACE
    ${XForms_GL_LIBRARY} ${XForms_LIBRARY}
    OpenGL::GLU OpenGL::GL X11::X11)
endif()
mark_as_advanced(XForms_INCLUDE_DIR XForms_GL_INCLUDE_DIR XForms_LIBRARY
  XForms_GL_LIBRARY)
