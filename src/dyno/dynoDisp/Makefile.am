EXTRA_LIBRARIES = libdynoGLDisp.a libdynoNoDisp.a libdynoGtkGLDisp.a
d2klib_LIBRARIES = @LIBDYNOGLDISP@ @LIBDYNOGTKGLDISP@

EXTRA_libdynoGLDisp_a_SOURCES = gl.c
libdynoGLDisp_a_LIBADD = @DISPEXTRAOBJS@
libdynoGLDisp_a_DEPENDENCIES = @DISPEXTRAOBJS@
libdynoGLDisp_a_SOURCES = \
 dynoDisp.cxx \
 dynoGLDisp.cxx \
 dynoFormsGLDisp.cxx \
 dynoGLForm.cxx \
 Ball.cxx \
 BallAux.cxx \
 BallMath.cxx \
 @DISPEXTRASOURCE@

# Need to write GtkGL equivalents for: dynoGLDisp.cxx dynoGLForm.cxx
libdynoGtkGLDisp_a_SOURCES = \
 dynoDisp.cxx \
 Ball.cxx \
 BallAux.cxx \
 BallMath.cxx

libdynoNoDisp_a_SOURCES = \
 dynoDisp.cxx

d2kinclude_HEADERS = dynoDisp.h dynoFormsGLDisp.h
noinst_HEADERS = constants.h BallMath.h Ball.h BallAux.h \
 dynoGLDisp.h dynoGLForm.h

INCLUDES = $(D2K_FORMS_CPPFLAGS) \
 -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/dyno/mechanism 

EXTRA_DIST = README.arcball dynoGLForm.fd