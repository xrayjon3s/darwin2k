if D2KXFORMS
D2KXFORMDISPLIBS = libdynoGLDisp.a
else
D2KXFORMDISPLIBS = libdynoNoDisp.a
endif

if D2KXFORMS_HASGL
XFORMS_GL_SOURCE =
else
XFORMS_GL_SOURCE = gl.c
endif

d2klib_LIBRARIES = $(D2KXFORMDISPLIBS) libdynoGLDispRaw.a

libdynoGLDispRaw_a_SOURCES = \
 dynoDisp.cxx \
 dynoGLDisp.cxx \
 Ball.cxx \
 BallAux.cxx \
 BallMath.cxx

libdynoGLDisp_a_SOURCES = \
 $(XFORMS_GL_SOURCE) \
 dynoDisp.cxx \
 dynoGLDisp.cxx \
 dynoFormsGLDisp.cxx \
 dynoGLForm.cxx \
 Ball.cxx \
 BallAux.cxx \
 BallMath.cxx 

libdynoNoDisp_a_SOURCES = \
 dynoDisp.cxx

d2kinclude_HEADERS = dynoDisp.h dynoGLDisp.h dynoFormsGLDisp.h
noinst_HEADERS = constants.h BallMath.h Ball.h BallAux.h \
 dynoGLForm.h

INCLUDES = $(D2K_FORMS_CPPFLAGS) \
 -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/dyno/mechanism 

EXTRA_DIST = README.arcball dynoGLForm.fd