EXTRA_LIBRARIES = libdynoGLDisp.a libdynoNoDisp.a
d2klib_LIBRARIES = @LIBDYNOGLDISP@

EXTRA_libdynoGLDisp_a_SOURCES = gl.c
libdynoGLDisp_a_LIBADD = @DISPEXTRAOBJS@
libdynoGLDisp_a_DEPENDENCIES = @DISPEXTRAOBJS@
libdynoGLDisp_a_SOURCES = \
 dynoDisp.cxx \
 dynoGLDisp.cxx \
 dynoGLForm.cxx \
 Ball.cxx \
 BallAux.cxx \
 BallMath.cxx \
 @DISPEXTRASOURCE@


libdynoNoDisp_a_SOURCES = \
 dynoDisp.cxx
# dynoDispDummy.cxx

d2kinclude_HEADERS = dynoDisp.h dynoGLDisp.h dynoGLForm.h
noinst_HEADERS = constants.h BallMath.h Ball.h BallAux.h

INCLUDES = $(D2K_FORMS_CPPFLAGS) \
 -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/d2k/misc \
 -I$(top_srcdir)/src/d2k/db \
 -I$(top_srcdir)/src/d2k/cfg \
 -I$(top_srcdir)/src/d2k/mechanism/ \
 -I$(top_srcdir)/src/d2k/collision \
 -I$(top_srcdir)/src/d2k/ctrl \
 -I$(top_srcdir)/src/d2k/eval \
 -I$(top_srcdir)/src/d2k/metrics \
 -I$(top_srcdir)/src/d2k/pm

EXTRA_DIST = README.arcball dynoGLForm.fd