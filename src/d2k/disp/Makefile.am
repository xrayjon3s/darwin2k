EXTRA_LIBRARIES = libsynGLDisp.a libsynIVDisp.a libsynNoDisp.a
d2klib_LIBRARIES = @LIBSYNGLDISP@

EXTRA_libsynGLDisp_a_SOURCES = gl.c
libsynGLDisp_a_LIBADD = @DISPEXTRAOBJS@
libsynGLDisp_a_DEPENDENCIES = @DISPEXTRAOBJS@
libsynGLDisp_a_SOURCES = \
 synDisp.cxx \
 synGLDisp.cxx \
 synGLForm.cxx \
 Ball.cxx \
 BallAux.cxx \
 BallMath.cxx \
 @DISPEXTRASOURCE@


libsynNoDisp_a_SOURCES = \
 synDisp.cxx
# synDispDummy.cxx

libsynIVDisp_a_SOURCES = \
 synDisp.cxx \
 synIvDisp.cxx

d2kinclude_HEADERS = synDisp.h synIvDisp.h synGLDisp.h synGLForm.h
noinst_HEADERS = constants.h BallMath.h Ball.h BallAux.h

INCLUDES = $(D2K_FORMS_CPPFLAGS) \
 -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/dyno/mechanism/ \
 -I$(top_srcdir)/src/d2k/misc \
 -I$(top_srcdir)/src/d2k/db \
 -I$(top_srcdir)/src/d2k/cfg \
 -I$(top_srcdir)/src/d2k/collision \
 -I$(top_srcdir)/src/d2k/ctrl \
 -I$(top_srcdir)/src/d2k/eval \
 -I$(top_srcdir)/src/d2k/metrics \
 -I$(top_srcdir)/src/d2k/pm \
 -I$(top_srcdir)/src/d2k/terrain 

EXTRA_DIST = README.arcball synGLForm.fd