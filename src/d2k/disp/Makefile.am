if D2KXFORMS
D2K_SYN_GLDISP_LIB = libsynGLDisp.a
else
D2K_SYN_GLDISP_LIB = libsynNoDisp.a
endif

if D2KXFORMS_HASGL
EXTRA_GL_SOURCE = 
else
EXTRA_GL_SOURCE = gl.c
endif

d2klib_LIBRARIES = $(D2K_SYN_GLDISP_LIB)

libsynGLDisp_a_SOURCES = \
 synDisp.cxx \
 synGLDisp.cxx \
 synGLForm.cxx \
 Ball.cxx \
 BallAux.cxx \
 BallMath.cxx \
 $(EXTRA_GL_SOURCE)

libsynNoDisp_a_SOURCES = \
 synDisp.cxx

d2kinclude_HEADERS = synDisp.h synGLDisp.h synGLForm.h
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