if D2KXFORMS
D2K_SYN_GLDISP_LIB = libsynGLDisp.la
else
D2K_SYN_GLDISP_LIB = libsynNoDisp.la
endif

if D2KXFORMS_HASGL
EXTRA_GL_SOURCE = 
else
EXTRA_GL_SOURCE = gl.c
endif

d2klib_LTLIBRARIES = $(D2K_SYN_GLDISP_LIB)

libsynGLDisp_la_SOURCES = \
 synDisp.cxx \
 synGLDisp.cxx \
 synGLForm.cxx \
 Ball.cxx \
 BallAux.cxx \
 BallMath.cxx \
 glDisplayHook.cxx \
 evaluatorGUI.cxx \
 $(EXTRA_GL_SOURCE)

libsynNoDisp_la_SOURCES = \
 synDisp.cxx

libsynGLDisp_la_LDFLAGS = -export-dynamic

d2kinclude_HEADERS = synDisp.h synGLDisp.h synGLForm.h glDisplayHook.h 
noinst_HEADERS = constants.h BallMath.h Ball.h BallAux.h

INCLUDES = $(D2K_FORMS_CPPFLAGS) \
 -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/dyno/mechanism/ \
 -I$(top_srcdir)/src/d2k/misc \
 -I$(top_srcdir)/src/d2k/d2kcore \
 -I$(top_srcdir)/src/d2k/ctrl \
 -I$(top_srcdir)/src/d2k/terrain \
 -I$(top_srcdir)/src/d2k/eval 

EXTRA_DIST = README.arcball synGLForm.fd evaluatorGUI.fd evaluatorGUI.h