if D2KRTC
RTCEVALUATOR = evaluator
if D2KXFORMS
RTCGLEVALUATOR = evaluatorGL
endif
endif

if D2KXFORMS
GLSIMPROGRAMS = d2kSimGL evStandaloneGL
endif

bin_PROGRAMS   = evStandalone $(RTCEVALUATOR) $(RTCGLEVALUATOR) \
  $(GLSIMPROGRAMS)

INCLUDES = \
 $(D2K_FORMS_CPPFLAGS) $(D2K_RTC_CPPFLAGS) \
 -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/dyno/mechanism/ \
 -I$(top_srcdir)/src/d2k/d2kcore \
 -I$(top_srcdir)/src/d2k/db \
 -I$(top_srcdir)/src/d2k/terrain \
 -I$(top_srcdir)/src/d2k/sensors \
 -I$(top_srcdir)/src/d2k/pm \
 -I$(top_srcdir)/src/d2k/db \
 -I$(top_srcdir)/src/d2k/disp  

LDFLAGS = -L. $(D2K_LDFLAGS)\
 -L$(top_builddir)/src/ddcore/misc \
 -L$(top_builddir)/src/ddcore/matrix \
 -L$(top_builddir)/src/ddcore/svd \
 -L$(top_builddir)/src/rapid \
 -L$(top_builddir)/src/dyno/mechanism/ \
 -L$(top_builddir)/src/dyno/dynoAux/ \
 -L$(top_builddir)/src/d2k/misc/ \
 -L$(top_builddir)/src/d2k/d2kcore \
 -L$(top_builddir)/src/d2k/collision \
 -L$(top_builddir)/src/d2k/modules \
 -L$(top_builddir)/src/d2k/ctrl \
 -L$(top_builddir)/src/d2k/metrics \
 -L$(top_builddir)/src/d2k/terrain \
 -L$(top_builddir)/src/d2k/db \
 -L$(top_builddir)/src/d2k/disp 

EXTRA_DIST = evlocal.h evcomm.h 

BASELIBS = -ld2ktypes -lcoll -lmetric \
 -lmodules -lterrain -lctrl -ld2k -ldynoAux -ldyno -ltmatrix -lsvd \
 $(LAPACK_LIBS) $(BLAS_LIBS) $(PHOOEY_LIBS)

STANDALONELIBS = -lddmisc -ld2kmisc -lrapid @LIBDL@ -lm
STDLIBS        = $(D2K_RTC_LIBS) $(STANDALONELIBS)

STDGLLIBS = $(D2K_FORMS_LIBS) $(GLLIB) $(GLULIB) $(STDLIBS)
STANDALONE_GLLIBS = $(D2K_FORMS_LIBS) $(GLLIB) $(GLULIB) $(STANDALONELIBS)

evStandalone_SOURCES = evstandalone.cxx
evStandalone_LDADD   = $(BASELIBS) $(STANDALONELIBS) @LIBDL@
evStandalone_LDFLAGS = -export-dynamic 

evaluator_SOURCES = evmain.cxx evcomm.cxx
evaluator_LDADD   = $(BASELIBS) $(STDLIBS) @LIBDL@
evaluator_LDFLAGS = -export-dynamic 

evaluatorGL_SOURCES = evmain.cxx evcomm.cxx
evaluatorGL_LDADD   = -lsynGLDisp  $(BASELIBS) $(STDGLLIBS) @LIBDL@
evaluatorGL_LDFLAGS = -export-dynamic 

d2kSimGL_SOURCES = d2kSimMain.cxx
d2kSimGL_LDADD = -lsynGLDisp $(BASELIBS) $(STANDALONE_GLLIBS) 
d2kSimGL_LDFLAGS = -export-dynamic 

evStandaloneGL_SOURCES = evstandalone.cxx
evStandaloneGL_LDADD   = -lsynGLDisp $(BASELIBS) $(STANDALONE_GLLIBS) 
evStandaloneGL_LDFLAGS = -export-dynamic

