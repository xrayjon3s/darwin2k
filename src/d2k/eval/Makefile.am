if D2KRTC
RTCEVALUATOR = evaluator
endif

if D2KXFORMS
D2K_DISP_GLLIB  = libd2kSimDispGL.a
D2K_DISP_GLEVAL = evStandaloneGL d2kSimGL
if D2KRTC
RTCEVALUATORGL = evaluatorGL
endif
else
D2K_DISP_GLLIB = 
endif

d2klib_LIBRARIES = libeval.a $(D2K_DISP_GLLIB)

bin_PROGRAMS   = evStandalone $(D2K_DISP_GLEVAL) \
 $(RTCEVALUATOR) $(RTCEVALUATORGL)

d2kinclude_HEADERS = \
 d2kSimulator.h \
 evaluator.h \
 simUpdateHook.h \
 evaluatorGUI.h \
 d2kSimulatorDisp.h \
 pathEvaluator.h


libeval_a_SOURCES = \
 d2kSimulator.cxx \
 evaluator.cxx \
 d2kSimulatorNoDisp.cxx \
 evconfig.cxx \
 pathEvaluator.cxx

libd2kSimDispGL_a_SOURCES = \
  d2kSimulator.cxx \
  evaluator.cxx \
  d2kSimulatorDisp.cxx \
  evaluatorGUI.cxx \
  evconfig.cxx \
  pathEvaluator.cxx

INCLUDES = \
 $(D2K_FORMS_CPPFLAGS) $(D2K_RTC_CPPFLAGS) \
 -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/rapid \
 -I$(top_srcdir)/src/dyno/mechanism/ \
 -I$(top_srcdir)/src/dyno/dynoAux/ \
 -I$(top_srcdir)/src/d2k/misc \
 -I$(top_srcdir)/src/d2k/db \
 -I$(top_srcdir)/src/d2k/cfg \
 -I$(top_srcdir)/src/d2k/collision \
 -I$(top_srcdir)/src/d2k/modules \
 -I$(top_srcdir)/src/d2k/ctrl \
 -I$(top_srcdir)/src/d2k/metrics \
 -I$(top_srcdir)/src/d2k/terrain \
 -I$(top_srcdir)/src/d2k/pm \
 -I$(top_srcdir)/src/d2k/disp  

LDFLAGS = -L. $(D2K_LDFLAGS)\
 -L$(top_builddir)/src/ddcore/misc \
 -L$(top_builddir)/src/ddcore/matrix \
 -L$(top_builddir)/src/ddcore/svd \
 -L$(top_builddir)/src/rapid \
 -L$(top_builddir)/src/dyno/mechanism/ \
 -L$(top_builddir)/src/dyno/dynoAux/ \
 -L$(top_builddir)/src/d2k/misc/ \
 -L$(top_builddir)/src/d2k/db \
 -L$(top_builddir)/src/d2k/cfg \
 -L$(top_builddir)/src/d2k/collision \
 -L$(top_builddir)/src/d2k/modules \
 -L$(top_builddir)/src/d2k/ctrl \
 -L$(top_builddir)/src/d2k/metrics \
 -L$(top_builddir)/src/d2k/terrain \
 -L$(top_builddir)/src/d2k/pm \
 -L$(top_builddir)/src/d2k/disp 

EXTRA_DIST = evlocal.h evaluator.h pathEvaluator.h \
 d2kSimulatorDisp.h evaluatorGUI.h evcomm.h evlocal.h scara.l testCfg.l \
 evaluatorGUI.fd

BASELIBS = -lsyndb -lcfg -lcoll -lmetric \
 -lmodules -lterrain -lctrl -lsyndb -ldynoAux -ldyno -ltmatrix -lsvd \
 $(LAPACK_LIBS) $(BLAS_LIBS)

STANDALONELIBS = -lddmisc -ld2kmisc -lrapid @LIBDL@ -lm
STDLIBS        = $(D2K_RTC_LIBS) $(STANDALONELIBS)

STDGLLIBS = $(D2K_FORMS_LIBS) $(STDLIBS)
STANDALONE_GLLIBS = $(D2K_FORMS_LIBS) $(GLLIB) $(GLULIB) $(STANDALONELIBS)

evStandalone_SOURCES = evstandalone.cxx
evStandalone_LDADD   = \
 libeval.a $(BASELIBS) $(STANDALONELIBS) @LIBDL@
evStandalone_LDFLAGS = -export-dynamic

evaluator_SOURCES = evmain.cxx evcomm.cxx
evaluator_LDADD   = libeval.a $(BASELIBS) $(STDLIBS) @LIBDL@
evaluator_LDFLAGS = -export-dynamic

evaluatorGL_SOURCES = evmain.cxx evcomm.cxx
evaluatorGL_LDADD   = \
  libeval.a -ld2kSimDispGL -lsynGLDisp  $(BASELIBS) $(STDLIBS) @LIBDL@
evaluatorGL_LDFLAGS = -export-dynamic

evStandaloneGL_SOURCES = evstandalone.cxx
evStandaloneGL_LDADD   = \
 -ld2kSimDispGL -lsynGLDisp $(BASELIBS) $(STANDALONE_GLLIBS) 
evStandaloneGL_LDFLAGS = -export-dynamic

d2kSimGL_SOURCES = d2kSimMain.cxx
d2kSimGL_LDADD = \
 -ld2kSimDispGL -lsynGLDisp $(BASELIBS) $(STANDALONE_GLLIBS) 
d2kSimGL_LDFLAGS = -export-dynamic
