if D2KXFORMS
GLTESTPROGS = displayCfgGL ctestGL ttestGL
else
GLTESTPROGS =
endif

bin_PROGRAMS = $(GLTESTPROGS)
bin_SCRIPTS = d2k-demos

if D2KXML
XMLLIB     = -ld2kxml $(D2K_XML_LIBS)
XMLCPPFLAG = -DHAVE_XML
else
XMLLIB     =
XMLCPPFLAG =
endif

BASELIBS = $(XMLLIB) \
 -ld2ktypes \
 -lmetric \
 -lcoll \
 -lmodules \
 -lterrain \
 -lctrl \
 -ld2k

STDGLLIBS = -ldynoAux -ldyno -lddmisc -ltmatrix -lsvd -lrapid \
	$(D2K_FORMS_LIBS) $(GLLIB) $(GLULIB) $(LAPACK_LIBS) $(BLAS_LIBS) -lm

displayCfgGL_SOURCES = displayCfgGL.cxx guiControl.cxx cfgGUI.cxx
displayCfgGL_LDFLAGS = -export-dynamic
displayCfgGL_LDADD   = \
 -lsynGLDisp $(BASELIBS) $(STDGLLIBS) @LIBDL@

ctestGL_SOURCES = ctest.cxx
ctestGL_LDFLAGS = -export-dynamic
ctestGL_LDADD   = \
 -lsynGLDisp $(BASELIBS) $(STDGLLIBS) @LIBDL@

#wtestGL_SOURCES = wtest.cxx
#wtestGL_LDFLAGS = -export-dynamic
#wtestGL_LDADD   = \
# -lsynGLDisp $(BASELIBS) $(STDGLLIBS) @LIBDL@

ttestGL_SOURCES = ttest.cxx
ttestGL_LDFLAGS = -export-dynamic
ttestGL_LDADD   = \
 -lsynGLDisp $(BASELIBS) $(STDGLLIBS) @LIBDL@

INCLUDES = $(XMLCPPFLAG) $(D2K_FORMS_CPPFLAGS) \
 -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/dyno/mechanism/ \
 -I$(top_srcdir)/src/dyno/dynoAux/ \
 -I$(top_srcdir)/src/d2k/misc/ \
 -I$(top_srcdir)/src/d2k/d2kcore \
 -I$(top_srcdir)/src/d2k/db \
 -I$(top_srcdir)/src/d2k/collision \
 -I$(top_srcdir)/src/d2k/modules \
 -I$(top_srcdir)/src/d2k/ctrl \
 -I$(top_srcdir)/src/d2k/terrain \
 -I$(top_srcdir)/src/d2k/disp \
 -I$(top_srcdir)/src/rapid \
 -I$(top_srcdir)/src/d2k/xml

LDFLAGS = $(D2K_LDFLAGS) -L$(top_builddir)/src/ddcore/misc \
 -L$(top_builddir)/src/ddcore/matrix \
 -L$(top_builddir)/src/ddcore/svd \
 -L$(top_builddir)/src/dyno/mechanism/ \
 -L$(top_builddir)/src/dyno/dynoAux/ \
 -L$(top_builddir)/src/d2k/misc/ \
 -L$(top_builddir)/src/d2k/db \
 -L$(top_builddir)/src/d2k/d2kcore \
 -L$(top_builddir)/src/d2k/collision \
 -L$(top_builddir)/src/d2k/modules \
 -L$(top_builddir)/src/d2k/ctrl \
 -L$(top_builddir)/src/d2k/metrics \
 -L$(top_builddir)/src/d2k/terrain \
 -L$(top_builddir)/src/d2k/disp \
 -L$(top_builddir)/src/rapid \
 -L$(top_builddir)/src/d2k/xml

EXTRA_DIST =  cfgGUI.fd cfgGUI.h guiControl.h

CLEANFILES = d2k-demos

dist-hook:
	mkdir $(distdir)/demo
	cp -r $(srcdir)/demo $(distdir)


