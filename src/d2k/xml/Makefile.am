if D2KXML
d2klib_LIBRARIES = libd2kxml.a
bin_PROGRAMS = d2k-xml-conftool
else 
d2klib_LTLIBRARIES =
bin_PROGRAMS =
endif
d2kinclude_HEADERS = xmlmodule.h

libd2kxml_a_SOURCES = xmlmodule.cxx
# libd2kxml_a_LDFLAGS = -export-dynamic -rpath=$(d2kmoduledir)
# libd2kxml_a_LIBADD = $(D2K_XML_LIBS)

BASELIBS = -lsyndb -lcfg -lcoll -ldyno -lmetric \
 -lmodules -lterrain -lctrl -lsyndb -ltmatrix -lsvd \
 $(LAPACK_LIBS) $(BLAS_LIBS)

STANDALONELIBS = -ldynoAux -ldyno -lddmisc -ld2kmisc -lrapid -lm

d2k_xml_conftool_SOURCES = d2k-xml-test.cxx
d2k_xml_conftool_LDFLAGS = -export-dynamic
d2k_xml_conftool_LDADD   = libd2kxml.a $(D2K_XML_LIBS) \
 -leval $(BASELIBS) $(STANDALONELIBS) @LIBDL@

INCLUDES = $(D2K_FORMS_CPPFLAGS) $(D2K_XML_CPPFLAGS) \
 -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/dyno/mechanism/ \
 -I$(top_srcdir)/src/dyno/dynoAux/ \
 -I$(top_srcdir)/src/d2k/misc/ \
 -I$(top_srcdir)/src/d2k/db \
 -I$(top_srcdir)/src/d2k/cfg \
 -I$(top_srcdir)/src/d2k/collision \
 -I$(top_srcdir)/src/d2k/modules \
 -I$(top_srcdir)/src/d2k/ctrl \
 -I$(top_srcdir)/src/d2k/metrics \
 -I$(top_srcdir)/src/d2k/eval \
 -I$(top_srcdir)/src/d2k/terrain \
 -I$(top_srcdir)/src/d2k/pm \
 -I$(top_srcdir)/src/d2k/disp \
 -I$(top_srcdir)/src/rapid

LDFLAGS = $(D2K_LDFLAGS) -L$(top_builddir)/src/ddcore/misc \
 -L$(top_builddir)/src/ddcore/matrix \
 -L$(top_builddir)/src/ddcore/svd \
 -L$(top_builddir)/src/dyno/mechanism/ \
 -L$(top_builddir)/src/dyno/dynoAux/ \
 -L$(top_builddir)/src/d2k/misc/ \
 -L$(top_builddir)/src/d2k/db \
 -L$(top_builddir)/src/d2k/cfg \
 -L$(top_builddir)/src/d2k/collision \
 -L$(top_builddir)/src/d2k/modules \
 -L$(top_builddir)/src/d2k/ctrl \
 -L$(top_builddir)/src/d2k/metrics \
 -L$(top_builddir)/src/d2k/eval \
 -L$(top_builddir)/src/d2k/terrain \
 -L$(top_builddir)/src/d2k/pm \
 -L$(top_builddir)/src/rapid

EXTRA_DIST = test-config.xml d2k-robot-configuration.dtd
