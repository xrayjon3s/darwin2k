d2klib_LIBRARIES = libcfg.a
libcfg_a_SOURCES = \
 serialChain.cxx configuration.cxx  payload.cxx baseModule.cxx \
 linkForce.cxx module.cxx 

d2kinclude_HEADERS = configuration.h linkForce.h payload.h cfgInline.h

INCLUDES = -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/d2k/misc/ \
 -I$(top_srcdir)/src/d2k/db \
 -I$(top_srcdir)/src/dyno/mechanism/ \
 -I$(top_srcdir)/src/dyno/dynoAux/ \
 -I$(top_srcdir)/src/d2k/collision \
 -I$(top_srcdir)/src/d2k/ctrl \
 -I$(top_srcdir)/src/d2k/eval \
 -I$(top_srcdir)/src/d2k/metrics \
 -I$(top_srcdir)/src/d2k/pm

EXTRA_DIST = cfgLocal.h bconstraint.cxx donlpInterface.cxx

dist-hook:
	mkdir $(distdir)/iter2
	cp -r $(srcdir)/iter2 $(distdir)
