d2klib_LIBRARIES = libcfg.a
libcfg_a_SOURCES = \
 baseModule.cxx configuration.cxx constraint.cxx \
 csolve.cxx dsolve.cxx dynamics.cxx linkForce.cxx \
 module.cxx payload.cxx serialChain.cxx svals.cxx

d2kinclude_HEADERS = configuration.h constraint.h dsolve.h linkForce.h \
 payload.h svOps.h svals.h

INCLUDES = -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/d2k/misc/ \
 -I$(top_srcdir)/src/d2k/db \
 -I$(top_srcdir)/src/d2k/mechanism/ \
 -I$(top_srcdir)/src/d2k/collision \
 -I$(top_srcdir)/src/d2k/ctrl \
 -I$(top_srcdir)/src/d2k/eval \
 -I$(top_srcdir)/src/d2k/metrics \
 -I$(top_srcdir)/src/d2k/pm

EXTRA_DIST = cfgLocal.h bconstraint.cxx donlpInterface.cxx

dist-hook:
	mkdir $(distdir)/iter2
	cp -r $(srcdir)/iter2 $(distdir)
