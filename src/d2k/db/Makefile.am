d2klib_LIBRARIES = libd2ktypes.a

libd2ktypes_a_SOURCES = \
 builtInSynTypes.cxx \
 simconfig.cxx

d2kinclude_HEADERS = d2kTypes.h

INCLUDES= -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix/ \
 -I$(top_srcdir)/src/d2k/misc/ \
 -I$(top_srcdir)/src/dyno/mechanism \
 -I$(top_srcdir)/src/d2k/modules \
 -I$(top_srcdir)/src/d2k/ctrl \
 -I$(top_srcdir)/src/d2k/metrics \
 -I$(top_srcdir)/src/d2k/collision \
 -I$(top_srcdir)/src/d2k/sensors \
 -I$(top_srcdir)/src/d2k/terrain \
 -I$(top_srcdir)/src/d2k/d2kcore/ 

EXTRA_DIST = compTest.cxx synTypesStub.cxx comp_grammar.h
#DISTCLEANFILES = comp_grammar.h comp_grammar.cxx comp_lexer.cxx
