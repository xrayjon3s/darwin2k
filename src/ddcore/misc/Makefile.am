if USE_PHOOEY
LOGSRC=log-phooey.cxx
else
LOGSRC=log.cxx
endif

d2kinclude_HEADERS = \
 systemIncs.h synObject.h synMacros.h images.h log.h \
 paramParser.h ptrList.h ddglobals.h

d2klib_LIBRARIES = libddmisc.a

libddmisc_a_SOURCES = \
 images.cxx $(LOGSRC) parse.cxx ptrHash.cxx ptrList.cxx ddglobals.cxx

INCLUDES= -I$(top_srcdir)/src/d2k/db/ \
 -I$(top_srcdir)/src/ddcore/matrix/ $(PHOOEY_CFLAGS)
