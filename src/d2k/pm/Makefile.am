if D2KXFORMS
PMFORMPROGS = pmStandalone
if D2KRTC
RTCPMPROGS = pm pmCmd handOfGod
endif
endif

bin_PROGRAMS   = $(PMFORMPROGS) $(RTCPMPROGS)
d2kinclude_HEADERS = messages.h
noinst_HEADERS = cfgFilter.h df.h pdb.h pm.h pmViewer.h req.h

CORESTUFF = \
 df_grammar.yxx \
 df_lexer.lxx \
 pmmain.cxx \
 pdb.cxx \
 cfgFilter.cxx \
 pmutil.cxx \
 pminit.cxx \
 pmViewer.cxx \
 pmdisplay.cxx \
 req.cxx \
 df.cxx 

pm_SOURCES = $(CORESTUFF) pmcomm.cxx
pm_LDFLAGS = -export-dynamic
pm_LDADD = \
 -lsyndb \
 -lcfg \
 -lmetricStub \
 -lmodules \
 -lterrain \
 -lcoll \
 -leval \
 -lgen \
 -lsyndb \
 -ld2kmisc \
 $(D2K_RTC_LIBS) \
 $(D2K_FORMS_LIBS) \
 -ldynoAux \
 -ldyno \
 -ltmatrix \
 -lsvd \
 -lddmisc \
 -lrapid \
 -lm \
 @LIBDL@

handOfGod_SOURCES = handOfGod.cxx
handOfGod_LDFLAGS = -export-dynamic
handOfGod_LDADD = \
 -lsyndb \
 -lcfg \
 -lmetricStub \
 -lmodules \
 -lterrain \
 -lcoll \
 -leval \
 -lgen \
 -lsyndb \
 -ld2kmisc \
 $(D2K_RTC_LIBS) \
 $(D2K_FORMS_LIBS) \
 -ldynoAux \
 -ldyno \
 -ltmatrix \
 -lsvd \
 -lddmisc \
 -lrapid \
 -lm \
 @LIBDL@

pmCmd_SOURCES = pmCmd.cxx
pmCmd_LDFLAGS = -export-dynamic
pmCmd_LDADD = \
 -lsyndb \
 -lcfg \
 -lmetricStub \
 -lmodules \
 -lterrain \
 -lcoll \
 -leval \
 -lgen \
 -lsyndb \
 -ld2kmisc \
 $(D2K_RTC_LIBS) \
 $(D2K_FORMS_LIBS) \
 -ldynoAux \
 -ldyno \
 -ltmatrix \
 -lsvd \
 -lddmisc \
 -lrapid \
 -lm \
 @LIBDL@

pmStandalone_SOURCES = $(CORESTUFF) pmeval.cxx
pmStandalone_LDFLAGS = -export-dynamic
pmStandalone_LDADD = \
 -lsyndb \
 -lcfg \
 -lmetric \
 -lmodules \
 -lterrain \
 -lcoll \
 -leval  \
 -lterrain \
 -lgen \
 -lctrl \
 -lsyndb \
 -ld2kmisc \
 $(D2K_FORMS_LIBS) \
 -ldynoAux \
 -ldyno \
 -ltmatrix \
 -lsvd \
 -lddmisc \
 -lrapid \
 @LIBDL@ \
 -lm 

INCLUDES = \
 $(D2K_FORMS_CPPFLAGS) $(D2K_RTC_CPPFLAGS) \
 -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/rapid \
 -I$(top_srcdir)/src/dyno/mechanism/ \
 -I$(top_srcdir)/src/d2k/misc/ \
 -I$(top_srcdir)/src/d2k/db \
 -I$(top_srcdir)/src/d2k/cfg \
 -I$(top_srcdir)/src/d2k/collision \
 -I$(top_srcdir)/src/d2k/modules \
 -I$(top_srcdir)/src/d2k/ctrl \
 -I$(top_srcdir)/src/d2k/gen \
 -I$(top_srcdir)/src/d2k/metrics \
 -I$(top_srcdir)/src/d2k/eval \
 -I$(top_srcdir)/src/d2k/terrain \
 -I$(top_srcdir)/src/d2k/pm \
 -I$(top_srcdir)/src/d2k/disp 

LDFLAGS = $(D2K_LDFLAGS)\
 -L$(top_builddir)/src/ddcore/ \
 -L$(top_builddir)/src/ddcore/misc \
 -L$(top_builddir)/src/ddcore/matrix \
 -L$(top_builddir)/src/ddcore/svd \
 -L$(top_builddir)/src/rapid \
 -L$(top_builddir)/src/dyno/mechanism/ \
 -L$(top_builddir)/src/dyno/dynoAux/ \
 -L$(top_builddir)/src/d2k/misc \
 -L$(top_builddir)/src/d2k/db \
 -L$(top_builddir)/src/d2k/cfg \
 -L$(top_builddir)/src/d2k/collision \
 -L$(top_builddir)/src/d2k/modules \
 -L$(top_builddir)/src/d2k/ctrl \
 -L$(top_builddir)/src/d2k/gen \
 -L$(top_builddir)/src/d2k/metrics \
 -L$(top_builddir)/src/d2k/eval \
 -L$(top_builddir)/src/d2k/terrain \
 -L$(top_builddir)/src/d2k/pm \
 -L$(top_builddir)/src/d2k/disp 

AM_LFLAGS= -Pdf
LEX_OUTPUT_ROOT = lex.df
AM_YFLAGS= -d -pdf

DISTCLEANFILES = df_grammar.cxx df_grammar.h df_lexer.cxx

EXTRA_DIST = df_grammar.h pm.p fdf.c pmViewer.fd test.cdf test.mdf test2.cdf \
 mdfNew.c pmtest.cxx dfTest.cxx
