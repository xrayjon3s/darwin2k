if D2KXFORMS
DYNTESTPROGS = mtestGL 
else
DYNTESTPROGS = 
endif

CXXFLAGS = -g

bin_PROGRAMS =	dtest mtest $(DYNTESTPROGS)
bin_SCRIPTS = dyno-demos

BASELIBS = \
 -ldyno \
 -ldynoAux \
 -ltmatrix \
 -lddmisc \
 -lsvd \
 $(LAPACK_LIBS) \
 $(BLAS_LIBS) \
 $(PHOOEY_LIBS) \
 -lrapid 

STDGLLIBS = -ldynoGLDisp \
 $(D2K_FORMS_LIBS) $(GLLIB) $(GLULIB) -lm

mtestGL_SOURCES = mtest2.cxx 
mtestGL_LDFLAGS = -export-dynamic
mtestGL_LDADD   = -ldynoGLDisp $(STDGLLIBS) $(BASELIBS) @LIBDL@

mtest_SOURCES = mtest.cxx
mtest_LDFLAGS = -export-dynamic
mtest_LDADD = $(BASELIBS) -lm

dtest_SOURCES	=	dtest.cxx
dtest_LDFLAGS	=	-export-dynamic
dtest_LDADD	=	$(BASELIBS) -lm

INCLUDES = $(D2K_FORMS_CPPFLAGS) \
 -I$(top_srcdir)/src/ddcore/misc/ \
 -I$(top_srcdir)/src/ddcore/matrix \
 -I$(top_srcdir)/src/dyno/mechanism \
 -I$(top_srcdir)/src/dyno/dynoAux \
 -I$(top_srcdir)/src/dyno/dynoDisp 

LDFLAGS = $(D2K_LDFLAGS) -L$(top_builddir)/src/ddcore/misc \
 -L$(top_builddir)/src/ddcore/matrix \
 -L$(top_builddir)/src/ddcore/svd \
 -L$(top_builddir)/src/dyno/mechanism \
 -L$(top_builddir)/src/dyno/dynoAux \
 -L$(top_builddir)/src/dyno/dynoDisp \
 -L$(top_builddir)/src/rapid

EXTRA_DIST = test.p test0.p test1.p test2.p test4.p

CLEANFILES = dyno-demos

