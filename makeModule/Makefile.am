AUTOMAKE_OPTIONS = foreign

bin_SCRIPTS = darwin2k-makemod

CLEANFILES = darwin2k-makemod

d2kmmdata_DATA = \
 _README_in\
 _INSTALL_in\
 _Makefile.am_in \
 _autogen.sh_in \
 _build.sh_in \
 _configure.in_in \
 _modnameEval.cxx_in \
 _modnameEval.h_in \
 _modnameLocal.h_in \
 _modnameModules.cxx_in \
 _modnameModules.h_in

dist-hook:
	cp $(srcdir)/_*_in $(distdir)

