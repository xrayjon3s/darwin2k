AUTOMAKE_OPTIONS = foreign
SUBDIRS = src makeModule

bin_SCRIPTS = darwin2k-config
d2kdata_HEADERS = config.h

EXTRA_DIST = autogen.sh BUGS CHANGELOG LICENSE README RELNOTES TODO

dist-hook:
	mkdir $(distdir)/p
	cp -r $(srcdir)/p $(distdir)
	mkdir $(distdir)/scripts
	cp -r $(srcdir)/scripts $(distdir)

CLEANFILES = darwin2k-config
