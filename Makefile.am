AUTOMAKE_OPTIONS = foreign
SUBDIRS = src
EXTRA_DIST = autogen.sh \
 BUGS CHANGELOG LICENSE README RELNOTES TODO

dist-hook:
	mkdir $(distdir)/p
	cp -r $(srcdir)/p $(distdir)
	mkdir $(distdir)/scripts
	cp -r $(srcdir)/scripts $(distdir)
