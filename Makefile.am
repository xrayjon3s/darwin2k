AUTOMAKE_OPTIONS = foreign
SUBDIRS = src makeModule

bin_SCRIPTS = darwin2k-config
d2klib_HEADERS = config.h

EXTRA_DIST = autogen.sh BUGS CHANGELOG LICENSE README RELNOTES TODO

DOCFILELIST=$(top_builddir)/doc++.files
HTMLBUILDDIR=$(top_builddir)/html

doc++: 
	fgrep -l '/*MAKEDOC' `find $(srcdir) -name '*.h'` > $(DOCFILELIST)
	if test -d $(HTMLBUILDDIR); then rm -rf $(HTMLBUILDDIR); fi
	mkdir $(HTMLBUILDDIR)
	doc++ -f --dir=$(HTMLBUILDDIR) --html -I $(DOCFILELIST)

$(DOCFILELIST):
	fgrep -l '/*MAKEDOC' `find $(srcdir) -name '*.h'` > $(DOCFILELIST)
#	find $(srcdir) -name '*.h' > $(DOCFILELIST)

dist-hook:
	mkdir $(distdir)/p
	cp -r $(srcdir)/p $(distdir)
	mkdir $(distdir)/scripts
	cp -r $(srcdir)/scripts $(distdir)

CLEANFILES = darwin2k-config
