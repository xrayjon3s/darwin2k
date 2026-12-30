AUTOMAKE_OPTIONS = foreign
SUBDIRS = src makeModule

bin_SCRIPTS = darwin2k-config busy.pl
d2klib_HEADERS = d2kconfig.h
d2kinclude_HEADERS = d2kconfig.h

TEXT_FILES = $(srcdir)/BUGS \
	$(srcdir)/CHANGELOG \
	$(srcdir)/INSTALL \
	$(srcdir)/LICENSE \
	$(srcdir)/README.md \
	$(srcdir)/RELNOTES \
	$(srcdir)/TROUBLESHOOTING

EXTRA_DIST = autogen.sh BUGS CHANGELOG LICENSE README.md RELNOTES TODO busy.pl \
	depcomp

D2K_DOCFILELIST=$(top_builddir)/doc++.files
D2K_HTMLBUILDDIR=$(top_builddir)/darwin2k-docs

DYNO_DOCFILELIST=$(top_builddir)/dyno.doc++.files
DYNO_HTMLBUILDDIR=$(top_builddir)/dyno-docs

doc++: 
	fgrep -l '/*MAKEDOC' `find $(srcdir) -name '*.h'` > $(D2K_DOCFILELIST)
	find $(srcdir) -name '*.dxx' >> $(D2K_DOCFILELIST) 
	if test -d $(D2K_HTMLBUILDDIR); then rm -rf $(D2K_HTMLBUILDDIR); fi
	mkdir $(D2K_HTMLBUILDDIR)
	doc++ -f --dir=$(D2K_HTMLBUILDDIR) --html -I $(D2K_DOCFILELIST)
	cp $(TEXT_FILES) $(D2K_HTMLBUILDDIR)

#	fgrep -l '/*MAKEDOC' `find $(srcdir)/src/dyno $(srcdir)/src/ddcore -name '*.h'` > $(DYNO_DOCFILELIST)
#	if test -d $(DYNO_HTMLBUILDDIR); then rm -rf $(DYNO_HTMLBUILDDIR); fi
#	mkdir $(DYNO_HTMLBUILDDIR)
#	doc++ -f --dir=$(DYNO_HTMLBUILDDIR) --html -I $(DYNO_DOCFILELIST)
#	cp $(TEXT_FILES) $(DYNO_HTMLBUILDDIR)

dist-hook: doc++
	find $(srcdir) \( -name core -o -name *spew* \) -exec rm -i {} \;
	find $(distdir) \( -name core -o -name *spew* \) -exec rm -i {} \;
	mkdir $(distdir)/p
	cp -r $(srcdir)/p $(distdir)
	mkdir $(distdir)/macros
	cp -r $(srcdir)/macros $(distdir)
	mkdir $(distdir)/scripts
	cp -r $(srcdir)/scripts $(distdir)
	cp -r $(D2K_HTMLBUILDDIR) $(distdir)
	cp $(TEXT_FILES) $(D2K_HTMLBUILDDIR)
	cp -r $(srcdir)/cfg-scripts $(distdir)

CLEANFILES = darwin2k-config
