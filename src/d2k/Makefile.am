SUBDIRS = \
 misc \
 db \
 cfg \
 modules \
 collision \
 ctrl \
 terrain \
 metrics \
 sensors \
 apl \
 disp \
 eval \
 gen \
 pm \
 xml \
 test

dist-hook:
	mkdir $(distdir)/doc
	cp -r $(srcdir)/doc $(distdir)
	mkdir $(distdir)/vis
	cp -r $(srcdir)/vis $(distdir)

EXTRA_DIST = README
