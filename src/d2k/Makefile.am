SUBDIRS = \
 misc \
 d2kcore \
 modules \
 collision \
 ctrl \
 terrain \
 metrics \
 sensors \
 disp \
 db \
 eval \
 apl \
 pm \
 xml \
 test

dist-hook:
	mkdir $(distdir)/doc
	cp -r $(srcdir)/doc $(distdir)
	mkdir $(distdir)/vis
	cp -r $(srcdir)/vis $(distdir)

EXTRA_DIST = README
