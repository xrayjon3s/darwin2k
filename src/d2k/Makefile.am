SUBDIRS = \
 misc \
 db \
 mechanism \
 cfg \
 modules \
 collision \
 ctrl \
 terrain \
 plan \
 metrics \
 sensors \
 apl \
 disp \
 eval \
 gen \
 pm \
 test

dist-hook:
	mkdir $(distdir)/doc
	cp -r $(srcdir)/doc $(distdir)
	mkdir $(distdir)/vis
	cp -r $(srcdir)/vis $(distdir)

EXTRA_DIST = README
