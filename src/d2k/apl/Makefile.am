SUBDIRS = \
 walker \
 ff \
 rover \
 sky

# ffw \

dist-hook:
	mkdir $(distdir)/ap
	cp -r $(srcdir)/ap $(distdir)
	mkdir $(distdir)/example
	cp -r $(srcdir)/example $(distdir)
	mkdir $(distdir)/stack
	cp -r $(srcdir)/stack $(distdir)
