SUBDIRS = \
 path \
 rover \
 walker \
 ff \
 demos

# sky 

dist-hook:
	mkdir $(distdir)/ap
	cp -r $(srcdir)/ap $(distdir)
	mkdir $(distdir)/example
	cp -r $(srcdir)/example $(distdir)
	mkdir $(distdir)/stack
	cp -r $(srcdir)/stack $(distdir)
