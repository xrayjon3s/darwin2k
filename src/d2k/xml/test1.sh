if test '!' -f ss; then
    ln -s ../test/demo/p/ss .;
fi
d2k-xml-test --dbfile=ss/componentDB --evfile=eval2.p \
  --cfgfile=test-config.xml --svcfgfile=out2.xml
d2k-xml-test --dbfile=ss/componentDB --evfile=eval2.p --cfgfile=out2.xml
