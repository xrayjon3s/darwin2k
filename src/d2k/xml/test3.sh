if test '!' -f ss; then
    ln -s ../test/demo/p/ss .;
fi
d2k-xml-test --dbfile=ss/componentDB --evfile=eval2.p \
  --cfgfile=test-config-broke.xml --svcfgfile=out2.xml
