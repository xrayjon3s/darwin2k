#!/usr/bin/perl 

system("perl -i.bak -pe 's/(^irix62.*)\-O3/\$1\-g/' $ARGV[0]");
1;

