#!/usr/bin/perl 

system("perl -i.bak -pe 's/(^irix62.*)\-g/\$1\-O3/' $ARGV[0]");
1;

