#!/usr/bin/perl
#
# ccc.pl - count component combinations
#
# usage: ccc.pl <componentDB> <component context>
#

die "usage: ccc.pl <componentDB> <component context>" if ($#ARGV != 1);

$componentDB = $ARGV[0];
$context = $ARGV[1];

open (COMPFILE, "$componentDB") || die "can't open $componentDB";

while (<COMPFILE>) {
}
