#!/usr/bin/perl
# 
# usage: getPopSizes.pl pm-log-files
#

my @total = ();
my @feasible = ();
my @optimal = ();
my $lastCnt = -1;
my $minPop = 0;

for $arg (@ARGV) {
  findMaxPopSize($arg);
}
print "\n";

sub findMaxPopSize {
  my $max = 0;
  my $fname = "$_[0]/pm.log";

  if (!open(INFILE, "$fname")) {
    if (!open(INFILE, "zcat $fname.Z |")) {
      print "can't open $fname or $fname.Z\n";
      return;
    }
  }

  while (<INFILE>) {
    chomp;
    if (/totalCfgs/) {
      s/\D//g;
      $max = $_ if ($_ > $max);
    }
  }
  close(INFILE);
  print "$max ";
}
