#!/usr/bin/perl
# fff.pl - find first feasible configuration for each req. group
#


foreach $dir (@ARGV) {
  my $fromLog = 0;
  my @lines;
  my @spew;

  $pmfile = "$dir/pm.log";

  if (-f $pmfile) {
    open(INFILE, $pmfile);
  } else {
    open(INFILE, "zcat $pmfile.Z |");
  }
  while (<INFILE>) {
    chomp;
    if (/feasibleCfgs|^\d+$|Moving/) {
      push @spew, $_;
    }
  }
  
  my $lastNum = 0;
  my $lastNumFeasible = 0;
  my $lastAdv = 0;
  for $_ (@spew) {
    if (/^\d+$/) {
      $lastNum = $_;
    } elsif (/Moving/) {
      $lastAdv = $lastNum;
    } else {
      s/\D//g;
      if ($_ > 0 && $lastNumFeasible == 0) {
	push @lines, $lastNum - $lastAdv;
      }
      $lastNumFeasible = $_;
    }
  }
  # add entry for time spend in last req group

  push @lines, $lastNum - $lastAdv; 

  print "$dir: @lines\n";
}
