#!/usr/bin/perl
# 
# usage: getPopSizes.pl [<min pop>] < pm.log > xmgr-file
#

my @total = ();
my @feasible = ();
my @optimal = ();
my $lastCnt = -1;
my $minPop = 0;

if ($#ARGV > -1) {
  $minPop = $ARGV[0];
  $#ARGV = -1;
}

while (<>) {

  chomp;
  if (/^\d+$/c) {
    $lastCnt = $_;
  } elsif (/totalCfgs/c && $lastCnt > $minPop) {
    s/\D//g;
    my @temp = ($lastCnt, $_);
    push(@total, \@temp);
  } elsif (/feasibleCfgs/c && $lastCnt > $minPop) {
    s/\D//g;
    my @temp = ($lastCnt, $_);
    push(@feasible, \@temp);
  } elsif (/optimalCfgs/c && $lastCnt > $minPop) {
    s/\D//g;
    my @temp = ($lastCnt, $_);
    push(@optimal, \@temp);
  }
}

printVals(\@total);
print "&\n";
printVals(\@feasible);
print "&\n";
printVals(\@optimal);

sub printVals {
  my $listRef = $_[0];

  for $itemRef (@$listRef) {
    print " @{$itemRef}\n";
  }
}
