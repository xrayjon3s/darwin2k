#!/usr/bin/perl

open(INFILE, "<$ARGV[0]") || die "couldn't open $ARGV[0] for input.\n"; 

chomp($_ = <INFILE>);
@lastPt = split(/ /, $_, 3);
$dist = 0;

print "first pt: @lastPt\n"; 

while ($_ = <INFILE>) {
  chomp($_);
  @pt = split(/ /, $_, 3);
  print "\n@pt\n   ";
  $temp = 0;
  for $i (0..2) {
    $temp2 = $pt[$i]-$lastPt[$i];
    print "$temp2  ";
    $temp += $temp2 * $temp2;
  }
  $dist += sqrt($temp);
  @lastPt = @pt;
}

print "dist: $dist\n";
