#!/usr/bin/perl

@ptab = (0.55, 0.6, 0.65, 0.70, 0.75, 0.80, 0.85, 0.90, 0.95, 0.975, 0.99, 0.995);
@ttab10 = (0.129, 0.261, 0.398, 0.543, 0.703, 0.883, 1.100, 1.383, 1.833, 2.262, 2.821, 3.250);

die "usage: $0 mu0 sample-mean sample-std" if ($#ARGV != 2);

$confidence = ttest($ARGV[0], $ARGV[1], $ARGV[2], 10);

print "confidence: $confidence\n";

sub ttest {
  my $mu0 = $_[0];
  my $xbar = $_[1];
  my $std = $_[2];
  my $n = $_[3];

  my $sbar = $std*$std*$n;

  print "sbar: $sbar\n";

  if ($mu0 > $xbar) {
    # normally it's $xbar-$mu0, but for us smaller is better
    print "null hypothesis is xbar > mu0\n";
    $u = sqrt($n)*($mu0-$xbar) / sqrt($sbar/($n-1));
  } else {
    print "null hypothesis is xbar < mu0\n";
    $u = sqrt($n)*($xbar-$mu0) / sqrt($sbar/($n-1));
  }

  print "u: $u\n";

  for $j (0..$#ttab10) {
    $i = $#ttab10-$j;
    print "$i  $ttab10[$i]\n";
    if ($u > $ttab10[$i]) {
      return $ptab[$i];
    }
  }
}





