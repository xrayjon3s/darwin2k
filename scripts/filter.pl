#!/usr/bin/perl
my $suffix;
$| = 1;

$filename = $ARGV[0];

if ($#ARGV == 1) {
  $suffix = $ARGV[1];
} else {
  $suffix = "";
}

#@varNames = qw(val0 val1 val2 val3 dval0 dval1 dval2 dval3 ddval0 ddval1 ddval2 ddval3);
@varNames = qw(x0 x1 x2 x3 x4 x5 xdot0 xdotdot0 xdotdot1 xdotdot2 xdotdot3 xdotdot4 xdotdot5); 

#@varNames = qw(a0 a1 a2 a3 a4 adot0 adot1 adot2 adot3 adot4 adotdot0 adotdot1 adotdot2 adotdot3 adotdot4); 

open(infile, $filename) || die "can't open $filename";
print "reading $filename...";
@lines = <infile>;
print "done.\n";
close (infile);

foreach $i (0..$#varNames) {
  $name = $varNames[$i];
  $tempfile = $name.$suffix;
  print "$tempfile\n";

  open OUT, ">$tempfile" || die "can't open $tempfile: $!\n";
  foreach $str (@lines) {
    if ($str =~ s/^($name)(:|\b)//c) {
      print OUT $a;
    }
  }
  close OUT;
}

