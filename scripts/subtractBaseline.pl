#!/usr/bin/perl

$first = 1;
my %baseline;

open(OUTFILE, ">$ARGV[0].diff") || die "can't open $ARGV[0].diff for output";

while (<>) {
  if ($first) {
    if (/&/) {
      print OUTFILE;
      $first = 0;
    } else {
      chomp;
      my ($key, $val) = split(/ /, $_);
      $baseline{$key} = $val;
      print OUTFILE "$key 0\n";
    }
  } else {
    if (/&/) {
      print OUTFILE;
    } else {
      chomp;
      my ($key, $val) = split(/ /, $_);
      if (defined $baseline{$key}) {
	my $diff = $val - $baseline{$key};
	print OUTFILE "$key $diff\n";
      }
    }
  }
}
