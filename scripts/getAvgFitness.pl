#!/usr/bin/perl

my @vals;

while (<>) {
  chomp;
  if (/^  [\d]+ \[[\d]+\] [\d.]+  /) {
    my ($cnt, $whichMetric, $val) = split(' ');
    $whichMetric =~ s/[\D]//g;
    push @{$vals[$whichMetric]}, "$cnt $val\n";
  }
}

for $i (0..$#vals) {
  open OUT, ">metric$i" || die "can't open metric$i for output.\n";
  print OUT @{$vals[$i]};
  close OUT;
}
