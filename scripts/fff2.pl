#!/usr/bin/perl
# fff2.pl - find first feasible configuration using 'first feasible' tag
#

my @lines;

foreach $dir (@ARGV) {
  my $num;
  
  $pmfile = "$dir/pm.log";
  
  if (-f $pmfile) {
    open(INFILE, $pmfile);
  } else {
    open(INFILE, "zcat $pmfile.Z |");
  }
  while (<INFILE>) {
    chomp;
    if (/^first feasible/) {
      chomp;
      s/^.*\[//cg;
      s/\].*$//cg;
      print "$dir: $_\n";
      $num = $_;
    }
  }
  push @lines, $num;
}

print "@lines\n";
