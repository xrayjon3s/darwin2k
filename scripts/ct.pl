#!/usr/bin/perl

my $dbfile = "/user/blah/p/ssSimp/ssDB";
my $numTaskParams = 6;
my $maxNumTopos = 0;

my @metaTopoList;

my $graphFile = shift(@ARGV);

die "$graphFile already exists" if (-e $graphFile);
open(GRAPHFILE, ">$graphFile") || die "can't open $graphFile for output.\n";
print "writing $graphFile\n";

foreach $popFile (@ARGV) {
  my @topoList = doCounting($popFile);
  if ($#topoList > $maxNumTopos) {
    $maxNumTopos = $#topoList;
  }
  push @metaTopoList, \@topoList;
}

print "maxNumTopos: $maxNumTopos\n";
print "last topo file: $#metaTopoList\n";

# we're going to make $maxNumTopos+1 datasets, so loop over that first
# skip $i = 0, since 0th element in each list is iteration number
for $i (1..$maxNumTopos) {

  # loop over all topoLists, since we need to grab the i'th datapoint from 
  # each
  for $topoCount (0..$#metaTopoList) {
    my $listRef = $metaTopoList[$topoCount];
    if ($i <= $#{$listRef}) {
      print GRAPHFILE "$$listRef[0] $$listRef[$i]\n";
    } else {
      print GRAPHFILE "$$listRef[0] 0\n";
    }
  }
  print GRAPHFILE "&\n";
}

sub doCounting {
  my $popFilename = $_[0];
  my @topoList;
  my $num = $popFilename;
  $num =~ s/\D//g;
  print "num: $num\n";
  push @topoList, $num;

  system("removeFitnessAndId.pl $popFilename > tempPop");
  system("countTopo tempPop $dbfile $numTaskParams > /dev/null");
  @topos = `grep \\\* topo.out`;
  foreach $topo (@topos) {
    $topo =~ s/\* [\d]+//;
    $topo =~ s/:[.\s\d]*//;
    push(@topoList, $topo);
  }
  unlink("tempPop");
  unlink("topo.out");
  return @topoList;
}
