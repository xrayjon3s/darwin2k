#!/usr/bin/perl -w

$metric = "6";
$baseDir = "/user/blah/software/data/ssSimp/ops";
@dirs = qw(baseline cpco subp subp2);
@trials = (6..17);
$interval = 200;


open(OUTFILE, ">avg$metric") || die "can't open output file\n";

$first = 1;

for $dir (@dirs) {
  my %sampHash;
  my @keys;
  
  print OUTFILE "&\n" if (!$first);
  $first = 0;

  for $trial (@trials) {
    my @samples = findTimes("$baseDir/$dir/$trial/optimalStats");
    next if ($#samples == -1);
    for $sampleList (@samples) {
      $key = $$sampleList[0];
      $val = $$sampleList[1];
      if (!defined $sampHash{$key}) {
	my @samp = (0, 0);
	$sampHash{$key} = \@samp;
	push @keys, $key;
      }
      my $listref = $sampHash{$key};
      #print "<$$listref[0] $$listref[1] $val>\n";
      $$listref[0] = ($$listref[0]*$$listref[1] + $val);
      $$listref[1]++;
      $$listref[0] /= $$listref[1];
      #print "<$$listref[0] $$listref[1]>\n";
    }
  }

  for $key (@keys) {
    defined $sampHash{$key} || die "bad key $key";
    $listref = $sampHash{$key};
    print OUTFILE "$key $$listref[0]\n";
    print "$key $$listref[0] $$listref[1]\n";
  }
}

close(OUTFILE);

sub findTimes {
  my $filename = $_[0];
  my %best;
  my @keys;
  my @samples;

  print "\n$filename\n";

  if (-f $filename) {
    if (!open(INFILE, $filename)) {
      print "ERROR opening $filename\n";
      return ();
    }
  } elsif (-f "$filename.Z") {
    if (!open(INFILE, "zcat $filename.Z |")) {
      print "ERROR opening $filename\n"; 
      return (); 
    }
  } else {
    print "can't open $filename or $filename.Z\n";
    return ();
  } 

  while (<INFILE>) {
    chomp;
    if (/best$metric/c) {
      my ($key, $time, $val) = split(/ /);
      if (!defined $best{$key}) {
	my @list = ();
	$best{$key} = \@list;
	push @keys, $key;
	#print "new metric: $key\n";
      }
      my @tlist = ($time, $val);
      $listRef = $best{$key};
      push @$listRef, \@tlist;
    }
  }
  close(INFILE);
  #print "keys: @keys\n";
  
  for $key (@keys) {
    my $listRef = $best{$key};
    my $lim = 0;

    #print "$key: final = $final\n";

    for $vals (@$listRef) {
      my $time = $$vals[0];
      my $val = $$vals[1];

      if ($time >= $lim) {
	my $t = int($time/$interval)*$interval;
	my @tempList = ($t, $val);
	#print "@tempList\n";
	push @samples, \@tempList;
	$lim += $interval;
      }
    }
  }

  return @samples;
}
