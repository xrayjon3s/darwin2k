#!/usr/bin/perl

$metrics = "5";
$baseDir = "/user/blah/software/data/ssSimp/ops";
@dirs = qw(baseline cpco subp subp2);
@trials = (6..17);
@names = qw(t0 t5 t10 t25 t50);

my %timeHash;

for $dir (@dirs) {
  print "\n[$dir]\n";
  if (!defined $timeHash{$dir}) {
    my @list;
    $timeHash{$dir} = \@list;
  }

  for $trial (@trials) {
    my @times = findTimes("$baseDir/$dir/$trial/optimalStats");
    if ($#times > -1) {
      print "$trial: @times\n";
      push @{$timeHash{$dir}}, \@times;
    }
  }
}

for $i (0..4) {
  $name = "@names[$i]-$metrics";
  open(outfile, ">$name.dat") || die "can't open $name.dat for output.\n";

  for $dir (@dirs) {
    
    print outfile "# $dir\n";
    my $listRef = $timeHash{$dir};
    
    for $vals (@$listRef) {
      print outfile "$$vals[$i] ";
    }
    print outfile "\n\n";
  }
  close(outfile);
  system("/user/blah/scripts/makeScatterPlot.pl $name $name.dat");
}


sub max {
  if (@_[0] > @_[1]) { 
    return @_[0];
  }
  return @_[1];
}

sub findTimes {
  my $filename = @_[0];
  my %best;
  my @keys;
  my $t0 = 0;
  my $t5 = 0;
  my $t10 = 0;
  my $t25 = 0;
  my $t50 = 0;

  if (-f $filename) {
    if (!open(infile, $filename)) {
      print "ERROR opening $filename\n";
      return ();
    }
  } elsif (-f "$filename.Z") {
    if (!open(infile, "zcat $filename.Z |")) {
      print "ERROR opening $filename\n"; 
      return (); 
    }
  } else {
    print "can't open $filename or $filename.Z\n";
    return ();
  } 

  while (<infile>) {
    chomp;
    if (/best$metrics/c) {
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
  close(infile);
  #print "keys: @keys\n";
  
  for $key (@keys) {
    my $listRef = $best{$key};
    my $tt0 = 0;
    my $tt5 = 0;
    my $tt10 = 0;
    my $tt25 = 0;
    my $tt50 = 0;
    my $vals = $$listRef[-1];
    my $final = $$vals[1];

    #print "$key: final = $final\n";

    for $vals (reverse(@$listRef)) {
      my $time = $$vals[0];
      my $val = $$vals[1];

      #print "$time $val\n";

      $tt0 = $time if ($val <= $final);
      $tt5 = $time if ($val <= $final*1.05);
      $tt10 = $time if ($val <= $final*1.1);
      $tt25 = $time if ($val <= $final*1.25);
      $tt50 = $time if ($val <= $final*1.50);
    }
    $t0 = max($t0, $tt0);
    $t5 = max($t5, $tt5);
    $t10 = max($t10, $tt10);
    $t25 = max($t25, $tt25);
    $t50 = max($t50, $tt50);
  }

  return ($t0, $t5, $t10, $t25, $t50);
}
