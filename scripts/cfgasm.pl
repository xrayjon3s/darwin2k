#!/usr/bin/perl

if (@ARGV != 1 && @ARGV != 2) {
  print "usage: cfgasm.pl <symbolic cfg file> [<output cfg file>]\n";
}

$symFile = $ARGV[0];

if (@ARGV == 2) {
  $lFile = $ARGV[1];
} else {
  $lFile = $symFile;
  if ($lFile =~ /\.sym$/) {
    $lFile =~ s/\.sym$//g;
  } else {
    $lFile .= ".l";
  }
}

open(SYMFILE, "$symFile") || die "can't open sym-file $symFile";

$modCnt = 0;
while (<SYMFILE>) {
  chomp;
  s/\s+$//g;
  if (/^\#.*/) {
    $sym = $_;
    $modNames[$modCnt] = $sym;
    print "Module $sym -> $modCnt\n";
    $modCnt++;
  }
}

close(SYMFILE);
open(SYMFILE, "$symFile") || die "can't open sym-file $symFile";
open(LFILE, ">$lFile") || die "can't open l-file $lFile";
while (<SYMFILE>) {
  next if (/^\#.*/);
  if (/\#/) {
    ($sym, $ref) = lookupSymbol($_);
    if ($ref < 0) {
      die "Couldn't find symbol '$sym'";
    }
    s/$sym/$ref/;
  }
  print LFILE $_;
}

sub lookupSymbol {
  $ref = 0;
  $line = $_[0];
  chomp($line);
  $line =~ s/^.*(\#.*)/$1/g;
  ($sym, $whatever) = split(/\s+/, $line, 2);
  for $ref (0..$#modNames) {
    if ($modNames[$ref] eq $sym) {
      return ($sym, $ref);
    }
  }
  return ($sym, -1);
}


