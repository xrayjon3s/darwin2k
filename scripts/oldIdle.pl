#!/usr/bin/perl

@f = `finger`; 
if ($multiproc = grep(/enya/, `hostname`)) {
  print "running on enya\n";
}
@f = grep(!/\[/, @f); # ignore hostname (if any)
@f = grep(!/blah/, @f); # ignore blah

if (!grep(/Name/, @f)) {
  printf("no one logged on\n");
  exit(1);
}
@f = grep(!/Name/, @f); # ignore header

foreach $i (@f) { 
  substr($i, 0, 31) = "";  # cut off the first 31 chars

  $i =~ s/\S+\s+//; # get rid of the first non-whitespace thing
  $i =~ s/[A-Z].*//; # get rid of UPPERCASE letters and everything after (Wed. ...)

  if ((!grep(/[:d]/, $i)) && $i < 15) {
    $bad++;
  }
}

if (!$multiproc && $bad || $bad > 2) {
  printf("busy %s\n", $bad);
  exit(0);
} else {
  printf("idle %s\n", $bad);
  exit(1);
}
