#!/usr/bin/perl

@f = `w`; 
if ($multiproc = grep(/enya/, `hostname`)) {
  print "running on enya\n";
}
$_ = shift @f;
s/^.*average\://;
@_ = split(',');
$load = $_[1];
print "load: $load\n";

if (!$multiproc && $load > 2.0) {
  print "busy: high load\n";
  exit(0);  
}

@f = grep(!/User/, @f); # ignore title line
@f = grep(!/blah/, @f); # ignore title line

$bad = 0;

foreach $i (@f) { 
  substr($i, 0, 36) = "";  # cut off the first 31 chars
  substr($i, 7) = "";

  if ((!grep(/[:d]/, $i)) && $i < 10) {
    $bad++;
    if (!$multiproc || $bad > 2) {
      print "busy $bad\n";
      exit(0);
    }
  } 
}

printf("idle\n", $bad);
exit(1);
