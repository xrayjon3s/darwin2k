#!/usr/sbin/perl

@f = `w`; 
$hostname = `hostname`;

if ($multiproc = grep(/enya|kerch/, $hostname)) {
  print "running on multiproc\n";
}
$IUS = grep(/ius/, $hostname);
if ($IUS) {
  print "Running on a VASC machine.\n";
}
$_ = shift @f;
#@fields = split(',');
#$users = $fields[1];
#$users =~ s/[\D]//g;
#print "users: $users\n";
s/^.*average\://;
@_ = split(',');
$load = $_[1];
print "load: $load\n";

@f = grep(!/User/, @f); # ignore title line
@f = grep(!/blah/, @f); # ignore my lines line

$bad = 0;
$users = $#f+1;
print "non-blah users: $users\n";

if (!$multiproc && $load > 1.75 && ($users > 0 || $IUS)) {
  print "busy: high load [returning 1]\n";
  exit(1);  
}

foreach $i (@f) { 
  substr($i, 0, 36) = "";  # cut off the first 31 chars
  substr($i, 7) = "";

  if ((!grep(/[:d]/, $i)) && $i < 10) {
    $bad++;
    if (!$multiproc || $bad > 2) {
      print "busy: active terminals [returning 2]\n";
      exit(2);
    }
  } 
}

printf("idle\n", $bad);
exit(0);
