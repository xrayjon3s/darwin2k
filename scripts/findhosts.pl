#!/usr/bin/perl

$tempName = "/tmp/host.result";

@hosts = ("a-ha", "alarm", "b52", "biscotti", "biscuit", "brioche", "cars", 
	  "challah", "costello", "croissant", "crouton", "crumb", "crumpet",
	  "dexter", "eggo", "fixx", "foccacia", "french", "fugazi", "hoagie",
	  "jethro", "idol", "italian", "kaiser", "lavash", "madness", "matzo",
	  "meatloaf", "phish", "pooka", "popover", "pretzel", "rem", "roll",
	  "scone", "sourdough", "toaster", "yes"); 

foreach $name (@hosts) {
    @result = grep(/6\.[01234]/, `rsh $name uname -r`);

    if ($#result == 0) {
	# found 6.[0-4] in uname's output
	push(@goodHosts, $name);
	print "good: $name\n";
    } else {
	push(@badHosts, $name);
	print "bad:  $name\n";
    }
}

foreach $name (@goodHosts) {
  print "$name 1\n";
}

foreach $name (@badHosts) {
  print "$name 0\n";
}








