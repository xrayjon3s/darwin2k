#!/usr/bin/perl -w

#
# startup code for synthesis stuff
#

$rtcdir = "/home/cat/software/external/rtc";
$font = "-sgi-screen-medium-*-*-*-*-150-*-*";

open HOSTS, "< $ARGV[0]" or die "couldn't open host file $ARGV[0]";

&main();

sub main {
  # get display & rtcserver lines

  chomp($display = <HOSTS>);
  print "display: $display\n";
  chomp($line = <HOSTS>);
  @_ = split(/[ \t]+/, $line);
  
  if ($#_ != 2) {
      die "Need hostname, architecture, and run flag for rtcserver";
  }
  
  
  # start the RTC server

  $rtchost = $_[0];
  $arch = $_[1];
  $runflag = $_[2];

  print "RTC server: $rtchost\n";
  $ENV{RTCHOST} = $rtchost;
  $ENV{DISPLAY} = $display;
  
  killServer($rtchost, "$rtcdir/bin/$arch/rtcserver", $runflag);
  
  # get PM line  

  chomp($line = <HOSTS>);
  split(/[ \t]+/, $line);
  if ($#_ != 3) {
      die "Need hostname, architecture, p-file, and runflag for PM";
  }

  print "pm runflag: $_[3]\n";
  
  killPM(@_);
  
  print("Starting evaluators.\n");

  while (chomp($_ = <HOSTS>)) {
      $_ =~ s/#.*//;
      next if (m/^[ \t]*$/);
      @_ = split(/[ \t]+/, $_);
      die "Bad evaluator line: @_" if ($#_ != 1);
      killModule(@_);
  }

  print "Waiting to kill shells...\n";
  sleep(10);

  print "Killing shells.\n";
  killShells();
}


sub killServer {
  my ($machine, $cmd, $runflag) = @_;

  return if ($runflag == 0);

  system("rtckill $machine all");
}



sub killPM {
  my ($machine, $arch, $paramFile, $runFlag) = @_;

  return if ($runFlag == 0);

  print "PM running on $machine, p-file = $paramFile\n";

  system("xhost + $machine > /dev/null");
  $cmd = "rsh -n $machine xterm -display $display -font \\\'$font\\\' -geom 80x30 " .
    "-title PM@$machine -e 'bin/pm.$arch $paramFile' &";
  system($cmd);
}



sub startModule {
  my ($machine, $runFlag) = @_;

  return if ($runFlag == 0);

  system("xhost + $machine > /dev/null");
  $cmd = "rsh -n $machine \'bin/evalStart.pl $rtchost $display\' &";
  system($cmd);
}

sub killShells {
  @_ = grep /rsh/, `ps`;
  
  print " pids: ";
  foreach (@_) {
    @fields = split(' ', $_);
    push (@pids, $fields[0]);
    if ($#pids > 30) {
      print "@pids ";
      system("kill -9 @pids");
      $#pids = -1;
    }
    
  }
  
  print "@pids\n";
  system("kill -9 @pids");
}



