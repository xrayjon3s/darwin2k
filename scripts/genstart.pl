#!/usr/bin/perl -w

#
# startup code for synthesis stuff
#

$rtcDir = "/home/cat/software/external/rtc";
my $rtchost;
my $startServers = 1;

for $i (0..$#ARGV) {
  $arg = $ARGV[$i];
  if ($arg eq "-ns") {
    print "----Not starting servers----\n";
    $startServers = 0;
    splice(@ARGV, $i, 1);
    $i--;
  }
}

print @ARGV;

open HOSTS, "< $ARGV[0]" or die "couldn't open host file $ARGV[0]";

# get display & rtcserver lines

chomp($display = <HOSTS>);
print "display: $display\n";
chomp($line = <HOSTS>);
@_ = split(/\s+/, $line);

die "Need hostname, arch, r/s, and run flag for rtcserver" if ($#_ != 3);



# start the RTC server

$rtchost = $_[0];

print "RTC server: $rtchost\n";
$ENV{RTCHOST} = $rtchost;
$ENV{DISPLAY} = $display;

$rtcCmd = "$rtcDir/bin/$_[1]/rtcserver";

startServer($rtchost, $rtcCmd, $_[2], $_[3]);

# get PM line - machine, arch, p-file, s/r, runflag

chomp($line = <HOSTS>);
@_ = split(/\s+/, $line);
die "Need more arguments for PM" if ($#_ != 4);

print "pm runflag: $_[4]\n";

if ($#ARGV == 1) {
  # pm.p was supplied on the command line, so put it into the
  # argument list for startPM()
  if (-f $ARGV[1]) {
    $_[2] = $ARGV[1];
  } else {
    die "pm parameter file $ARGV[1] can't be opened.";
  }
}

startPM(@_);

print("Starting evaluators.\n");

while (<HOSTS>) {
  chomp;
  s/\#.*$//;
  next if (/^\s*$/);
  @_ = split(/\s+/, $_);
  die "Bad evaluator line: @_" if ($#_ != 2);
  startModule(@_);
}

print "Waiting to kill shells...\n";
sleep(120);

print "Killing shells.\n";
killShells();

sub makeRemoteCmd {
  if ($_[0] eq "s") {
    $_ = "ssh"; 
#    $_ = "ssh -o'BatchMode yes' ";
  } else {
    $_ = "rsh";
  }
  return $_;
}

sub startServer {
  my ($machine, $cmd, $remoteCmd, $runflag) = @_;

  return if ($runflag == 0 || $startServers == 0);

  $remoteCmd = makeRemoteCmd($remoteCmd);

  system("xhost + $machine");
  $cmd = "$remoteCmd -n $machine xterm -display $display -iconic -geom 60x10 " .
    "-title \\\'RTC server\\\' -icontitle \\\'RTC server\\\' -e \'$cmd\' &";

  print "rtc command: \n$cmd\n";
  system($cmd);
}



sub startPM {
  my ($machine, $arch, $paramFile, $remoteCmd, $runFlag) = @_;

  return if ($runFlag == 0 || $startServers == 0);

  $remoteCmd = makeRemoteCmd($remoteCmd);

  print "PM running on $machine, p-file = $paramFile\n";

  system("xhost + $machine > /dev/null");
  $cmd = "$remoteCmd -n $machine xterm -display $display -geom 80x30 " .
    "-title PM@$machine -e bin/pm.$arch $paramFile &";
  system($cmd);
}



sub startModule {
  my ($machine, $remoteCmd, $runFlag) = @_;

  return if ($runFlag == 0);
  if ($remoteCmd eq "s") {
    sleep(1);
  }
  $remoteCmd = makeRemoteCmd($remoteCmd);

  system("xhost + $machine > /dev/null");
  $cmd = "$remoteCmd -n $machine \'bin/evalStart.pl $rtchost $display\' &";
  system($cmd);
}

sub killShells {
  @_ = grep /rsh/, `ps`;
  
  print " pids: ";
  foreach (@_) {
    @fields = split(' ', $_);
    push (@pids, $fields[0]);
  }
  
  print "pids: @pids\n";
  kill(9, @pids) if ($#pids != -1); 
}



