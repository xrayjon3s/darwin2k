#!/usr/bin/perl -w
$| = 1;

use IO::Handle;

open(LOG, "> batch.log") || print "warning: can't open batch.log";

main();

sub main {
  my $rtcHost;
  my $batchFile = $ARGV[0];
  my $hostFile = $ARGV[1];
  my $totalRuns = 0;
  my $failures = 0;
  my @runs;

  if ($#ARGV != 1) {
    print "usage: genbatch.pl batch-file host-file\n";
    exit 1;
  }
  
  if (-f "pm.log") {
    die "please remove pm.log, as it is used for process control.";
  }

  @saveFiles = qw(best*.l pm.log optimal* pop*.l final*.l scat* fitness* init*.l core firstFeasible*.l);
  @compressFiles = qw(pm.log optimal* pop*.l final*.l scat* init*.l core);

  open(INFILE, $batchFile) || die "can't open batch file $batchFile";

  $rtcHost = parseHostFile($hostFile);
  logMessage("\n*****************************************************\n");

  while (<INFILE>) {
    chomp;
    s/\#.*$/ /;
    next if (/^\s*$/);
    
    my ($pfile, $saveDir) = split(/\s+/);
    push @runs, ($pfile, $saveDir);
    print "[$pfile $saveDir]\n";
  }
  close(INFILE);

  while ($#runs > -1) {
    $pfile = shift @runs;
    $saveDir = shift @runs;
    if (!-d $saveDir) {
      logMessage("creating $saveDir\n");
      mkdir($saveDir, 0775);
    }
    if (!-d $saveDir) {
      logMessage("$saveDir does not exist, and unable to make directory\n");
      next;
    }

    print LOG "\n\n\n****************************************************\n";
    print LOG "***  starting experiment: $pfile\n";
    print LOG "****************************************************\n";
    system("genstart.pl $hostFile $pfile ");
    $totalRuns++;
    
    if (!waitForPMStart(180)) {
      logMessage("*** waitForPMStart() failed!\n");
      doKill($rtcHost);
      $failures++;
    } elsif (!waitForPMEnd()) {
      logMessage("*** pm.log untouched - assuming PM died\n");
      doKill($rtcHost);
      $failures++;
    }

    if (-f "/user/blah/finalOpt.l") {
      system("rm -f /user/blah/optimal.l");
    }
    system("mv -f @saveFiles $saveDir");
    @tempFiles = @compressFiles;
    map { $_ = "$saveDir/$_" } @tempFiles;
    system("compress @tempFiles");
    logMessage("\n--------------finished experiment---------------\n\n\n");
  }
  logMessage("finished all experiments.\n");
  logMessage("$totalRuns runs total, $failures failure(s).\n");
  exit($failures);
}


#
# parseHostFile - reads RTC server machine from host file
#
sub parseHostFile {
  my $hostFile = $_[0];
  open(HOSTS, $hostFile) || die "can't open host file $hostFile";
  
  # get display line  
  chomp($_ = <HOSTS>);

  # get rtcserver line  
  chomp($_ = <HOSTS>);
  @_ = split(/\s+/);
  if ($#_ != 3) {
      print "Need hostname, arch, remote cmd, and run flag for rtcserver\n";
      print "got: @_\n";
      print "(file $hostFile)\n";
  }
  my $rtcHost = $_[0];
  print "RTC server: $rtcHost\n";
  close(HOSTS);

  return $rtcHost;
}



sub waitForPMStart {
  my $timeout = $_[0]/5;
  my $cnt;
  for ($cnt = 0; $cnt < $timeout && !(-f "pm.log"); $cnt++){
    sleep 5;
  }
  if ($cnt == $timeout) {
    logMessage("*** timed out waiting for PM to start.\n");
    return 0;
  }
  return 1;
}



sub waitForPMEnd {
  my $sleepTime = 15;
  my $deadTime = 0;
  my $lastSize = -1;
  my $totalTime = 0;

  while (!-f "finalOpt.l") {
    $sleepTime = 15;
    my $size = -s "pm.log";

    if ($size != $lastSize) {
      $lastSize = $size;
      $deadTime = 0;
    } else {
      $deadTime += $sleepTime;
      if ($deadTime > 240 && $totalTime > 240) {
	@lastLine = `tail -1 ~/pm.log`;
	print "***lastLine: $lastLine[0]\n";
	if ($lastLine[0] =~ /[Pp]ass [01]/) {
	  # could be decimating population; this takes a while
	  print "decimating population\n";
	  $sleepTime = 1200;
	} else {
	  return 0;
	}
      }
    }
    $totalTime += $sleepTime;
    sleep($sleepTime);
  }

  return 1;
}

sub doKill {
  my $rtcHost = $_[0];

  system("rtckill $rtcHost all");
  sleep(10);
  @pids = grep(/rtckill/, `ps`);
  if ($#pids != -1) {
    kill 9, @pids;
  }
}

sub logMessage {
  print LOG @_;
  LOG->autoflush(1);
  print @_;
  STDOUT->autoflush(1);
#    my $oldfh = select(LOG); $| = 1; select($oldfh);  $| = 1;
}
