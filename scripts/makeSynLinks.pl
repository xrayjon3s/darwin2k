#!/usr/bin/perl

$d2kdir = `echo \$D2K_HOME`;
chomp($d2kdir);

if (!$d2kdir) {
  die "D2K_HOME environment variable is not set"
}
print "d2k home: $d2kdir\n";

$libdir = "$d2kdir/lib";
$basename = $ARGV[0];

print "basename: $basename\n";

@archList = `ls $libdir`;
print "Architectures: @archList";
for $arch (@archList) {
  chomp($arch);
  doThatThang("$libdir/$arch/libsynEval#.so", $basename);
  doThatThang("$libdir/$arch/libsynEval#D.so", $basename);
  doThatThang("$libdir/$arch/libsynPM#.so", $basename);
}

sub doThatThang {
  my ($filename, $basename) = @_;
  my $temp, $temp2;
  ($temp = $filename) =~ s/#//;
  print "link: $temp\n";
  die "$temp is not a symlink.\n" if (-f $temp && !-l $temp);
  unlink($temp);

  ($temp2 = $filename) =~ s/#/$basename/;
  print "library: $temp2\n";
  if (!-e $temp2) {
    print "\n$temp2 does not exist; using Stub library.\n";
    ($temp2 = $filename) =~ s/#/Stub/;
  }

  system("ln -s $temp2 $temp");
}
