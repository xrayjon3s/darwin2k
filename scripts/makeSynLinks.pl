#!/usr/bin/perl

# useful values for @archList are: 
#  "lin"     - linux
#  "irix62"  - irix 6.2
#  "irix64"  - irix 6.4
#  "solaris" - solaris 
# include all architectures you want to build for.  For example, if you're
# building for linux and irix 6.2, you want:
#  @archList = ("lin", "irix62")
@archList = ("lin");
$d2kdir = "/home/cleger/darwin2k";


$libdir = "$d2kdir/lib";
$basename = $ARGV[0];

print "basename: $basename\n";

for $arch (@archList) {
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
