#!/usr/sbin/perl

$afsDir = "/afs/cs/user/blah/";
$afsLib = "$afsDir/lib";
$localDir = "/IUS/usrp0/blah/";

system("rm -f $localDir/lib/libsyn*");
system("rm -f $localDir/lib32/libsyn*");
system("cp $afsLib/irix53/libsyn* /IUS/usrp0/blah/lib/");
system("cp $afsLib/irix62/libsyn* /IUS/usrp0/blah/lib32/");

