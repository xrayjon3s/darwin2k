#!/usr/bin/perl

open(outfile, ">ivis.iv") || die "can't open ivis.iv";
$nlines = 0;

print outfile "#Inventor V2.1 ascii\n";
print outfile "Separator {\n";
print outfile "  DrawStyle {\n";
print outfile "    lineWidth 1\n";
print outfile "  }\n";
print outfile "  Coordinate3 {\n";
print outfile "    point [ ";

while (<>) {
  if (/^LINE:/) {
    s/LINE: //;
    my @points = split(/ /);
    print outfile "      @points[0..2],\n    @points[3..5]\n,";
    $nlines++;
  }
}

print outfile "      ]\n";
print outfile "  }\n";

print outfile "  LineSet {\n";
print outfile "    startIndex 0\n";
print outfile "    numVertices [";

for $i (1..$nlines-1) {
  print outfile "2,";
}
print outfile "2]\n";
print outfile "  }\n";
print outfile "}\n\n";

close(outfile);
