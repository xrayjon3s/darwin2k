#!/bin/sh
# Makes the HTML documentation in build/darwin2k-docs with doc++, from the
# headers that contain MAKEDOC and the files in docs/.
set -e
cd "$(dirname "$0")/.."
out=build/darwin2k-docs
mkdir -p "$out"
{
  find src -name '*.h' -exec grep -Fl '/*MAKEDOC' {} +
  find docs -name '*.dxx'
} > build/doc++.files
doc++ -f --dir="$out" --html -I build/doc++.files
cp BUGS CHANGELOG LICENSE README.md RELNOTES "$out"
