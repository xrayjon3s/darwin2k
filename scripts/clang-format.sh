#!/bin/sh
# Formats the C++ sources with the style in .clang-format.
#   scripts/clang-format.sh            rewrite files in place
#   scripts/clang-format.sh --check    only report files that would change
cd "$(dirname "$0")/.." || exit 1
if [ "$1" = "--check" ]; then
  set -- --dry-run --Werror
else
  set -- -i
fi
# Leaves out third-party code (rapid, svd, arcball, XForms, volInt) and old
# generated parsers.
git ls-files 'src/*.cxx' 'src/*.h' 'tests/*.cxx' 'tests/*.h' |
  grep -vE '^src/(rapid|ddcore/svd)/|/df\.(lex|tab)\.|/gl_canvas\.h$|/Ball[A-Za-z]*\.|/volInt\.' |
  xargs "${CLANG_FORMAT:-clang-format}" --style=file "$@"
