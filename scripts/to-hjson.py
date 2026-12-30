#!/usr/bin/env python3
"""Converts old input files of Darwin2K to Hjson (see docs/hjson-input.md).

  scripts/to-hjson.py [--db componentDB] [--root dir] [--out dir] file...

rover.p becomes rover.hjson, rocker2.l becomes rocker2.cfg.hjson, and
componentDB (or any other file) becomes componentDB.hjson. Old files are kept.
"""

import argparse
import os
import sys

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, 'hjson'))

import lfile  # noqa: E402
import pfile  # noqa: E402
import writer  # noqa: E402


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument('files', nargs='+')
    parser.add_argument('--db', help='old component database; configurations '
                        'then have the names\nof components, not their indices')
    parser.add_argument('--root', default='.', help='directory that file names '
                        'in parameter files are relative\nto (default: the '
                        'current one)')
    parser.add_argument('--out', help='directory for the new files (default: '
                        'next to the old ones)')
    parser.add_argument('--modules', action='append', default=[],
                        help='JSON file with the parameters of more modules, '
                        'like\nscripts/hjson/modules.json')
    parser.add_argument('--force', action='store_true',
                        help='overwrite existing files')
    args = parser.parse_args()

    warnings = []
    modules = lfile.load_modules(
        [os.path.join(HERE, 'hjson', 'modules.json')] + args.modules)
    database = None
    if args.db:
        with open(args.db, errors='replace') as f:
            database = lfile.Database(f.read(), args.db)
    failed = 0
    for filename in args.files:
        try:
            with open(filename, errors='replace') as f:
                text = f.read()
            if filename.endswith('.p'):
                result = pfile.PFileConverter(
                    filename, args.root, warnings.append).convert(text)
            elif filename.endswith('.l'):
                result = lfile.LFileConverter(
                    filename, modules, database, warnings.append).convert(text)
            else:
                result = lfile.convert_database(text, filename)
            new = pfile.new_filename(filename)
            if args.out:
                new = os.path.join(args.out, os.path.basename(new))
            if os.path.exists(new) and not args.force:
                raise pfile.ConversionError('%s exists already' % new)
            with open(new, 'w') as f:
                f.write(writer.write(result))
        except (pfile.ConversionError, OSError, ValueError) as error:
            print('error: %s' % error, file=sys.stderr)
            failed += 1
    for warning in warnings:
        print('warning: %s' % warning, file=sys.stderr)
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
