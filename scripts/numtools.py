#!/usr/bin/env python3
"""Small calculations with text files and numbers.

usage: numtools.py <command> [...]; numtools.py <command> -h shows more.
"""

import argparse
import math
import os
import re
import sys


def average(lines):
    """Replaces the numbers in each line by their average. Lines that start
    with // stay."""
    out = []
    for line in lines:
        fields = [x for x in re.split(r'[,\s]+', line.strip()) if x]
        if line.startswith('//') or not fields:
            out.append(line)
        else:
            out.append('%.1f' % (sum(map(float, fields)) / len(fields)))
    return out


def extract(lines, name):
    """What follows <name> or <name>: in the lines that start with that."""
    pattern = re.compile(re.escape(name) + r'(?::|\b)')
    return [line[match.end():].strip() for line in lines
            for match in [pattern.match(line)] if match]


def path_length(lines):
    points = [[float(x) for x in line.split()[:3]] for line in lines
              if line.strip()]
    return sum(math.dist(p, q) for p, q in zip(points, points[1:]))


def multiply_quaternions(p, q):
    """The product of quaternions with the real part first."""
    a, b, c, d = p
    e, f, g, h = q
    return (a * e - b * f - c * g - d * h, a * f + b * e + c * h - d * g,
            a * g - b * h + c * e + d * f, a * h + b * g - c * f + d * e)


def student_cdf(t, freedom):
    """P(T <= t) for Student's distribution, t >= 0, with Simpson's rule."""
    # t = sqrt(freedom) * tan(x) makes the interval finite
    end = math.atan(t / math.sqrt(freedom))
    n = 1000
    total = 0
    for i in range(n + 1):
        weight = 1 if i in (0, n) else 4 if i % 2 else 2
        total += weight * math.cos(end * i / n) ** (freedom - 1)
    scale = math.exp(math.lgamma((freedom + 1) / 2) - math.lgamma(freedom / 2)
                     ) / math.sqrt(math.pi)
    return 0.5 + scale * total * end / n / 3


def confidence(mean0, mean, deviation, count):
    """Confidence that the mean of a distribution really differs from mean0 in
    the direction in which that of the samples does. 'deviation' is the
    standard deviation of the samples (divided by count, not count - 1)."""
    if deviation == 0:
        return 0.5 if mean == mean0 else 1.0
    t = abs(mean - mean0) * math.sqrt(count - 1) / deviation
    return student_cdf(t, count - 1)


def count_lines(text):
    """The numbers of lines, of those with comments, and with C++ code."""
    # strings first, so that a // in them doesn't start a comment
    token = re.compile(r'"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'|'
                       r'//[^\n]*|/\*.*?(?:\*/|\Z)|\n|\S', re.DOTALL)
    comments, code = set(), set()
    line = 0
    for match in token.finditer(text):
        found = match.group()
        if found == '\n':
            line += 1
        elif found.startswith(('//', '/*')):
            newlines = found.count('\n')
            comments.update(range(line, line + newlines + 1))
            line += newlines
        else:
            code.add(line)
            line += found.count('\n')
    return len(text.splitlines()), len(comments), len(code)


def comment_ratio(directory):
    totals = [0, 0, 0]
    for path, directories, names in os.walk(directory):
        directories[:] = [d for d in directories
                          if d != 'build' and not d.startswith('.')]
        for name in names:
            if re.search(r'\.[ch](pp|xx)?$', name, re.IGNORECASE):
                with open(os.path.join(path, name), encoding='latin-1') as file:
                    counts = count_lines(file.read())
                totals = [a + b for a, b in zip(totals, counts)]
    return totals


def main(argv):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest='command', metavar='command')
    commands.required = True

    def add(name, text):
        return commands.add_parser(name, help=text, description=text)

    file_type = argparse.FileType('r', encoding='utf-8')
    c = add('average', 'replace the numbers in each line by their average')
    c.add_argument('file', type=file_type, nargs='?', default=sys.stdin)
    c = add('extract', 'write the values of variables, from lines like "x: 1 '
            '2" of a log, to files with their names')
    c.add_argument('file', type=file_type)
    c.add_argument('names', nargs='+')
    c.add_argument('--suffix', default='', help='for the names of the files')
    c = add('path-length', 'length of a path with one point in each line')
    c.add_argument('file', type=file_type)
    c = add('quaternion', 'product of two quaternions, real parts first')
    c.add_argument('numbers', type=float, nargs=8)
    c = add('ttest', "Student's t-test: how certain samples show a difference")
    c.add_argument('mean0', type=float, help='mean to compare with')
    c.add_argument('mean', type=float, help='mean of the samples')
    c.add_argument('deviation', type=float,
                   help='standard deviation of the samples')
    c.add_argument('--count', type=int, default=10, help='of samples (10)')
    c = add('comments', 'ratio of comments to code in C and C++ files')
    c.add_argument('directory', nargs='?', default='.')
    args = parser.parse_args(argv)

    if args.command == 'average':
        print(*average(args.file.read().splitlines()), sep='\n')
    elif args.command == 'extract':
        lines = args.file.read().splitlines()
        for name in args.names:
            values = extract(lines, name)
            with open(name + args.suffix, 'w', encoding='utf-8') as out:
                out.writelines(value + '\n' for value in values)
            print('%s: %d lines' % (name + args.suffix, len(values)))
    elif args.command == 'path-length':
        print('%g' % path_length(args.file))
    elif args.command == 'quaternion':
        print(*('%g' % x for x in multiply_quaternions(args.numbers[:4],
                                                       args.numbers[4:])))
    elif args.command == 'ttest':
        if args.count < 2:
            parser.error('the test needs at least 2 samples')
        print('%.4f' % confidence(args.mean0, args.mean, args.deviation,
                                  args.count))
    else:
        total, comments, code = comment_ratio(args.directory)
        print('%d lines, %d with comments, %d with code' %
              (total, comments, code))
        if code:
            print('ratio of comments to code: %.3f' % (comments / code))


if __name__ == '__main__':
    main(sys.argv[1:])
