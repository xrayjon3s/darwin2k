#!/usr/bin/env python3
"""Plots groups of values as points, with their average and standard deviation.

usage: scatterplot.py [-m] <data file> [<basename>]

Each line of the data file is a group of numbers; # starts a comment. This is
what "optstats.py final" writes. The results are <basename> with the points,
and <basename>.params for Grace:

  xmgrace <basename> -param <basename>.params
"""

import argparse
import math
import re
import statistics
import sys


def read_groups(name):
    groups = []
    with open(name, encoding='utf-8') as file:
        for line in file:
            fields = re.split(r'[,\s]+', line.split('#')[0].strip())
            if fields != ['']:
                groups.append(sorted(float(x) for x in fields))
    return groups


def line_parameters(x0, y0, x1, y1, width=1):
    return ('with line\nline on\nline loctype world\nline g0\n'
            'line linestyle 1\nline linewidth %d\nline color 1\n'
            'line %g, %g, %g, %g\nline def\n' % (width, x0, y0, x1, y1))


def set_parameters(i):
    settings = ['on', 'type xy', 'symbol 2', 'symbol size 0.50000',
                'symbol fill 1', 'symbol color 1', 'symbol linestyle 1',
                'symbol center true', 'symbol char 0', 'skip 0', 'linestyle 0',
                'fill 0', 'fill with color', 'fill color 1', 'fill pattern 0']
    return ''.join('s%d %s\n' % (i, setting) for setting in settings)


def main(argv):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('-m', '--median', action='store_true',
                        help='show the median, too')
    parser.add_argument('data')
    parser.add_argument('basename', nargs='?', default='graph')
    args = parser.parse_args(argv)

    groups = read_groups(args.data)
    if not groups:
        sys.exit('scatterplot.py: %s has no values' % args.data)
    parameters = []
    right = 0
    for i, values in enumerate(groups):
        average = statistics.fmean(values)
        deviation = statistics.pstdev(values)
        median = statistics.median(values)
        print('%d: average %g, standard deviation %g, median %g' %
              (i, average, deviation, median))
        right = max(right, values[-1], average + deviation)
        parameters.append(line_parameters(average - deviation, i,
                                          average + deviation, i))
        parameters.append(line_parameters(average, i - 0.2, average, i + 0.2))
        if args.median:
            parameters.append(line_parameters(median, i - 0.15, median,
                                              i + 0.15, width=2))
        parameters.append(set_parameters(i))
    right = (math.floor(right / 5) + 1) * 5
    parameters.append(
        'with g0\ng0 on\nworld 0, -1, %d, %d\n'
        'xaxis  tick on\nxaxis  ticklabel prec 0\n'
        'yaxis  tick on\nyaxis  tick major 1\nyaxis  tick minor 1\n'
        'yaxis  ticklabel off\n' % (right, len(groups)))

    with open(args.basename, 'w', encoding='utf-8') as file:
        file.write('&\n'.join(''.join('%g %d\n' % (value, i)
                                      for value in values)
                              for i, values in enumerate(groups)))
    with open(args.basename + '.params', 'w', encoding='utf-8') as file:
        file.write(''.join(parameters))


if __name__ == '__main__':
    main(sys.argv[1:])
