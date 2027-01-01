#!/usr/bin/env python3
"""Statistics about runs of the optimizer, from the files it writes.

usage: optstats.py <command> [options]; optstats.py <command> -h shows them.

Commands that take directories expect one for each run, as pm writes it, with
optimalStats, pm.log, and scatter files in it. Files compressed with gzip (or,
if gzip is installed, compress) work, too.

Most results are for plotting programs like Grace: lines with x and y, and an
& between the sets.
"""

import argparse
import collections
import gzip
import os
import re
import statistics
import subprocess
import sys


def read_lines(name):
    """Returns the lines of a file, or of its compressed version."""
    if os.path.exists(name):
        with open(name, encoding='utf-8', errors='replace') as file:
            return file.read().splitlines()
    if os.path.exists(name + '.gz'):
        with gzip.open(name + '.gz', 'rt', errors='replace') as file:
            return file.read().splitlines()
    if os.path.exists(name + '.Z'):
        result = subprocess.run(['gzip', '-dc', name + '.Z'], check=True,
                                stdout=subprocess.PIPE)
        return result.stdout.decode(errors='replace').splitlines()
    raise FileNotFoundError('no file %s, or %s.gz or .Z' % (name, name))


def read_optimal_stats(directory, metric, kind='best'):
    """Returns the values of a metric as a list of (configuration, value).

    pm writes "best<metric> <configuration> <value>", and avg accordingly.
    """
    samples = []
    for line in read_lines(os.path.join(directory, 'optimalStats')):
        fields = line.split()
        if len(fields) == 3 and fields[0] == '%s%d' % (kind, metric):
            samples.append((int(fields[1]), float(fields[2])))
    return samples


def write_sets(sets, out):
    for i, points in enumerate(sets):
        if i > 0:
            print('&', file=out)
        for point in points:
            print(*('%g' % x if isinstance(x, float) else x for x in point),
                  file=out)


# The commands. Each gets the parsed arguments and the output file.


def history(args, out):
    samples = read_optimal_stats(args.directory, args.metric,
                                 'avg' if args.average else 'best')
    write_sets([[(count + args.offset, value) for count, value in samples
                 if count >= args.min]], out)


def average_history(directories, metric, interval):
    """Averages the best values of several runs, every 'interval' configurations.
    """
    values = collections.defaultdict(list)
    for directory in directories:
        limit = 0
        for count, value in read_optimal_stats(directory, metric):
            if count >= limit:
                start = count // interval * interval
                values[start].append(value)
                limit = start + interval
    return [(start, statistics.fmean(values[start]))
            for start in sorted(values)]


def average(args, out):
    write_sets([average_history(group.split(','), args.metric, args.interval)
                for group in args.groups], out)


def subtract_baseline(args, out):
    sets = [[]]
    for line in read_lines(args.file):
        if line.startswith('&'):
            sets.append([])
        elif line.strip():
            x, y = line.split()[:2]
            sets[-1].append((x, float(y)))
    baseline = dict(sets[0])
    write_sets([[(x, y - baseline[x]) for x, y in points if x in baseline]
                for points in sets], out)


def time_to_best(samples, tolerance):
    """The first configuration from which on the best value stays within the
    tolerance (a fraction) of the final one; smaller values are better."""
    limit = samples[-1][1] * (1 + tolerance)
    result = samples[-1][0]
    for count, value in reversed(samples):
        if value > limit:
            break
        result = count
    return result


def times_to_best(args, out):
    percentages = [0, 5, 10, 25, 50]
    print('#', *('%d%%' % p for p in percentages), file=out)
    for directory in args.directories:
        samples = read_optimal_stats(directory, args.metric)
        if not samples:
            print('# %s: no values' % directory, file=out)
            continue
        print(*(time_to_best(samples, p / 100) for p in percentages),
              '#', directory, file=out)


def final(args, out):
    for group in args.groups:
        values = []
        for directory in group.split(','):
            samples = read_optimal_stats(directory, args.metric)
            if samples:
                values.append(samples[-1][1])
            else:
                print('warning: %s has no values of metric %d' %
                      (directory, args.metric), file=sys.stderr)
        print(*('%g' % value for value in values), '#', group, file=out)


def population(args, out):
    names = ['totalCfgs', 'feasibleCfgs', 'optimalCfgs']
    sets = {name: [] for name in names}
    count = None
    for line in read_lines(os.path.join(args.directory, 'pm.log')):
        if re.fullmatch(r'\d+', line):
            count = int(line)
            continue
        fields = line.split()
        if count is not None and len(fields) == 2 and fields[0] in sets:
            if count >= args.min:
                sets[fields[0]].append((count, int(fields[1])))
    if args.max:
        print(max((size for _, size in sets['totalCfgs']), default=0),
              file=out)
    else:
        write_sets([sets[name] for name in names], out)


def first_feasible_configurations(lines):
    """For each requirement group, the number of configurations until the first
    feasible one, and then the number in the last group."""
    count = start = feasible = 0
    result = []
    for line in lines:
        if re.fullmatch(r'\d+', line):
            count = int(line)
        elif line.startswith('Moving to next requirement group'):
            start = count
        else:
            match = re.match(r'\s*feasibleCfgs\s+(\d+)', line)
            if match:
                if int(match.group(1)) > 0 and feasible == 0:
                    result.append(count - start)
                feasible = int(match.group(1))
    return result + [count - start]


def first_feasible(args, out):
    for directory in args.directories:
        lines = read_lines(os.path.join(directory, 'pm.log'))
        if args.exact:
            matches = (re.match(r'first feasible cfg.*\[(\d+)\]', line)
                       for line in lines)
            result = [match.group(1) for match in matches if match]
        else:
            result = first_feasible_configurations(lines)
        print('%s:' % directory, *result, file=out)


def fitness(args, out):
    metrics = collections.defaultdict(list)
    for line in read_lines(os.path.join(args.directory, 'pm.log')):
        match = re.match(r'  (\d+) \[(\d+)\] (\S+) +\S', line)
        if match:
            metrics[int(match.group(2))].append(
                (int(match.group(1)), float(match.group(3))))
    write_sets([metrics[i] for i in sorted(metrics)
                if args.metric is None or i == args.metric], out)


def read_scatter_file(name):
    """Returns the optimal configurations and the others as lists of
    (ID, [metrics])."""
    sets = [[]]
    for line in read_lines(name):
        if line.startswith('&'):
            sets.append([])
        elif line.strip():
            fields = line.split()  # index, ID, metrics
            sets[-1].append((int(fields[1]), [float(x) for x in fields[2:]]))
    return sets[0], [record for others in sets[1:] for record in others]


def scatter(args, out):
    optimal, others = read_scatter_file(args.file)

    def points(records):
        if args.clip:
            metric, low, high = args.clip
            records = [r for r in records if low <= r[1][int(metric)] < high]
        return [(r[1][args.x], r[1][args.y], r[0]) for r in records]

    if args.all:
        write_sets([points(others), points(optimal)], out)
    else:
        write_sets([sorted(points(optimal))], out)


def topologies(args, out):
    counts = []
    for name in args.populations:
        result = subprocess.run([args.count_topo, args.parameters, name],
                                stdout=subprocess.PIPE, check=True)
        counts.append([int(count) for count in re.findall(
            r'^\* topology \d+: (\d+) configurations', result.stdout.decode(),
            re.MULTILINE)])
    numbers = []
    for i, name in enumerate(args.populations):
        digits = re.findall(r'\d+', os.path.basename(name))
        numbers.append(int(digits[0]) if digits else i)
    write_sets([[(number, count[i] if i < len(count) else 0)
                 for number, count in zip(numbers, counts)]
                for i in range(max(map(len, counts)))], out)


def parse_arguments(argv):
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument('-o', '--output', help='file, if not standard output')
    commands = parser.add_subparsers(dest='command', metavar='command')
    commands.required = True
    groups_help = ('directories separated by commas, for runs that only '
                   'differ in\nthe random numbers')

    def add(function, name, text):
        command = commands.add_parser(
            name, help=text, description=text,
            formatter_class=argparse.RawTextHelpFormatter)
        command.set_defaults(function=function)
        return command

    def add_metric(command):
        command.add_argument('metric', type=int, help='index of the metric')

    c = add(history, 'history', 'best values of a metric over time')
    add_metric(c)
    c.add_argument('directory', nargs='?', default='.')
    c.add_argument('--average', action='store_true',
                   help='averages of the optimal set, not the best values')
    c.add_argument('--min', type=int, default=0,
                   help='ignore values before this configuration')
    c.add_argument('--offset', type=int, default=0,
                   help='add this to the numbers of the configurations')

    c = add(average, 'average', 'history, averaged over several runs')
    add_metric(c)
    c.add_argument('groups', nargs='+', help=groups_help)
    c.add_argument('--interval', type=int, default=200,
                   help='number of configurations between values (200)')

    c = add(subtract_baseline, 'subtract-baseline',
            'difference between the sets of a file and the first one')
    c.add_argument('file')

    c = add(times_to_best, 'time-to-best',
            'number of configurations until a metric is within 0, 5, 10, 25,\n'
            'and 50 % of its final value')
    add_metric(c)
    c.add_argument('directories', nargs='+')

    c = add(final, 'final', 'final best values, as input of scatterplot.py')
    add_metric(c)
    c.add_argument('groups', nargs='+', help=groups_help)

    c = add(population, 'population',
            'number of configurations, of feasible, and of optimal ones')
    c.add_argument('directory', nargs='?', default='.')
    c.add_argument('--min', type=int, default=0,
                   help='ignore values before this configuration')
    c.add_argument('--max', action='store_true',
                   help='only print the largest population')

    c = add(first_feasible, 'first-feasible',
            'number of configurations until the first feasible one in each\n'
            'requirement group, and then that in the last group')
    c.add_argument('directories', nargs='+')
    c.add_argument('--exact', action='store_true',
                   help='number of the first feasible configurations, from the'
                   '\nmessages of pm; without this, from its statistics')

    c = add(fitness, 'fitness', 'average fitness, one set for each metric')
    c.add_argument('directory', nargs='?', default='.')
    c.add_argument('--metric', type=int, help='only this one')

    c = add(scatter, 'scatter',
            'one metric over another, and the ID of the configuration, from a\n'
            'scatter file (scat<number>)')
    c.add_argument('file')
    c.add_argument('x', type=int, help='index of the metric for the x axis')
    c.add_argument('y', type=int, help='index of the metric for the y axis')
    c.add_argument('--all', action='store_true',
                   help='first a set with the configurations that are not '
                   'optimal')
    c.add_argument('--clip', nargs=3, type=float,
                   metavar=('METRIC', 'MIN', 'MAX'),
                   help='only configurations with MIN <= METRIC < MAX')

    c = add(topologies, 'topologies',
            'number of configurations with the most frequent topology, the\n'
            'second, and so on, in several populations')
    c.add_argument('parameters', help='parameter file of pm')
    c.add_argument('populations', nargs='+',
                   help='files whose names contain a number')
    c.add_argument('--count-topo', default='countTopo', help='the program')
    return parser.parse_args(argv)


def main(argv):
    args = parse_arguments(argv)
    try:
        if args.output:
            with open(args.output, 'w', encoding='utf-8') as out:
                args.function(args, out)
        else:
            args.function(args, sys.stdout)
    except (OSError, subprocess.CalledProcessError) as error:
        sys.exit('optstats.py: %s' % error)


if __name__ == '__main__':
    main(sys.argv[1:])
