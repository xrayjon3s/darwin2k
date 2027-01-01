#!/usr/bin/env python3
"""Runs optimizations one after the other, each with several evaluators.

usage: runbatch.py [options] <batch file>

Each line of the batch file has a parameter file for pm, and the directory for
the results; # starts a comment. Start this in the directory from which the
parameter files are read. The programs pm and evaluator have to be in the PATH,
or in the directory given with --bin.

With --remote, evaluators run on other computers, too. They are started with
ssh, in the same directory, which has to exist there. pm has to accept
connections from them: set D2K_PM_LISTEN, and D2K_PM_HOST to the name of this
computer. See README.md.
"""

import argparse
import gzip
import os
import shlex
import shutil
import subprocess
import sys
import time

COMPRESS = ('pm.log', 'optimalStats', 'scat')


def read_batch(name):
    runs = []
    with open(name, encoding='utf-8') as file:
        for number, line in enumerate(file, 1):
            fields = line.split('#')[0].split()
            if not fields:
                continue
            if len(fields) != 2:
                sys.exit('%s:%d: expected a parameter file and a directory' %
                         (name, number))
            runs.append(fields)
    return runs


def remote_command(host, program):
    """The command that starts an evaluator on another computer."""
    names = ('D2K_PM_HOST', 'D2K_PM_PORT', 'D2K_MODULE_DIR')
    settings = ['%s=%s' % (name, shlex.quote(os.environ[name]))
                for name in names if name in os.environ]
    return ['ssh', '-o', 'BatchMode=yes', host,
            'cd %s && %s %s' % (shlex.quote(os.getcwd()), ' '.join(settings),
                                shlex.quote(program))]


def stop(processes):
    for process in processes:
        if process.poll() is None:
            process.terminate()
    for process in processes:
        try:
            process.wait(10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def wait_for_pm(pm, evaluators, log, timeout):
    """Returns None if pm finished, or what went wrong."""
    size, last_change = -1, time.monotonic()
    while True:
        try:
            status = pm.wait(1)
            return 'pm returned %d' % status if status else None
        except subprocess.TimeoutExpired:
            pass
        if all(process.poll() is not None for process in evaluators):
            # when pm is done, they stop, too
            try:
                pm.wait(10)
                continue
            except subprocess.TimeoutExpired:
                return 'all evaluators stopped'
        new_size = os.path.getsize(log) if os.path.exists(log) else -1
        if new_size != size:
            size, last_change = new_size, time.monotonic()
        elif time.monotonic() - last_change > timeout:
            return 'nothing happened for %d seconds' % timeout


def run(parameters, directory, args):
    def program(name):
        return os.path.join(args.bin, name) if args.bin else name

    processes = []
    files = []

    def start(command, output):
        files.append(open(os.path.join(directory, output), 'wb'))
        processes.append(subprocess.Popen(
            command, stdin=subprocess.DEVNULL, stdout=files[-1],
            stderr=subprocess.STDOUT))
        return processes[-1]

    try:
        pm = start([program('pm'), parameters, directory], 'pm.out')
        commands = [[program('evaluator')]] * args.evaluators
        for host in args.remote:
            commands.append(remote_command(host, program('evaluator')))
        evaluators = [start(command, 'evaluator%d.out' % i)
                      for i, command in enumerate(commands)]
        return wait_for_pm(pm, evaluators, os.path.join(directory, 'pm.log'),
                           args.timeout)
    except OSError as error:
        return str(error)
    finally:
        stop(processes)
        for file in files:
            file.close()


def compress(directory):
    for name in os.listdir(directory):
        path = os.path.join(directory, name)
        if name.startswith(COMPRESS) and not name.endswith('.gz'):
            with open(path, 'rb') as source, gzip.open(path + '.gz',
                                                       'wb') as target:
                shutil.copyfileobj(source, target)
            os.remove(path)


def main(argv):
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('batch')
    parser.add_argument('-e', '--evaluators', type=int,
                        default=os.cpu_count() or 1,
                        help='on this computer (default: one per processor)')
    parser.add_argument('--remote', action='append', default=[],
                        metavar='HOST', help='start an evaluator there; repeat '
                        'this for several')
    parser.add_argument('--bin', help='directory of the programs')
    parser.add_argument('--timeout', type=float, default=1200,
                        help='give up a run if pm writes nothing for this many '
                        'seconds (1200)')
    parser.add_argument('--compress', action='store_true',
                        help='compress the logs and statistics afterwards')
    args = parser.parse_args(argv)
    if args.evaluators + len(args.remote) < 1:
        parser.error('no evaluators')

    failures = 0
    runs = read_batch(args.batch)
    for parameters, directory in runs:
        if os.path.isdir(directory) and os.listdir(directory):
            error = 'the directory is not empty'
        else:
            print('%s: starting %s' % (directory, parameters), flush=True)
            os.makedirs(directory, exist_ok=True)
            error = run(parameters, directory, args)
            if args.compress:
                compress(directory)
        failures += error is not None
        print('%s: %s' % (directory, 'FAILED: ' + error if error else 'done'),
              flush=True)
    print('%d runs, %d failed' % (len(runs), failures))
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
