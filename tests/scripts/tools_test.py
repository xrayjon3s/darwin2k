#!/usr/bin/env python3
"""Tests of optstats.py, scatterplot.py, geometry.py, numtools.py, and
runbatch.py in scripts/."""

import contextlib
import gzip
import io
import math
import os
import sys
import tempfile
import unittest

ROOT = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..')
sys.path.insert(0, os.path.join(ROOT, 'scripts'))

import geometry  # noqa: E402
import numtools  # noqa: E402
import optstats  # noqa: E402
import runbatch  # noqa: E402
import scatterplot  # noqa: E402


class ScriptTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.directory = directory.name

    def path(self, name):
        return os.path.join(self.directory, name)

    def write(self, name, text):
        path = self.path(name)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, 'w', encoding='utf-8') as file:
            file.write(text)
        return path

    def output(self, function, *args):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            result = function([str(arg) for arg in args])
        self.result = result
        return out.getvalue()


class OptimizerStatisticsTest(ScriptTest):
    def run_with(self, name, values):
        self.write(name + '/optimalStats', '1\n' + ''.join(
            'best0 %d %g\navg0 %d %g\n' % (count, value, count, 2 * value)
            for count, value in values))
        return self.path(name)

    def stats(self, *args):
        return self.output(optstats.main, *args)

    def test_history(self):
        run = self.run_with('a', [(10, 4), (20, 3)])
        self.assertEqual(self.stats('history', 0, run), '10 4\n20 3\n')
        self.assertEqual(
            self.stats('history', 0, run, '--average', '--min', 15,
                       '--offset', 100), '120 6\n')

    def test_reads_compressed_files(self):
        os.mkdir(self.path('a'))
        with gzip.open(self.path('a/optimalStats.gz'), 'wt') as file:
            file.write('1\nbest0 10 4\n')
        self.assertEqual(self.stats('history', 0, self.path('a')), '10 4\n')

    def test_missing_file(self):
        with self.assertRaisesRegex(SystemExit, 'no file'):
            self.stats('history', 0, self.path('none'))

    def test_average(self):
        a = self.run_with('a', [(10, 4), (20, 3), (110, 2)])
        b = self.run_with('b', [(30, 8), (120, 4)])
        self.assertEqual(
            self.stats('average', 0, a + ',' + b, b, '--interval', 100),
            '0 6\n100 3\n&\n0 8\n100 4\n')

    def test_subtract_baseline(self):
        name = self.write('sets', '0 1\n1 2\n&\n0 5\n1 5\n2 5\n')
        self.assertEqual(self.stats('subtract-baseline', name),
                         '0 0\n1 0\n&\n0 4\n1 3\n')

    def test_time_to_best(self):
        run = self.run_with('a', [(1, 2), (2, 1.2), (3, 1.04), (4, 1)])
        self.assertEqual(self.stats('time-to-best', 0, run).splitlines()[1],
                         '4 3 3 2 2 # ' + run)

    def test_final(self):
        a = self.run_with('a', [(1, 2), (2, 1)])
        b = self.run_with('b', [(1, 3)])
        self.assertEqual(self.stats('final', 0, a + ',' + b),
                         '1 3 # %s,%s\n' % (a, b))

    # as in writeStats() of pmmain.cxx
    LOG = ('10\n  totalCfgs      5\n  optimalCfgs    1\n  feasibleCfgs   0\n'
           '  10 [0] 0.500000 massMetric      best = 96.216\n'
           'first feasible cfg for group 0: [17]\n'
           '20\n  totalCfgs      9\n  optimalCfgs    2\n  feasibleCfgs   3\n'
           '  20 [0] 0.750000 massMetric      best = 96.216\n'
           'Moving to next requirement group.  Current = 1\n'
           '30\n  totalCfgs      7\n  optimalCfgs    2\n  feasibleCfgs   0\n')

    def test_log(self):
        self.write('a/pm.log', self.LOG)
        run = self.path('a')
        self.assertEqual(self.stats('population', run),
                         '10 5\n20 9\n30 7\n&\n10 0\n20 3\n30 0\n&\n'
                         '10 1\n20 2\n30 2\n')
        self.assertEqual(self.stats('population', '--max', run), '9\n')
        self.assertEqual(self.stats('fitness', run), '10 0.5\n20 0.75\n')
        self.assertEqual(self.stats('first-feasible', run), run + ': 20 10\n')
        self.assertEqual(self.stats('first-feasible', '--exact', run),
                         run + ': 17\n')

    def test_scatter(self):
        name = self.write('scat1', '0 44 3 0.5 7 \n1 45 2 0.6 9 \n&\n'
                                   '2 46 1 0.1 8 \n')
        self.assertEqual(self.stats('scatter', name, 0, 1),
                         '2 0.6 45\n3 0.5 44\n')
        self.assertEqual(self.stats('scatter', name, 0, 1, '--all'),
                         '1 0.1 46\n&\n3 0.5 44\n2 0.6 45\n')
        self.assertEqual(
            self.stats('scatter', name, 0, 1, '--clip', 2, 7, 9),
            '3 0.5 44\n')

    def test_topologies(self):
        # stands for countTopo, and prints the population
        program = self.write('program', '#!/bin/sh\ncat "$2"\n')
        os.chmod(program, 0o755)
        line = '* topology %d: %d configurations, 3 modules, 2 DOFs\n'
        first = self.write('pop10', line % (0, 5) + line % (1, 2))
        second = self.write('pop20', line % (0, 6))
        self.assertEqual(
            self.stats('topologies', '--count-topo', program, 'p', first,
                       second), '10 5\n20 6\n&\n10 2\n20 0\n')


class ScatterPlotTest(ScriptTest):
    def test_plot(self):
        data = self.write('data', '3, 1  2 # a\n\n# none\n6\n')
        out = self.output(scatterplot.main, '-m', data, self.path('graph'))
        self.assertIn('0: average 2, standard deviation 0.816497, median 2\n',
                      out)
        with open(self.path('graph')) as file:
            self.assertEqual(file.read(), '1 0\n2 0\n3 0\n&\n6 1\n')
        with open(self.path('graph.params')) as file:
            parameters = file.read()
        self.assertIn('line 2, -0.2, 2, 0.2\n', parameters)
        self.assertIn('world 0, -1, 10, 2\n', parameters)
        self.assertEqual(parameters.count('line def\n'), 6)


class GeometryTest(ScriptTest):
    def volume(self, points, faces):
        """Positive for closed surfaces if all faces are oriented outward."""
        total = 0
        for face in faces:
            a = points[face[0]]
            for i, j in zip(face[1:], face[2:]):
                b, c = points[i], points[j]
                total += (a[0] * (b[1] * c[2] - b[2] * c[1]) +
                          a[1] * (b[2] * c[0] - b[0] * c[2]) +
                          a[2] * (b[0] * c[1] - b[1] * c[0])) / 6
        return total

    def assert_closed(self, faces):
        edges = [edge for face in faces for edge in zip(face, face[1:] +
                                                        face[:1])]
        self.assertEqual(sorted(edges), sorted((b, a) for a, b in edges))

    def test_box(self):
        points, faces = geometry.box([1, 2, 3], [4, 5, 6])
        self.assert_closed(faces)
        self.assertAlmostEqual(self.volume(points, faces), 6)
        self.assertEqual(min(points), (3.5, 4, 4.5))

    def test_cylinder(self):
        points, faces = geometry.cylinder(2, 3, [1, 1, 1])
        self.assert_closed(faces)
        # a prism with 12 sides
        self.assertAlmostEqual(self.volume(points, faces),
                               3 * 6 * 4 * math.sin(math.pi / 6))
        self.assertEqual({z for _, _, z in points}, {1, 4})

    def test_formats(self):
        mpoly = self.output(geometry.main, '--as', 'mpoly', '--density', 5,
                            '--color', 1, 0, 0, 'wheel', 1)
        self.assertTrue(mpoly.startswith('5\n1 0 0\n12\n\n1 0 0\n'), mpoly)
        self.assertEqual(
            self.output(geometry.main, '--friction', 0.3, 0.2, '--density', 5,
                        '--color', 1, 0, 0, 'wheel', 1),
            '1\npolyhedron\n0.3 0.2\n' + mpoly)

    def test_map(self):
        name = self.write('map', '3 2 # points\n1 2\n10 20\n90\n0.5 0.4\n'
                                 '1 1 0\n\n1 2 3\n4 5 6\n')
        lines = self.output(geometry.main, 'map', name).splitlines()
        self.assertEqual(lines[:6], ['1', 'polyhedron', '0.5 0.4', '1',
                                     '1 1 0', '6'])
        # turned by 90 degrees
        self.assertEqual(lines[7:13], ['10 20 1', '10 21 2', '10 22 3',
                                       '8 20 4', '8 21 5', '8 22 6'])
        self.assertEqual(lines[14:18], ['4', '', '3', '0 1 3'])

    def test_map_with_missing_points(self):
        name = self.write('map', '3 2 1 1 0 0 0 1 1 1 1 1  1 2 3 4 5')
        with self.assertRaisesRegex(SystemExit, '6 points expected'):
            self.output(geometry.main, 'map', name)

    def test_random_map(self):
        args = ['random-map', 5, 4, '--max', 2, '--seed', 1]
        out = self.output(geometry.main, *args)
        self.assertEqual(out, self.output(geometry.main, *args))
        heights = [float(line.split()[2]) for line in out.splitlines()[7:27]]
        self.assertTrue(all(0 <= z <= 2 for z in heights))
        self.assertGreater(max(heights) - min(heights), 0.5)

    def test_subsample(self):
        polyhedron = 'polyhedron\n1 1\n1\n0 0 1\n3\n0 0 0\n1 0 0\n0 1 0\n1\n3\n'
        polyhedron += '0 1 2\n'
        name = self.write('map', '2\n' + polyhedron + 'elevationMap\n0.8 0.6\n'
                          '3 2\n0.5 0.5\n0 1\n1 2 3\n4 5 6\n')
        self.assertEqual(
            self.output(geometry.main, 'subsample', name, 2),
            '2\n' + polyhedron + 'elevationMap\n0.8 0.6\n2 1\n1 1\n0 1\n1 3\n')
        name = self.write('short', '1\nelevationMap\n0.8 0.6\n3 2\n')
        with self.assertRaisesRegex(SystemExit, 'ends too early'):
            self.output(geometry.main, 'subsample', name, 2)


class NumberToolsTest(ScriptTest):
    def test_average(self):
        self.assertEqual(numtools.average(['// 1 2', '1, 2 4.5', '']),
                         ['// 1 2', '2.5', ''])

    def test_extract(self):
        self.assertEqual(numtools.extract(['x: 1 2', 'xy: 3', 'x 4', 'a x: 5'],
                                          'x'), ['1 2', '4'])

    def test_path_length(self):
        self.assertEqual(numtools.path_length(['0 0 0', '3 4 0', '3 4 2']), 7)

    def test_quaternions(self):
        self.assertEqual(
            numtools.multiply_quaternions((1, 2, 3, 4), (5, 6, 7, 8)),
            (-60, 12, 30, 24))

    def test_student(self):
        # from a table, for 9 degrees of freedom
        for t, probability in ((0.261, 0.6), (1.383, 0.9), (2.262, 0.975),
                               (3.25, 0.995)):
            self.assertAlmostEqual(numtools.student_cdf(t, 9), probability, 3)
        self.assertAlmostEqual(numtools.student_cdf(1, 1), 0.75, 6)
        self.assertAlmostEqual(numtools.confidence(5, 4, 3 / 2.262, 10), 0.975,
                               3)

    def test_count_lines(self):
        text = ('// a\nint x;  // b\n\n/* c\n d */ int y;\n'
                'char *s = "/* no // comment";\n')
        self.assertEqual(numtools.count_lines(text), (6, 4, 3))


class BatchTest(ScriptTest):
    # Stand for pm and evaluator. pm waits until the evaluators have started.
    PM = ('#!/bin/sh\n[ -f "$1" ] || exit 3\n'
          'until [ -e started ]; do sleep 0.05; done\nrm started\n'
          'echo log > "$2/pm.log"; echo result > "$2/final"\n')

    def setUp(self):
        super().setUp()
        self.addCleanup(os.chdir, os.getcwd())
        os.chdir(self.directory)
        self.write('parameters', '')
        self.program('pm', self.PM)
        self.program('evaluator', '#!/bin/sh\ntouch started\nexec sleep 20\n')

    def program(self, name, text):
        os.chmod(self.write('bin/' + name, text), 0o755)

    def batch(self, text, *args):
        self.write('batch', text)
        return self.output(runbatch.main, '--bin', self.path('bin'), '-e', 1,
                           *args, 'batch')

    def test_runs(self):
        out = self.batch('# two\nparameters a\n\nparameters b/c # last\n',
                         '--compress')
        self.assertIn('2 runs, 0 failed', out)
        self.assertEqual(self.result, 0)
        self.assertEqual(sorted(os.listdir('b/c')),
                         ['evaluator0.out', 'final', 'pm.log.gz', 'pm.out'])

    def test_failure_does_not_stop_the_others(self):
        out = self.batch('none a\nparameters b\nparameters b\n')
        self.assertIn('a: FAILED: pm returned 3', out)
        self.assertIn('b: done', out)
        self.assertIn('b: FAILED: the directory is not empty', out)
        self.assertEqual(self.result, 1)

    def test_timeout(self):
        self.program('pm', '#!/bin/sh\nexec sleep 20\n')
        self.assertIn('nothing happened for 1 seconds',
                      self.batch('parameters a\n', '--timeout', 1))

    def test_remote_command(self):
        os.environ['D2K_PM_HOST'] = 'my host'
        self.addCleanup(os.environ.pop, 'D2K_PM_HOST')
        command = runbatch.remote_command('other', 'evaluator')
        self.assertEqual(command[-2], 'other')
        self.assertRegex(command[-1],
                         r"^cd \S+ && .*D2K_PM_HOST='my host'.* evaluator$")


if __name__ == '__main__':
    unittest.main()
