#!/usr/bin/env python3
"""Tests of python/darwin2k.py and the program d2k."""

import json
import os
import re
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..')
sys.path.insert(0, os.path.join(ROOT, 'python'))

import darwin2k  # noqa: E402

DEMO = os.path.join(ROOT, 'src', 'd2k', 'test', 'demo')
ARM = ('p/ss/pm.hjson', 'p/ss/ssEval.hjson')


def serve(text):
    """Runs several requests in one process, from a file."""
    with tempfile.TemporaryFile('w+', encoding='utf-8') as file:
        file.write(text)
        file.seek(0)
        output = subprocess.run([os.environ['D2K_PROGRAM'], 'serve'],
                                stdin=file, stdout=subprocess.PIPE,
                                encoding='utf-8', check=True).stdout
    return [json.loads(line) for line in output.splitlines()]


class Darwin2KTest(unittest.TestCase):
    def setUp(self):
        self.d2k = darwin2k.Darwin2K(directory=DEMO, time_limit_s=100)

    def test_types(self):
        types = self.d2k.types()
        self.assertIn('massMetric', types['metric'])
        self.assertIn('hollowTube', types['module'])

    def test_modules(self):
        modules = self.d2k.modules()
        self.assertEqual([m['class'] for m in modules],
                         self.d2k.types()['module'])
        joint, = self.d2k.modules('rightAngleJoint')
        self.assertEqual(joint['type'], 'joint')
        self.assertEqual(joint['params'][0]['componentClass'],
                         'rotaryActuator')
        self.assertEqual(joint['params'][5]['name'], 'length_m')
        self.assertEqual(len(joint['connectors']), 2)
        with self.assertRaisesRegex(darwin2k.Error, 'unknown module class'):
            self.d2k.modules('nonsense')

    def test_plugins(self):
        gripper, = self.d2k.modules('walkerGripper', params='walker.hjson')
        self.assertEqual(gripper['type'], 'tool')
        robot = self.d2k.check('walker2.cfg.hjson', params='walker.hjson')
        self.assertIn('walkerGripper', robot['modules'])

    def test_components(self):
        result = self.d2k.components('rover.hjson')
        contexts = {c['name']: c['choices'] for c in result['contexts']}
        names = {c['name'] for c in result['components']}
        self.assertTrue(contexts['twoStage'])
        for choices in contexts['twoStage']:
            self.assertLessEqual(set(choices), names)

    def test_check(self):
        robot = self.d2k.check('rocker2.cfg.hjson', params='rover.hjson')
        self.assertAlmostEqual(robot['mass_kg'], 25.0874, 3)
        answer = self.d2k.request('check', configuration='rocker2.cfg.hjson',
                                  params='rover.hjson')
        self.assertNotIn('messages', answer)
        self.assertEqual(robot['degreesOfFreedom'],
                         6 + len(robot['joints']))
        self.assertEqual(len(robot['endPoints']), 4)
        for low, center, high in zip(robot['boundingBox']['min_m'],
                                     robot['centerOfMass_m'],
                                     robot['boundingBox']['max_m']):
            self.assertLess(low, center)
            self.assertLess(center, high)

    def test_errors(self):
        with self.assertRaises(darwin2k.Error) as caught:
            self.d2k.check('rocker2.cfg.hjson')
        self.assertIn('component database is required',
                      caught.exception.messages[0]['text'])
        with self.assertRaisesRegex(darwin2k.Error, 'bogus'):
            self.d2k.check('rocker2.cfg.hjson', params='rover.hjson',
                           bogus=1)
        with self.assertRaisesRegex(darwin2k.Error, r'modules\[0\].class'):
            self.d2k.check({'modules': [{'class': 'nonsense'}]})
        with self.assertRaisesRegex(darwin2k.Error, 'unknown command'):
            self.d2k.request('nonsense')
        with self.assertRaisesRegex(darwin2k.Error, 'time_s: must not be'):
            self.d2k.simulate('rover.hjson', ['rocker2.cfg.hjson'],
                              time_s=-1)
        with self.assertRaisesRegex(darwin2k.Error, 'timeLimit_s'):
            self.d2k.request('types', timeLimit_s='long')

    def test_simulate(self):
        result = self.d2k.simulate('rover.hjson', ['rocker2.cfg.hjson'],
                                   time_s=0.25, interval_s=0.1, links=True)
        self.assertEqual(result['stopped'], 'time')
        self.assertAlmostEqual(result['time_s'], 0.25)
        times = [s['time_s'] for s in result['samples']]
        self.assertEqual(times[0], 0)
        self.assertEqual(times[-1], result['time_s'])
        self.assertEqual(len(times), 4)
        first, last = (result['samples'][i]['robots'][0] for i in (0, -1))
        # It falls to the ground.
        self.assertLess(last['centerOfMass_m'][2], first['centerOfMass_m'][2])
        description = result['robots'][0]
        self.assertEqual(len(first['jointPositions']),
                         len(description['joints']))
        self.assertEqual(len(first['links']), description['links'])

    def test_time_limit(self):
        self.d2k.time_limit_s = 1
        with self.assertRaisesRegex(darwin2k.Error, 'time limit'):
            self.d2k.simulate('terrain.hjson', ['hex4.cfg.hjson'], time_s=1e4)

    def test_evaluate(self):
        result = self.d2k.evaluate(*ARM, 'p/ss/manip.cfg.hjson', interval_s=1)
        self.assertEqual(result.metrics['pathCompletionMetric'], 1)
        self.assertAlmostEqual(result.metrics['massMetric'], 36.0407, 3)
        self.assertEqual(result['metrics'][0]['better'], 'higher')
        # The evaluator starts again once it has chosen a pose.
        times = [(s['run'], s['time_s']) for s in result['samples']]
        self.assertEqual(times, sorted(times))
        self.assertGreater(len(times), 10)

        # evStandalone says the same
        output = subprocess.run(
            [os.environ['D2K_EV_STANDALONE'], ARM[0],
             'p/ss/headless-ssEval.hjson', 'p/ss/manip.cfg.hjson'],
            cwd=os.environ['D2K_DEMO_COPY'], stdout=subprocess.PIPE,
            encoding='latin-1', check=True).stdout
        for metric in result['metrics']:
            pattern = (metric['name'] + r'\n(?:  .*\n)*?  ' + metric['mode'] +
                       r': +(\S+)' if 'mode' in metric else
                       metric['name'] + r': val = (\S+)')
            match = re.search(pattern, output)
            self.assertTrue(match, metric['name'])
            self.assertAlmostEqual(float(match[1]), metric['value'], 5,
                                   metric['name'])

    def test_read(self):
        robot = self.d2k.read('p/ss/manip.cfg.hjson', params=ARM[1])
        before = self.d2k.evaluate(*ARM, robot)
        self.assertEqual(
            before, self.d2k.evaluate(*ARM, 'p/ss/manip.cfg.hjson'))
        thickness = robot['modules'][1]['params']['wall-thick_m']
        self.assertEqual(thickness['ival'], 3)
        thickness['ival'] = 7
        after = self.d2k.evaluate(*ARM, robot)
        self.assertGreater(after.metrics['massMetric'],
                           before.metrics['massMetric'])

    def test_evaluate_all(self):
        good = 'p/ss/manip.cfg.hjson'
        results = self.d2k.evaluate_all(*ARM, [good, 'nothing.hjson', good],
                                        jobs=2)
        self.assertEqual(results[0], results[2])
        self.assertIsInstance(results[1], darwin2k.Error)

    def test_serve(self):
        answers = serve('{"command": "types", "requestId": "a"}\n'
                        '\n'
                        'nonsense\n'
                        '[]\n'
                        '{"command": "modules", "class": "hollowTube",'
                        ' "requestId": 2}\n')
        self.assertEqual([a['ok'] for a in answers],
                         [True, False, False, True])
        self.assertEqual(answers[0]['requestId'], 'a')
        self.assertEqual(answers[3]['requestId'], 2)


if __name__ == '__main__':
    unittest.main()
