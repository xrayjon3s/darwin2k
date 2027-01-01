#!/usr/bin/env python3
"""Tests of the MCP server, python/darwin2k_mcp.py."""

import json
import os
import subprocess
import sys
import time
import unittest

ROOT = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..')
DEMO = os.path.join(ROOT, 'src', 'd2k', 'test', 'demo')
ARM = {'metrics': 'p/ss/pm.hjson', 'params': 'p/ss/ssEval.hjson'}
ENDLESS = {'params': 'terrain.hjson', 'robots': ['hex4.cfg.hjson'],
           'time_s': 1e5, 'interval_s': 0}
META = 'io.modelcontextprotocol/'


class ServerTest(unittest.TestCase):
    def setUp(self):
        self.server = subprocess.Popen(
            [sys.executable, '-B',
             os.path.join(ROOT, 'python', 'darwin2k_mcp.py'),
             '--directory', DEMO, '--time-limit', '100'],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, encoding='utf-8')
        self.next_id = 0
        self.addCleanup(self.stop)

    def stop(self):
        self.server.stdin.close()
        try:
            self.assertEqual(self.server.wait(20), 0)
        finally:
            self.server.kill()
            self.server.wait()
            self.server.stdout.close()

    def write(self, text):
        self.server.stdin.write(text + '\n')
        self.server.stdin.flush()

    def send(self, method, params=None, version='2026-07-28'):
        self.next_id += 1
        params = dict(params or {})
        if version:
            params['_meta'] = {META + 'protocolVersion': version,
                               META + 'clientCapabilities': {}}
        self.write(json.dumps({'jsonrpc': '2.0', 'id': self.next_id,
                               'method': method, 'params': params}))
        return self.next_id

    def receive(self):
        return json.loads(self.server.stdout.readline())

    def request(self, method, params=None, **options):
        request_id = self.send(method, params, **options)
        answer = self.receive()
        self.assertEqual(answer['id'], request_id)
        return answer

    def call_text(self, tool, is_error=False, **arguments):
        answer = self.request('tools/call',
                              {'name': tool, 'arguments': arguments})
        result = answer['result']
        text = result['content'][0]['text']
        self.assertEqual(result['isError'], is_error, text)
        return text

    def call(self, tool, **arguments):
        return json.loads(self.call_text(tool, **arguments))

    def test_discover(self):
        result = self.request('server/discover')['result']
        self.assertEqual(result['supportedVersions'], ['2026-07-28'])
        self.assertEqual(result['resultType'], 'complete')
        self.assertIn('tools', result['capabilities'])
        self.assertIn('ttlMs', result)
        self.assertEqual(result['_meta'][META + 'serverInfo']['name'],
                         'darwin2k')
        error = self.request('tools/list', version='1900-01-01')['error']
        self.assertEqual(error['code'], -32022)
        self.assertIn('2026-07-28', error['data']['supported'])

    def test_handshake(self):
        for asked, expected in (('2025-06-18', '2025-06-18'),
                                ('1999-01-01', '2025-11-25')):
            result = self.request('initialize', {
                'protocolVersion': asked, 'capabilities': {},
                'clientInfo': {'name': 'test', 'version': '1'}},
                version=None)['result']
            self.assertEqual(result['protocolVersion'], expected)
            self.assertEqual(result['serverInfo']['name'], 'darwin2k')
        # no answer to a notification
        self.write('{"jsonrpc":"2.0","method":"notifications/initialized"}')
        self.assertIn('result', self.request('ping', version=None))
        self.assertTrue(
            self.request('tools/list', version=None)['result']['tools'])

    def test_bad_messages(self):
        for text, code in (('nonsense', -32700), ('[]', -32600),
                           ('{"id": 1}', -32600), ('{"id": null}', -32600),
                           ('{"id": 1, "method": "x"}', -32601),
                           ('{"id": 1, "method": "tools/call",'
                            ' "params": {"name": "x"}}', -32602)):
            self.write(text)
            self.assertEqual(self.receive()['error']['code'], code, text)
        self.write('{"method": "notifications/cancelled",'
                   ' "params": {"requestId": [1]}}')
        self.assertIn('result', self.request('ping'))

    def test_tools_have_schemas(self):
        for tool in self.request('tools/list')['result']['tools']:
            schema = tool['inputSchema']
            self.assertEqual(schema['type'], 'object')
            self.assertLessEqual(set(schema['required']),
                                 set(schema['properties']))

    def test_lists(self):
        files = self.call('list_files')
        self.assertIn('rocker2.cfg.hjson', files['robots'])
        self.assertIn('rover.hjson', files['simulations'])
        self.assertIn('p/ss/pm.hjson', files['optimizations'])
        files = self.call('list_files', contains='p/ss/')
        self.assertEqual(files['simulations'], ['p/ss/ssEval.hjson'])

        names = self.call('list_modules')
        self.assertIn('hollowTube', names['link'])
        names = self.call('list_modules', params='walker.hjson')
        self.assertIn('walkerGripper', names['tool'])
        tube, = self.call('list_modules', classes=['hollowTube'])['modules']
        self.assertEqual(tube['params'][1]['name'], 'length_m')

        contexts = self.call('list_components', params='rover.hjson')
        self.assertIn('twoStage', [c['name'] for c in contexts['contexts']])

    def test_design(self):
        robot = self.call('read_robot', file='p/ss/manip.cfg.hjson',
                          params=ARM['params'])
        light = json.loads(json.dumps(robot))
        light['modules'][1]['params']['wall-thick_m']['ival'] = 0
        masses = [self.call('check_robot', robot=r,
                            params=ARM['params'])['mass_kg']
                  for r in (robot, light)]
        self.assertLess(masses[1], masses[0])

        result = self.call('evaluate', robots=[robot, light, 'none'], **ARM)
        values = [{m['name']: m['value'] for m in r['metrics']}
                  for r in result['robots'][:2]]
        self.assertEqual(values[0]['pathCompletionMetric'], 1)
        self.assertLess(values[1]['massMetric'], values[0]['massMetric'])
        self.assertIn('none', result['robots'][2]['error'])

    def test_simulate(self):
        result = self.call('simulate', params='rover.hjson',
                           robots=['rocker2.cfg.hjson'], time_s=0.3,
                           interval_s=0.1)
        self.assertEqual(result['samples'][-1]['time_s'], 0.3)
        text = self.call_text('simulate', is_error=True, params='rover.hjson',
                              robots=['rocker2.cfg.hjson'], time_s=3,
                              interval_s=0.005)
        self.assertIn('too long', text)

    def test_errors(self):
        for text, tool, arguments in (
                ('component database is required', 'check_robot',
                 {'robot': 'rocker2.cfg.hjson'}),
                ('unknown argument "bogus"', 'list_files', {'bogus': 1}),
                ('"robot" is missing', 'check_robot', {}),
                ('robot: expected string or object', 'check_robot',
                 {'robot': True}),
                ('must not be empty', 'evaluate', dict(ARM, robots=[])),
                ('at least 0', 'simulate', dict(ENDLESS, time_s=-1)),
                ('unknown module class: x', 'list_modules',
                 {'classes': ['x']})):
            self.assertIn(text,
                          self.call_text(tool, is_error=True, **arguments))

    def children(self):
        """IDs of the processes that the server started."""
        output = subprocess.run(
            ['ps', '-o', 'pid=', '--ppid', str(self.server.pid)],
            stdout=subprocess.PIPE, encoding='utf-8').stdout
        return output.split()

    def wait_for_children(self, expected):
        end = time.monotonic() + 20
        while bool(self.children()) != expected:
            self.assertLess(time.monotonic(), end)
            time.sleep(0.02)

    def test_cancel(self):
        call = self.send('tools/call',
                         {'name': 'simulate', 'arguments': ENDLESS})
        self.wait_for_children(True)
        # Other requests don't have to wait for it.
        self.assertIn('result', self.request('ping'))
        self.write(json.dumps({'method': 'notifications/cancelled',
                               'params': {'requestId': call}}))
        self.wait_for_children(False)
        # There is no answer to the cancelled one.
        self.assertIn('result', self.request('ping'))

    def test_end_of_input(self):
        self.send('tools/call', {'name': 'simulate', 'arguments': ENDLESS})
        self.wait_for_children(True)
        # stop() checks that the server ends.


if __name__ == '__main__':
    unittest.main()
