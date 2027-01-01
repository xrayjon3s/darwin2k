#!/usr/bin/env python3
"""MCP server that lets agents design, check, simulate, and evaluate robots.

    darwin2k_mcp.py [--directory DIR] [--time-limit SECONDS]

Talks over the standard input and output, with the Model Context Protocol:
version 2026-07-28, and older ones that start with a handshake. Needs nothing
but Python 3.8 and the program d2k; docs/agents.md describes both.
"""

import argparse
import concurrent.futures
import json
import math
import os
import re
import subprocess
import sys
import threading

import darwin2k

VERSION = '1.0'
MODERN_VERSIONS = ['2026-07-28']
# these start with 'initialize'; the latest one comes first
LEGACY_VERSIONS = ['2025-11-25', '2025-06-18', '2024-11-05']
META = 'io.modelcontextprotocol/'

MAX_FILES = 500
# Longer results would fill the context of the agent.
MAX_RESULT_LENGTH = 60000

PARSE_ERROR = -32700
INVALID_REQUEST = -32600
METHOD_NOT_FOUND = -32601
INVALID_PARAMS = -32602
INTERNAL_ERROR = -32603
UNSUPPORTED_VERSION = -32022

INSTRUCTIONS = '''\
Darwin2K simulates robots that are made of modules, such as arms, rovers, and
walkers.

A robot is a file, or an object {"modules": [...]}. To design one:
1. list_files shows which robots and simulations there are.
2. read_robot returns a robot as an object. Start from one that is similar.
3. list_modules and list_components tell what can be changed or added.
4. check_robot tells whether a robot is valid, and its mass, size, and joints.
5. evaluate measures how well robots do a task; simulate shows how they move.

A parameter of a module has the value min + ival * (max - min) / (2^bits - 1).
Names end with the unit: _m, _deg, _kg. "sel-" parameters choose a component by
name. An attachment connects a connector of its module to one of another module;
modules and connectors are counted from 0.
'''


def _schema(properties, required=()):
    return {
        'type': 'object',
        'properties': properties,
        'required': list(required),
        'additionalProperties': False,
    }


_PARAMS = {
    'type': 'string',
    'description': 'Simulation file: for its component database, its plugins '
                   'with more kinds of modules, and its settings. Most robots '
                   'need it.',
}
_ROBOT = {
    'type': ['string', 'object'],
    'description': 'Name of a robot file, or an object like those of '
                   'read_robot.',
}
_ROBOTS = {
    'type': 'array',
    'items': _ROBOT,
    'minItems': 1,
    'description': 'Robots: names of files, or objects like those of '
                   'read_robot.',
}

TOOLS = [
    {
        'name': 'list_files',
        'title': 'List robots and simulations',
        'description': 'Lists the input files: robots; simulations, which '
                       'other tools take as "params"; and optimizations, which '
                       'list the metrics for evaluate. Files that belong '
                       'together are usually in the same directory.',
        'inputSchema': _schema({
            'contains': {
                'type': 'string',
                'description': 'Only files with this text in their path.',
            },
        }),
    },
    {
        'name': 'list_modules',
        'title': 'List kinds of modules',
        'description': 'Without "classes", lists the names of all kinds of '
                       'modules. With "classes", describes the parameters and '
                       'connectors of these.',
        'inputSchema': _schema({
            'classes': {
                'type': 'array',
                'items': {'type': 'string'},
                'description': 'Names of kinds of modules to describe.',
            },
            'params': _PARAMS,
        }),
    },
    {
        'name': 'list_components',
        'title': 'List motors, gearboxes, and materials',
        'description': 'Lists the contexts in a component database. A module '
                       'that requiresContext names one of them, which has the '
                       'choices for each of its "sel-" parameters, in order.',
        'inputSchema': _schema({'params': _PARAMS}, ['params']),
    },
    {
        'name': 'read_robot',
        'title': 'Read a robot',
        'description': 'Returns a robot file as an object, which can be '
                       'changed and passed to the other tools.',
        'inputSchema': _schema({
            'file': {'type': 'string', 'description': 'Name of the file.'},
            'params': _PARAMS,
        }, ['file']),
    },
    {
        'name': 'check_robot',
        'title': 'Check a robot',
        'description': 'Tells whether a robot is valid. Returns its mass, '
                       'size, joints, and tools, or the errors with their '
                       'place in the robot.',
        'inputSchema': _schema({'robot': _ROBOT, 'params': _PARAMS},
                               ['robot']),
    },
    {
        'name': 'simulate',
        'title': 'Simulate robots',
        'description': 'Simulates robots together in one world, and returns '
                       'their motion: position of the first link, joints, and '
                       'tools, wheels, or feet.',
        'inputSchema': _schema({
            'params': dict(_PARAMS, description='Simulation file.'),
            'robots': _ROBOTS,
            'time_s': {
                'type': 'number', 'minimum': 0,
                'description': 'Simulated time; the default is 5.',
            },
            'interval_s': {
                'type': 'number', 'minimum': 0,
                'description': 'Time between samples; the default is 0.5. 0 '
                               'returns only the last state.',
            },
        }, ['params', 'robots']),
    },
    {
        'name': 'evaluate',
        'title': 'Evaluate robots',
        'description': 'Measures how well each robot does a task. Evaluates '
                       'them separately and at the same time, so pass all '
                       'variants in one call. For each metric, "better" tells '
                       'the direction, and "standardized" is 0 for the best.',
        'inputSchema': _schema({
            'metrics': {
                'type': 'string',
                'description': 'Optimization file, which lists the metrics.',
            },
            'params': dict(
                _PARAMS,
                description='Simulation file with an evaluator, for the same '
                            'task as the metrics.'),
            'robots': _ROBOTS,
        }, ['metrics', 'params', 'robots']),
    },
]
for _tool in TOOLS:
    _tool['annotations'] = {
        'readOnlyHint': True,
        'idempotentHint': True,
        'openWorldHint': False,
    }


class ToolError(Exception):
    """A problem that the agent can solve."""


class RpcError(Exception):
    def __init__(self, code, message, data=None):
        super().__init__(message)
        self.error = {'code': code, 'message': message}
        if data is not None:
            self.error['data'] = data


def rounded(value):
    """Shortens numbers; digits cost tokens."""
    if isinstance(value, float):
        if not math.isfinite(value):
            return None
        short = float('%.6g' % value)
        return int(short) if short == int(short) else short
    if isinstance(value, list):
        return [rounded(v) for v in value]
    if isinstance(value, dict):
        return {k: rounded(v) for k, v in value.items()}
    return value


def file_kind(text):
    """The key of list_files for the contents of a file."""
    def has(name):
        return re.search(r'^\s*"?%s"?\s*:' % name, text, re.MULTILINE)

    if has('populationManager'):
        return 'optimizations'
    if has('evalType') or has('simType'):
        return 'simulations'
    if has('modules') or has('configurations'):
        return 'robots'
    return 'others'


class Call(darwin2k.Darwin2K):
    """One call of a tool, which can be cancelled."""

    def __init__(self, server):
        super().__init__(server.program, server.directory,
                         server.time_limit_s)
        self._server = server
        self._lock = threading.Lock()
        self._processes = set()
        self.cancelled = False

    def cancel(self):
        with self._lock:
            self.cancelled = True
            for process in self._processes:
                process.kill()

    def _run(self, command, text):
        with self._server.slots:
            with self._lock:
                if self.cancelled:
                    raise ToolError('cancelled')
                process = subprocess.Popen(
                    command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE, encoding='utf-8')
                self._processes.add(process)
            try:
                output, errors = process.communicate(text)
            finally:
                with self._lock:
                    self._processes.discard(process)
        return subprocess.CompletedProcess(command, process.returncode,
                                           output, errors)

    def answer(self, command, **members):
        """The result, with the warnings of the simulator, if any."""
        answer = self.request(command, **members)
        result = answer['result']
        if answer.get('messages'):
            result['messages'] = answer['messages']
        return result

    def list_files(self, contains=''):
        root = self.directory
        files = {'robots': [], 'simulations': [], 'optimizations': [],
                 'others': []}
        count = 0
        for directory, subdirectories, names in os.walk(root):
            subdirectories[:] = sorted(
                d for d in subdirectories if not d.startswith('.'))
            for name in sorted(names):
                path = os.path.join(directory, name)
                shown = os.path.relpath(path, root)
                if not name.endswith('.hjson') or contains not in shown:
                    continue
                if count == MAX_FILES:
                    files['incomplete'] = (
                        'There are more files; use "contains".')
                    return files
                count += 1
                try:
                    with open(path, encoding='utf-8',
                              errors='replace') as file:
                        kind = file_kind(file.read())
                except OSError:
                    continue
                files[kind].append(shown)
        return files

    def list_modules(self, classes=None, params=None):
        modules = self.modules(params=params)
        if not classes:
            names = {}
            for module in modules:
                names.setdefault(module['type'], []).append(module['class'])
            return names
        by_class = {m['class']: m for m in modules}
        unknown = [c for c in classes if c not in by_class]
        if unknown:
            raise ToolError('unknown module class: %s; known are: %s' %
                            (', '.join(map(str, unknown)),
                             ', '.join(by_class)))
        return {'modules': [by_class[c] for c in classes]}

    def list_components(self, params):
        return {'contexts': self.components(params)['contexts']}

    def read_robot(self, file, params=None):
        return self.answer('read', configuration=file, params=params)

    def check_robot(self, robot, params=None):
        return self.answer('check', configuration=robot, params=params)

    def simulate(self, params, robots, time_s=5, interval_s=0.5):
        return self.answer('simulate', params=params, configurations=robots,
                           time_s=time_s, interval_s=interval_s)

    def evaluate(self, metrics, params, robots):
        def run(robot):
            try:
                return self.answer('evaluate', metrics=metrics, params=params,
                                   configuration=robot)
            except darwin2k.Error as error:
                return {'error': str(error)}

        with concurrent.futures.ThreadPoolExecutor(
                min(len(robots), self._server.num_slots)) as pool:
            results = list(pool.map(run, robots))
        if all('error' in r for r in results):
            raise ToolError('\n\n'.join(
                dict.fromkeys(r['error'] for r in results)))
        return {'robots': results}


_JSON_TYPES = {
    'string': str,
    'object': dict,
    'array': list,
    'number': (int, float),
}


def check_value(value, schema, path):
    """Checks the parts of JSON Schema that TOOLS uses."""
    types = schema['type']
    types = types if isinstance(types, list) else [types]
    if isinstance(value, bool) or not any(
            isinstance(value, _JSON_TYPES[t]) for t in types):
        raise ToolError('%s: expected %s' % (path, ' or '.join(types)))
    if 'minimum' in schema and not value >= schema['minimum']:
        raise ToolError('%s: must be at least %g' % (path, schema['minimum']))
    if isinstance(value, list):
        if len(value) < schema.get('minItems', 0):
            raise ToolError('%s: must not be empty' % path)
        for i, element in enumerate(value):
            check_value(element, schema['items'], '%s[%d]' % (path, i))


def check_arguments(arguments, schema):
    known = schema['properties']
    for name, value in arguments.items():
        if name not in known:
            raise ToolError('unknown argument "%s"; known are: %s' %
                            (name, ', '.join(known)))
        check_value(value, known[name], name)
    for name in schema['required']:
        if name not in arguments:
            raise ToolError('the argument "%s" is missing' % name)


class Server:
    def __init__(self, output, program=None, directory=None,
                 time_limit_s=120):
        self.program = program
        self.directory = os.path.abspath(directory or '.')
        self.time_limit_s = time_limit_s
        # so that many calls don't overload the computer
        self.num_slots = os.cpu_count() or 1
        self.slots = threading.Semaphore(self.num_slots)
        self._output = output
        self._lock = threading.Lock()
        self._calls = {}  # by the ID of the request

    def serve(self, lines):
        """Handles messages until the end of the input."""
        for line in lines:
            if line.strip():
                self.handle(line)
        with self._lock:
            calls = list(self._calls.values())
            self._output = None
        for call in calls:
            call.cancel()

    def handle(self, line):
        try:
            message = json.loads(line)
        except ValueError as error:  # also for bytes that aren't UTF-8
            self._reply(None, RpcError(PARSE_ERROR, str(error)))
            return
        if not isinstance(message, dict):
            self._reply(None, RpcError(INVALID_REQUEST, 'not an object'))
            return
        method = message.get('method')
        params = message.get('params', {})
        if 'id' not in message:
            if method == 'notifications/cancelled' and isinstance(
                    params, dict):
                self._cancel(params.get('requestId'))
            return
        request_id = message['id']
        if isinstance(request_id, bool) or not isinstance(
                request_id, (int, str)):
            self._reply(None, RpcError(INVALID_REQUEST, 'bad id'))
            return
        try:
            if not isinstance(method, str) or not isinstance(params, dict):
                raise RpcError(INVALID_REQUEST, 'bad method or params')
            self._check_version(params)
            if method == 'tools/call':
                self._start_call(request_id, params)
                return
            result = self._answer(method, params)
        except RpcError as error:
            result = error
        self._reply(request_id, result)

    def _check_version(self, params):
        meta = params.get('_meta')
        version = meta.get(META + 'protocolVersion') if isinstance(
            meta, dict) else None
        supported = MODERN_VERSIONS + LEGACY_VERSIONS
        if version is not None and version not in supported:
            raise RpcError(UNSUPPORTED_VERSION, 'Unsupported protocol version',
                           {'supported': supported, 'requested': version})

    def _answer(self, method, params):
        info = {'name': 'darwin2k', 'title': 'Darwin2K', 'version': VERSION}
        cache = {'ttlMs': 3600000, 'cacheScope': 'public'}
        if method == 'initialize':
            version = params.get('protocolVersion')
            if version not in LEGACY_VERSIONS:
                version = LEGACY_VERSIONS[0]
            return {
                'protocolVersion': version,
                'capabilities': {'tools': {}},
                'serverInfo': info,
                'instructions': INSTRUCTIONS,
            }
        if method == 'server/discover':
            return dict(cache, supportedVersions=MODERN_VERSIONS,
                        capabilities={'tools': {}}, instructions=INSTRUCTIONS)
        if method == 'tools/list':
            return dict(cache, tools=TOOLS)
        if method == 'ping':
            return {}
        raise RpcError(METHOD_NOT_FOUND, 'unknown method "%s"' % method)

    def _start_call(self, request_id, params):
        name = params.get('name')
        arguments = params.get('arguments', {})
        tool = next((t for t in TOOLS if t['name'] == name), None)
        if not tool:
            raise RpcError(INVALID_PARAMS, 'unknown tool "%s"' % name)
        if not isinstance(arguments, dict):
            raise RpcError(INVALID_PARAMS, 'arguments have to be an object')
        try:
            call = Call(self)
        except FileNotFoundError as error:
            raise RpcError(INTERNAL_ERROR, str(error))
        with self._lock:
            if request_id in self._calls:
                raise RpcError(INVALID_REQUEST, 'the id is in use')
            self._calls[request_id] = call
        threading.Thread(target=self._run_call,
                         args=(request_id, call, tool, arguments),
                         daemon=True).start()

    def _run_call(self, request_id, call, tool, arguments):
        failed = True
        try:
            check_arguments(arguments, tool['inputSchema'])
            result = getattr(call, tool['name'])(**arguments)
            if tool['name'] != 'read_robot':
                result = rounded(result)
            text = json.dumps(result, ensure_ascii=False,
                              separators=(',', ':'))
            failed = len(text) > MAX_RESULT_LENGTH
            if failed:
                text = ('The result is too long (%d characters). Ask for less:'
                        ' a longer interval_s, or fewer robots.' % len(text))
        except (ToolError, darwin2k.Error) as error:
            text = str(error)
            log = getattr(error, 'log', '')
            if log:
                text += '\n\nEnd of the output:\n' + log
        except Exception as error:  # the server has to go on
            text = 'Error in the server: %r' % error
            print('darwin2k_mcp: %r' % error, file=sys.stderr)
        with self._lock:
            self._calls.pop(request_id, None)
        if not call.cancelled:
            self._reply(request_id, {
                'content': [{'type': 'text', 'text': text}],
                'isError': failed,
            })

    def _cancel(self, request_id):
        if not isinstance(request_id, (int, str)):
            return
        with self._lock:
            call = self._calls.get(request_id)
        if call:
            call.cancel()

    def _reply(self, request_id, result):
        message = {'jsonrpc': '2.0', 'id': request_id}
        if isinstance(result, RpcError):
            message['error'] = result.error
        else:
            # Older clients ignore the additions of the new version.
            message['result'] = dict(
                result, resultType='complete',
                _meta={META + 'serverInfo': {'name': 'darwin2k',
                                             'version': VERSION}})
        line = json.dumps(message, ensure_ascii=False, allow_nan=False)
        with self._lock:
            if not self._output:
                return
            try:
                self._output.write(line.encode('utf-8', 'replace') + b'\n')
                self._output.flush()
            except BrokenPipeError:
                self._output = None


def main():
    parser = argparse.ArgumentParser(
        description='MCP server for designing and simulating robots.')
    parser.add_argument('--directory', default='.',
                        help='directory with the input files; names of files '
                             'start there')
    parser.add_argument('--time-limit', type=float, default=120,
                        metavar='SECONDS',
                        help='real time for one simulation (default: 120)')
    parser.add_argument('--program', help='path of d2k')
    options = parser.parse_args()
    if not os.path.isdir(options.directory):
        parser.error('%s is not a directory' % options.directory)
    if not 0 < options.time_limit <= 1e6:
        parser.error('the time limit must be between 0 and 1e6')
    try:
        darwin2k.Darwin2K(options.program)
    except FileNotFoundError as error:
        parser.error(str(error))
    server = Server(sys.stdout.buffer, options.program, options.directory,
                    options.time_limit)
    try:
        server.serve(sys.stdin.buffer)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
