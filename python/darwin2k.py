"""Simulates and evaluates robots with Darwin2K.

    import darwin2k

    d2k = darwin2k.Darwin2K(directory='src/d2k/test/demo')
    robot = d2k.read('p/ss/manip.cfg.hjson', params='p/ss/ssEval.hjson')
    robot['modules'][0]['params']['x-loc_m']['ival'] = 7
    result = d2k.evaluate('p/ss/pm.hjson', 'p/ss/ssEval.hjson', robot)
    print(result.metrics['massMetric'])

Each call runs the program d2k, so calls from several threads work at the same
time. docs/agents.md describes the results. Needs nothing but Python 3.8.
"""

import concurrent.futures
import json
import os
import shutil
import subprocess

__all__ = ['Darwin2K', 'Evaluation', 'Error']


class Error(Exception):
    """A request failed.

    errors: what went wrong, a list of strings
    messages: errors and warnings of the simulator, a list of dicts with
        severity, text, and function
    log: the end of the simulator's output, if it stopped unexpectedly
    """

    def __init__(self, answer):
        self.errors = answer.get('errors', [])
        self.messages = answer.get('messages', [])
        self.log = answer.get('log', '')
        lines = list(self.errors)
        lines += ['%s: %s' % (m['severity'], m['text']) for m in self.messages]
        super().__init__('\n'.join(lines))


class Evaluation(dict):
    """The result of evaluate().

    metrics: values by name. If there are several metrics of the same class,
        their names are followed by #2, #3, ...
    """

    @property
    def metrics(self):
        values = {}
        counts = {}
        for metric in self['metrics']:
            name = metric['name']
            counts[name] = counts.get(name, 0) + 1
            if counts[name] > 1:
                name += '#%d' % counts[name]
            values[name] = metric['value']
        return values


def _find_program():
    root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    candidates = [
        os.environ.get('D2K_PROGRAM'),
        os.path.join(root, 'build', 'default', 'bin', 'd2k'),
        shutil.which('d2k'),
    ]
    for candidate in candidates:
        if candidate and os.path.exists(candidate):
            return os.path.abspath(candidate)
    raise FileNotFoundError(
        'there is no program d2k: build it, or set D2K_PROGRAM to its path')


class Darwin2K:
    """Runs requests.

    program: path of d2k; by default $D2K_PROGRAM, or the one in
        build/default, or in $PATH
    directory: where file names start; by default the current directory
    time_limit_s: real time after which a request fails
    """

    def __init__(self, program=None, directory=None, time_limit_s=120):
        self.program = os.path.abspath(program) if program else _find_program()
        self.directory = directory
        self.time_limit_s = time_limit_s

    def _run(self, command, text):
        return subprocess.run(command, input=text, stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, encoding='utf-8')

    def request(self, command, **members):
        """Returns the whole answer, or raises Error. Members that are None are
        left out."""
        request = {'command': command, 'timeLimit_s': self.time_limit_s}
        if self.directory is not None:
            request['directory'] = os.path.abspath(self.directory)
        request.update((k, v) for k, v in members.items() if v is not None)
        process = self._run([self.program, 'serve'],
                            json.dumps(request, allow_nan=False) + '\n')
        try:
            answer = json.loads(process.stdout)
        except ValueError:
            answer = {
                'errors': ['%s ended with status %d' %
                           (self.program, process.returncode)],
                'log': process.stderr,
            }
        if not answer.get('ok'):
            raise Error(answer)
        return answer

    def types(self, params=None):
        """Names of all classes, by kind. params: a parameter file, to include
        its plugins"""
        return self.request('types', params=params)['result']

    def modules(self, name=None, params=None):
        """Describes one class of modules, or all, as a list. params: a
        parameter file, to include its plugins"""
        members = {'class': name, 'params': params}
        return self.request('modules', **members)['result']['modules']

    def components(self, params):
        """Names of the components and contexts in the componentDB of a file."""
        return self.request('components', params=params)['result']

    def read(self, robot, params=None, **options):
        """Returns the contents of a robot's file as a dict, e.g. to change
        it. The options are as for check()."""
        return self.request('read', configuration=robot,
                            params=params, **options)['result']

    def check(self, robot, params=None, **options):
        """Returns the properties of a robot; raises Error if it is invalid.

        robot: the name of a file, or a dict with the same contents
        params: parameter file of a simulation, for its componentDB,
            plugins, and settings that change robots; or a file with just a
            componentDB
        """
        return self.request('check', configuration=robot,
                            params=params, **options)['result']

    def simulate(self, params, robots, time_s=None, interval_s=None,
                 links=None, **options):
        """Simulates robots, and returns their motion.

        robots: a list; each one as for check()
        """
        return self.request('simulate', params=params, configurations=robots,
                            time_s=time_s, interval_s=interval_s, links=links,
                            **options)['result']

    def evaluate(self, metrics, params, robot, **options):
        """Returns an Evaluation.

        metrics: parameter file of the population manager
        params: parameter file of the evaluator
        options: interval_s and links to record the motion; seed; id
        """
        return Evaluation(self.request('evaluate', metrics=metrics,
                                       params=params, configuration=robot,
                                       **options)['result'])

    def evaluate_all(self, metrics, params, robots, jobs=None, **options):
        """Evaluates robots at the same time.

        Returns a list with an Evaluation or an Error for each robot.
        jobs: how many at once; by default one for each processor
        """
        def run(robot):
            try:
                return self.evaluate(metrics, params, robot, **options)
            except Error as error:
                return error

        jobs = jobs or os.cpu_count() or 1
        with concurrent.futures.ThreadPoolExecutor(jobs) as pool:
            return list(pool.map(run, robots))
