# Darwin2K for scripts and agents

The program `d2k` builds a robot from a description, simulates or evaluates it,
and prints the result as JSON. `python/darwin2k.py` calls it from Python.

## Quick start

Build the program (see the README), and try this in `src/d2k/test/demo`:

```sh
PATH=$PATH:/path/to/darwin2k/build/default/bin
d2k check rocker2.cfg.hjson --params rover.hjson
d2k simulate rover.hjson rocker2.cfg.hjson --time_s 2 --interval_s 0.5
d2k evaluate p/ss/pm.hjson p/ss/ssEval.hjson p/ss/manip.cfg.hjson
```

Or in Python (3.8 or later; nothing else is needed):

```python
import sys
sys.path.insert(0, '/path/to/darwin2k/python')
import darwin2k

d2k = darwin2k.Darwin2K(directory='/path/to/darwin2k/src/d2k/test/demo')
robot = d2k.read('p/ss/manip.cfg.hjson', params='p/ss/ssEval.hjson')
for ival in range(8):
    robot['modules'][1]['params']['wall-thick_m']['ival'] = ival
    metrics = d2k.evaluate('p/ss/pm.hjson', 'p/ss/ssEval.hjson', robot).metrics
    print(ival, metrics['massMetric'], metrics['linkDeflectionMetric'])
```

## Designing a robot

A robot is a list of modules that are attached to each other.
[hjson-input.md](hjson-input.md) describes its file, and the parameter files of
simulations; JSON with the same structure works as well.

1. `d2k read` converts an existing robot to JSON, as a starting point.
2. `d2k modules` lists the kinds of modules, with their parameters and
   connectors. The position of a connector in the list is its number.
3. `d2k components` lists motors, gearboxes, and so on. A module that
   `requiresContext` needs the name of a context, which lists the components
   that are allowed for each of its `sel-` parameters, in order.
4. `d2k check` tells whether the robot is valid. Errors have the line and the
   path of the value, such as `modules[2].params.length_m`.
5. `d2k evaluate` measures how well the robot does its task, or `d2k simulate`
   shows how it moves.

`pmStandalone` searches for good robots automatically; see the README.

## MCP server

Agents that know the [Model Context Protocol](https://modelcontextprotocol.io)
can use `python/darwin2k_mcp.py`, which needs only Python 3.8 and `d2k`. For
Claude Code:

```sh
claude mcp add darwin2k -- /path/to/darwin2k/python/darwin2k_mcp.py \
    --directory /path/to/darwin2k/src/d2k/test/demo
```

Other programs have a configuration file like this:

```json
{
  "mcpServers": {
    "darwin2k": {
      "command": "/path/to/darwin2k/python/darwin2k_mcp.py",
      "args": ["--directory", "/path/to/my/robots"]
    }
  }
}
```

Names of files start at `--directory`, and `--time-limit` is the real time in
seconds for one simulation (120 by default). The tools:

| tool | purpose |
| --- | --- |
| `list_files` | which robots, simulations, and optimizations there are |
| `list_modules`, `list_components` | what robots can be made of |
| `read_robot` | a robot as an object, which the agent can change |
| `check_robot` | is it valid? Its mass, size, and joints |
| `simulate` | the motion of robots |
| `evaluate` | the metrics of any number of robots, at the same time |

They correspond to the commands below, but round numbers, and refuse results
that would be too long for an agent. None of them changes a file.

## Commands

On the command line, arguments come first, followed by options such as
`--time_s 2`. In a request, all have names.

| command | arguments | result |
| --- | --- | --- |
| `types` | | names of all classes, by kind |
| `modules` | `class` (optional) | `modules` |
| `components` | `params` | `components` and `contexts` |
| `read` | `configuration` | the robot's file as JSON |
| `check` | `configuration` | properties of the robot |
| `simulate` | `params`, `configurations` | `samples` of the motion |
| `evaluate` | `metrics`, `params`, `configuration` | `metrics` |

- `configuration` is the name of a robot's file, or in a request also an object
  with the same contents. `configurations` is an array of them.
- `params` is the parameter file of a simulation. `types`, `modules`, `read`, and
  `check` take it as an option (`--params`): for its plugins, which can have
  more kinds of modules, its component database, and the settings that change
  robots. A file with just a component database works, too.
- `metrics` is the parameter file of an optimization, which lists the metrics.

Options of some commands:

| option | commands | default |
| --- | --- | --- |
| `id`: of a robot, if the file has several | `read`, `check`, `evaluate` | the first |
| `time_s`: how long to simulate | `simulate` | 10 |
| `interval_s`: simulated time between samples; 0 for none | `simulate`, `evaluate` | 0.1, 0 |
| `links`: also record each link | `simulate`, `evaluate` | false |

Options of all commands:

| option | default |
| --- | --- |
| `directory`: where file names start | the current one |
| `timeLimit_s`: real time after which the command is stopped | 120 |
| `seed`: for random numbers, unless the parameter file has a `randomSeed` | 0 |
| `log`: include everything that the simulator printed | false |

An option that a command doesn't know is an error.

## Answers

```json
{
  "ok": true,
  "result": {"...": "..."},
  "messages": [{"severity": "warning", "text": "...", "function": "..."}]
}
```

- `ok` tells whether there is a `result`. If not, `errors` has one or more
  strings, and the exit status is 1, or 2 for a wrong command line.
- `messages` are errors and warnings of the simulator, which often explain the
  `errors`. They can occur in a successful simulation as well. `count` is there
  if the same one came more than once.
- `log` has the end of the output if the simulator crashed, gave up, or reached
  the time limit.

Names of values have their unit. Joints are an exception: `check` and
`simulate` give a `unit` for each, `rad` or `m`. Positions are in world
coordinates, and orientations are quaternions with the real part first. Numbers
that are infinite or undefined are `null`.

**Samples** have a `time_s` and the state of all `robots`: `position_m` (the
center of mass of the first link), `orientation`, and `velocity_m_per_s` of that
link, `centerOfMass_m` of the robot, `jointPositions` and `jointVelocities` in
the order of `joints`, and `endPoints_m`, the positions of its tools, wheels, or
feet. Some evaluators simulate several times; `run` counts these. `simulate`
always ends with a sample of the last state, and `stopped` tells why it ended:
`time`, or `stuck` if the simulation couldn't go on.

**Metrics** have a `value`, and `better` is `higher` or `lower`. `standardized`
is what the optimizer uses: 0 is the best, and less is better.

## Many requests

`d2k serve` reads requests from the standard input, one JSON object on each
line, and prints an answer on a line for each, in the same order. `requestId`
can be anything, and is copied to the answer:

```json
{"requestId": 1, "command": "check", "configuration": "rocker2.cfg.hjson", "params": "rover.hjson"}
```

Each request runs in a process of its own, so a crash or an endless loop only
affects that one. To use several processors, start several programs; in Python,
`evaluate_all()` does this.

Parameter files can load plugins, which are programs: only use files that you
trust.
