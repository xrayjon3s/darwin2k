#!/usr/bin/env python3
"""Tests of scripts/to-hjson.py."""

import os
import subprocess
import sys
import tempfile
import unittest

ROOT = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..')
SCRIPT = os.path.join(ROOT, 'scripts', 'to-hjson.py')
sys.path.insert(0, os.path.join(ROOT, 'scripts', 'hjson'))

import lfile  # noqa: E402
import pfile  # noqa: E402
import writer  # noqa: E402


class ConverterTest(unittest.TestCase):
    def setUp(self):
        self.warnings = []

    def convert(self, text):
        converter = pfile.PFileConverter('test.p', '.', self.warnings.append)
        return writer.write(converter.convert(text))

    def convert_configuration(self, text, database=None):
        modules = {
            'joint': {'context': True, 'params': [['sel-motor', 'component'],
                                                  ['length', 'm']]},
            'link': {'context': False, 'params': []},
        }
        converter = lfile.LFileConverter('test.l', modules, database,
                                         self.warnings.append)
        return writer.write(converter.convert(text))


class WriterTest(unittest.TestCase):
    def test_numbers_are_json(self):
        for old, new in (('.5', '0.5'), ('-.5', '-0.5'), ('5.', '5.0'),
                         ('1.e-3', '1.0e-3'), ('1e-4', '1e-4'), ('007', '7'),
                         ('0', '0'), ('0.0', '0.0'), ('+2', '2')):
            self.assertEqual(writer.number(old), new)

    def test_quotes(self):
        root = writer.Object()
        root.set('a', 'path/to.file')
        root.set('b', 'with # comment')
        root.set('c', 'true')
        root.set('d', '')
        root.set('e', '7075 aluminum')
        root.set('f', 'name', 'why')
        root.set('7075 aluminum', ['x'])
        self.assertEqual(writer.write(root), '''\
a: path/to.file
b: "with # comment"
c: "true"
d: ""
e: "7075 aluminum"
f: "name"  # why
"7075 aluminum": ["x"]
''')


class ParameterFileTest(ConverterTest):
    def test_values(self):
        self.assertEqual(self.convert('''\
// about the file
int useDisplay = 1;
double endTime = 20.0;  // long
int maxSteps = 20;
char evalType[80] = "d2kSimulator";
double gravityX = 0; double gravityY = 0.0; double gravityZ = -9.8;
#rover_1
double initQR = 1; double initQI = 0; double initQJ = 0; double initQK = 0;
'''), '''\
# about the file
useDisplay: true
endTime_s: 20.0  # long
maxSteps: 20
evalType: d2kSimulator
gravity_m_per_s2: [0, 0.0, -9.8]

rover_1: {initQ: [1, 0, 0, 0]}
''')
        self.assertEqual(self.warnings, [])

    def test_expressions(self):
        self.assertEqual(self.convert('''\
double TO_RAD = 0.017453293;
double M_PI = 3.1415;
double angleTol = (0.5*TO_RAD);
double maxOmega = (90*TO_RAD);
double omega = 3.14;
double maxOmegaDot = (0.5*M_PI);
double approachAngle = (M_PI/6.0);
double goalY = (14+1.0);
'''), '''\
angleTol_deg: 0.5
maxOmega_deg_per_s: 90
omega_rad_per_s: 3.14
maxOmegaDot_deg_per_s2: 90
approachAngle_deg: 30
goalY_m: 15
''')

    def test_angle_for_other_quantity(self):
        with self.assertRaisesRegex(pfile.ConversionError, 'test.p:2: .*angle'):
            self.convert('\ndouble maxVel = (3*TO_RAD);')

    def test_unit_depends_on_section(self):
        self.assertEqual(self.convert('''\
#rungeKutta4
double tol = 1e-3;
#component0
char class[80] = "path";
double tol = 0.01;
'''), '''\
rungeKutta4: {tol: 1e-3}

components: [{class: "path", tol_m: 0.01}]
''')

    def test_unknown_unit(self):
        with self.assertRaisesRegex(pfile.ConversionError, 'test.p:1: .*fooo'):
            self.convert('double fooo = 1.0;')

    def test_repeated_variable(self):
        self.assertEqual(self.convert('double dt = 1.0;\ndouble dt = 2.0;'),
                         'dt_s: 2.0\n')
        self.assertEqual(len(self.warnings), 1)

    def test_comments(self):
        self.assertEqual(self.convert('''\
/********************
 * the solver
 ********************/
#rungeKutta4
int maxSteps = 20;
/* int maxSteps = 30; */
/*
double tol = 1.0;
*/

// last
'''), '''\
# the solver
rungeKutta4: {
  maxSteps: 20
  # int maxSteps = 30;
  # double tol = 1.0;

  # last
}
''')

    def test_component_formats(self):
        expected = '''\
components: [{class: "path", np: 2}, {class: "path", np: 3}]
'''
        self.assertEqual(self.convert('''\
int numComponents = 2;
int newEvComponentSpec = 1;
#evComponent0
char class[80] = "path";
int np = 2;
#evComponent1
char class[80] = "path";
int np = 3;
'''), expected)
        self.assertEqual(self.convert('''\
char evComponent_0[80] = "path";
char evComponent_1[80] = "path";
#path_1
int np = 3;
#path_0
int np = 2;
'''), expected)

    def test_more_than_nine_sections(self):
        text = self.convert(''.join(
            '#component%d\nint np = %d;\n' % (i, i) for i in range(12)))
        self.assertLess(text.index('np: 2'), text.index('np: 10'))

    def test_arrays(self):
        self.assertEqual(self.convert('''\
int numTaskParams = 2;
char taskParamVariableName0[80] = "vel";
char taskParamComponentLabel1[80] = "path";
char taskParamVariableName1[80] = "omega";
double posThresh0 = 0.1;
double posThresh1 = 0.2;
char plugin0[80] = "ff";
char moduleName1_0[80] = "a";
char moduleName2_0[80] = "b";
int connectorID1_0 = 1;
'''), '''\
taskParams: [{variable: "vel"}, {component: "path", variable: "omega"}]
posThresh_m: [0.1, 0.2]
plugins: ["ff"]
illegalPairs: [{module1: "a", module2: "b", connector1: 1}]
''')

    def test_smaller_count_stays(self):
        self.assertIn('numTaskParams: 0\n', self.convert('''\
int numTaskParams = 0;
char taskParamVariableName0[80] = "vel";
'''))
        self.assertEqual(len(self.warnings), 1)

    def test_enum(self):
        self.assertEqual(
            self.convert('enum mode {MIN, MAX, AVG,RMS,INTEGRAL} = MAX;'),
            'mode: MAX\n')
        with self.assertRaisesRegex(pfile.ConversionError, 'expected one of'):
            self.convert('enum mode {MAX, MIN} = MAX;')

    def test_section_with_name_of_variable(self):
        self.assertEqual(self.convert('''\
char soilMaterial[80] = "soilMaterial";
#soilMaterial
double Nc = 1.0;
'''), '''\
soilMaterial: soilMaterialSection

soilMaterialSection: {Nc: 1.0}
''')

    def test_syntax_error(self):
        with self.assertRaisesRegex(pfile.ConversionError, 'test.p:2: '):
            self.convert('int np = 1;\nint = 2;')


DATABASE = '''\
/////////////
// the motors
/////////////

// 20W
rotaryActuator "small" { l = .1; v = 100; } {}
rotaryActuator "big" {
  l = 0.2;
} {}
gearBox "box" { r = 5.0; } { rotaryActuator "big"; }
componentList "motors" {
  rotaryActuator "big";
  rotaryActuator "small";
}
context joints { parameter 0 "motors"; }
'''


class ConfigurationTest(ConverterTest):
    TEXT = '''\
((link nil ((const 1 (1 0 left (var 0 270 2 3)))
            (var 2 nil)))
 (joint joints ((var 0 1 2 %d) (const .5 2 4 3)) nil))
'''

    def test_configuration(self):
        self.assertEqual(self.convert_configuration(self.TEXT % 1), '''\
modules: [
  {
    class: link
    params: {}
    attachments: [
      {
        flag: const
        connector: 1
        to: {module: 1, connector: 0}
        side: left
        twist_deg: {min: 0, max: 270, bits: 2, ival: 3}
      }
      {connector: 2}
    ]
  }
  {
    class: joint
    context: joints
    params: {
      sel-motor: {min: 0, max: 1, bits: 2, component: 1}
      length_m: {flag: "const", min: 0.5, max: 2, bits: 4, ival: 3}
    }
    attachments: []
  }
]
''')

    def test_names_of_components(self):
        database = lfile.Database(DATABASE, 'db')
        self.assertIn('component: "small"',
                      self.convert_configuration(self.TEXT % 1, database))
        self.assertEqual(self.warnings, [])
        # The programs use the last component if there are not enough.
        self.assertIn('component: "small"',
                      self.convert_configuration(self.TEXT % 3, database))
        self.assertEqual(len(self.warnings), 1)

    def test_several_with_task_parameters(self):
        text = '((link nil nil))\n(var 0 1 2 3)\n'
        self.assertEqual(self.convert_configuration(text + '12'), '''\
modules: [{class: "link", params: {}, attachments: []}]
taskParams: [{min: 0, max: 1, bits: 2, ival: 3}]
id: 12
''')
        self.assertTrue(self.convert_configuration(text + text).startswith(
            'configurations: ['))

    def test_module_database(self):
        self.assertEqual(self.convert_configuration('(link nil nil)'),
                         'modules: [{class: "link", params: {}, '
                         'attachments: []}]\n')

    def test_errors(self):
        for text, message in (
                ('((foo nil nil))', 'unknown class'),
                ('((link ((var 0 1 2 3)) nil))', '1 parameters instead of 0'),
                ('((link nil nil)', 'missing')):
            with self.assertRaisesRegex(pfile.ConversionError, message):
                self.convert_configuration(text)


class DatabaseTest(unittest.TestCase):
    def test_database(self):
        text = writer.write(lfile.convert_database(DATABASE, 'db'))
        self.assertEqual(text, '''\
componentDB: {
  components: {
    rotaryActuator: {
      # 20W
      small: {length_m: 0.1, maxVel_rpm: 100}
      big: {length_m: 0.2}
    }
    gearBox: {box: {ratio: 5.0, dependencies: {rotaryActuator: ["big"]}}}
  }
  lists: {motors: {rotaryActuator: ["big", "small"]}}
  contexts: {joints: ["motors"]}
}
''')

    def test_unknown_property(self):
        with self.assertRaisesRegex(pfile.ConversionError, 'db:1: .*zz'):
            lfile.convert_database('gearBox "a" { zz = 1; } {}', 'db')


class ScriptTest(unittest.TestCase):
    def run_script(self, *args):
        return subprocess.run([sys.executable, '-B', SCRIPT] + list(args),
                              cwd=self.directory.name, stderr=subprocess.PIPE,
                              universal_newlines=True)

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        os.mkdir(self.path('p'))
        with open(self.path('parts'), 'w') as f:
            f.write(DATABASE)
        with open(self.path('p/a.p'), 'w') as f:
            f.write('char componentDBFilename[80] = "parts";\n'
                    'char kernelFilename[80] = "p/a.l";\n')

    def path(self, name):
        return os.path.join(self.directory.name, name)

    def test_files(self):
        self.assertEqual(self.run_script('p/a.p', 'parts').returncode, 0)
        with open(self.path('p/a.hjson')) as f:
            self.assertEqual(f.read(), 'include: ["../parts.hjson"]\n\n'
                             'kernelFilename: p/a.cfg.hjson\n')
        self.assertTrue(os.path.exists(self.path('parts.hjson')))

    def test_keeps_existing_files(self):
        self.assertEqual(self.run_script('p/a.p').returncode, 0)
        result = self.run_script('p/a.p')
        self.assertEqual(result.returncode, 1)
        self.assertIn('exists already', result.stderr)
        self.assertEqual(self.run_script('--force', 'p/a.p').returncode, 0)


if __name__ == '__main__':
    unittest.main()
