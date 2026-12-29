# JSON input files (proposal)

How the three text formats could look in JSON. Nothing reads these files yet;
the library that will (`src/ddcore/json`) exists, and a unit test checks that
the examples below parse and have the expected contents.

Files are read with `json::ParseOptions::relaxed()`: `//` and `/* */` comments
and trailing commas are allowed, duplicate keys are not. Files that programs
write are plain JSON.

## Parameter files (*.p)

| p-file | JSON |
| --- | --- |
| global variables | members of the top-level object |
| `#section` | a nested object with that name |
| `#component0`, `#component1`, ... | array `components`; also `cfgs`, `metrics`, `pmComponents` |
| `auxFunc0`, `libraryName0`, `moduleName1_0`, ... | arrays; of objects if several names share the number |
| `int`, `double`, `float` | number |
| `int` used as a flag | `true` or `false` |
| `char x[80]` | string, of any length |
| `enum mode {MIN, MAX} = MAX` | `"mode": "MAX"`; the reader knows the names |
| `gravityX`, `gravityY`, `gravityZ` | `"gravity": [x, y, z]` |
| `initQR`, `initQI`, `initQJ`, `initQK` | `"initQ": [r, i, j, k]` |
| `(0.5*TO_RAD)` | `{"deg": 0.5}`, see below |

Sections that others refer to by name (`solverContext`, `defaultSoil`) stay
sections, and the reference stays a string.

**Expressions.** The p-files here contain about 420 expressions. All but one,
`(14+1.0)`, multiply or divide by `TO_RAD` or `M_PI`, which each section has to
define again. So an angle could be either a number in radians or
`{"deg": 90}`, and JSON would need no expressions at all. This changes results
slightly, because the files say `M_PI = 3.1415`.

**Enums.** A p-file repeats the list of names, and the program only sees the
position in that list, so a list in another order silently selects something
else. With names in the program (`json::EnumNames`), an unknown name is an
error that lists the valid ones.

**Contexts.** A variable that is missing in a section is currently looked up
among the global variables. The proposal drops this: `kp` at the top of
`rover.p` is meant for something else than a controller's `kp`. Values that
several sections share have to be repeated.

### Example: rover.p

```json
// rover.json
{
  "evalType": "d2kSimulator",
  "componentDBFilename": "componentDB",
  "dynoJointVelTol": 0.05,

  "useFeatherstone": true,
  "useFeatherstoneConstraints": true,  // not read by any program
  "addJointLimitConstraints": false,
  "useDisplay": true,
  "endTime": 20.0,

  "lowDetailTubeNumSides": 12,
  "constraintVerboseLevel": 0,

  "displayDt": 0.03,
  "kp": 10000.0,
  "kv": 1000.0,

  "libraries": {
    "auxFuncs": ["glDisplayInit"],
  },

  "cfgs": [
    {"initPos": [2, 6, 1.4], "initQ": [1, 0, 0, 0]},
  ],

  "dynamicSystem": {
    "ticksPerSecond": 100,
    "solverContext": "rungeKutta4",
  },

  "rungeKutta4": {
    "maxDt": 0.03,
    "minDt": 1e-4,
    "tol": 1e-3,
    "maxSteps": 20,
    "verboseLevel": 1,
  },

  "synGLDisplay": {
    "useLowDetail": true,
    "smoothShading": true,
    "verboseLevel": 1,
    "eyePos": [3.0, 9.5, 2.5],
    "lookAt": [1.0, 5.0, 1.6],
    "vup": [0.0, 0.0, 1.0],
    "fov": 70.0,
    "background": [1.0, 1.0, 1.0],
  },

  "d2kSimulator": {
    "verboseLevel": 1,
    "maxRealtime": 120.0,
    "simTimeout": 22.0,
    "startPaused": true,
    "dt": 0.03,
    "recordFrames": false,
    "animBaseName": "/user/blah/hopperAnim",
    "newEvComponentSpec": true,  // not read; the code asks for newComponentSpec
    "numTaskParams": 0,
    "useDynamicSimulation": true,
    "gravity": [0.0, 0.0, -3.68],
  },

  "components": [
    {
      "class": "roverController2",
      "label": "controller",
      "verboseLevel": 1,
      "enabled": true,
      "alwaysUpdate": true,
      "maxDt": 0.01,
      // "gainFilename": "gains.dat",
      "driveKp": 8,
      "driveKv": 4,
      "driveKvi": 0.1,  // rover.p also sets 0.2 before; the last value counts
      "driveKat": 4,
      "driveKvt": 2,
      "driveMaxAcc": 6.28,

      "steeringKp": 40,
      "steeringKv": 10,
      "steeringKi": 10.0,
      "steeringKvt": 5.0,
      "steeringKat": 2.0,
      "steeringThresh": 8.0,
    },
    {
      "class": "terrainModel",
      "label": "terrain",
      "verboseLevel": 0,
      "enabled": true,
      "kr": 0,       // kr, muS, and muD are not read by any program
      "kp": -2000,
      "muS": 0.6,
      "muD": 0.5,
      "tol": 0.008,
      "terrainFilename": "randTerrain2",
      "defaultSoil": "rockMaterial",
    },
    {
      "class": "glDisplayHook",
      "label": "masterDisplay",
      "startPaused": true,
    },
    {
      "class": "roverSequencer",
      "sequenceFilename": "roverCmds.dat",
      "verboseLevel": 1,
    },
  ],

  // terrainMaterial::readParams() does not read any of these yet.
  "sandyMaterial": {
    "materialType": "SOIL",
    "grainSize": 1e-6,
    "bulkDensity": 1000,
    "cohesion": 0.4,
    "internalFriction": 15.0,
    "gravity": 9.8,
    "Nc": 0.0,
    "Nq": 3.5,
    "Ng": 1.0,
  },
  "rockMaterial": {
    "materialType": "ROCK",
  },
}
```

## Configurations (*.l)

A file is an object with `modules`, in the order in which attachments count
them (from 0), and `taskParams` if there are any. A module has

- `class`, and `context` if the class needs a component context
- `params`: `(var 0.5 2 4 3)` becomes
  `{"min": 0.5, "max": 2, "bits": 4, "ival": 3}`. The keys are the names from
  the module's `getParamSpec()`, instead of a position in a list.
- `attachments`: `(const 2 (1 0 left (var 0 270 2 0)))` is connector 2 of this
  module, attached to connector 0 of module 1. An attachment to `nil` has no
  `to`, `side`, or `twist`.

`"flag"` is `"const"`, `"commp"`, or `"subp"`, and is left out for `var`.

`ival` may exceed what `bits` can hold: the aux gearhead joints below select
motor 4 and gearbox 10 with 2 bits. A reader must not reject that.

### Example: rocker2.l

```json
// rocker2.json
{
  "modules": [
    {
      "class": "rockerBase",
      "params": {
        "length": {"min": 0.5, "max": 2, "bits": 4, "ival": 3},
        "width": {"min": 0.2, "max": 1.2, "bits": 4, "ival": 3},
        "height": {"min": 0.05, "max": 0.5, "bits": 4, "ival": 3},
        "thickness": {"min": 0.001, "max": 0.01, "bits": 3, "ival": 0},
        "rocker-hloc": {"min": 0, "max": 0.9375, "bits": 4, "ival": 8},
        "rocker-vloc": {"min": 0, "max": 0.9375, "bits": 4, "ival": 8},
        "tube-diameter": {"min": 0.01, "max": 0.06, "bits": 3, "ival": 3},
        "tube-thickness": {"min": 0.001, "max": 0.006, "bits": 3, "ival": 0},
        "tube-length": {"min": 0.01, "max": 0.1, "bits": 3, "ival": 3},
      },
      "attachments": [
        {
          "flag": "const",
          "connector": 2,
          "to": {"module": 1, "connector": 0},
          "side": "left",
          "twist": {"min": 0, "max": 270, "bits": 2, "ival": 0},
        },
        {
          "flag": "const",
          "connector": 3,
          "to": {"module": 1, "connector": 0},
          "side": "right",
          "twist": {"min": 0, "max": 270, "bits": 2, "ival": 0},
        },
      ],
    },
    {
      "class": "virtualLink",
      "params": {},
      "attachments": [
        {
          "flag": "const",
          "connector": 1,
          "to": {"module": 2, "connector": 2},
          "side": "inherit",
          "twist": {"min": 0, "max": 270, "bits": 2, "ival": 1},
        },
      ],
    },
    {
      "class": "rockerTube",
      "context": "hollowTube",
      "params": {
        "sel-material": {"min": 0, "max": 1, "bits": 2, "ival": 0},
        "length": {"min": 0.5, "max": 2.0, "bits": 4, "ival": 4},
        "diameter": {"min": 0.01, "max": 0.06, "bits": 3, "ival": 7},
        "thickness": {"min": 0.002, "max": 0.006, "bits": 3, "ival": 0},
        "connector-loc": {"min": 0, "max": 0.9375, "bits": 4, "ival": 8},
      },
      "attachments": [
        {
          "flag": "const",
          "connector": 0,
          "to": {"module": 3, "connector": 0},
          "side": "inherit",
          "twist": {"min": 0, "max": 270, "bits": 2, "ival": 2},
        },
        {
          "flag": "const",
          "connector": 1,
          "to": {"module": 3, "connector": 0},
          "side": "inherit",
          "twist": {"min": 0, "max": 270, "bits": 2, "ival": 2},
        },
      ],
    },
    {
      "class": "rightAngleJoint2",
      "context": "twoStage",
      "params": {
        "sel-motor": {"min": 0, "max": 1, "bits": 2, "ival": 4},
        "sel-gearbox": {"min": 0, "max": 1, "bits": 2, "ival": 10},
        "sel-aux-gearbox": {"min": 0, "max": 1, "bits": 2, "ival": 0},
        "sel-material": {"min": 0, "max": 1, "bits": 2, "ival": 0},
        "out-diameter": {"min": 0.05, "max": 0.15, "bits": 3, "ival": 3},
        "wall-thick": {"min": 0.005, "max": 0.015, "bits": 3, "ival": 0},
        "length": {"min": 0.05, "max": 0.3, "bits": 3, "ival": 7},
        "use-aux-stage": {"min": 0, "max": 1, "bits": 1, "ival": 1},
      },
      "attachments": [
        {
          "connector": 1,
          "to": {"module": 4, "connector": 0},
          "side": "left",
          "twist": {"min": 0, "max": 270, "bits": 2, "ival": 0},
        },
      ],
    },
    {
      "class": "rightAngleJoint2",
      "context": "twoStage",
      "params": {
        "sel-motor": {"min": 0, "max": 1, "bits": 2, "ival": 4},
        "sel-gearbox": {"min": 0, "max": 1, "bits": 2, "ival": 10},
        "sel-aux-gearbox": {"min": 0, "max": 1, "bits": 2, "ival": 0},
        "sel-material": {"min": 0, "max": 1, "bits": 2, "ival": 0},
        "out-diameter": {"min": 0.05, "max": 0.15, "bits": 3, "ival": 0},
        "wall-thick": {"min": 0.005, "max": 0.015, "bits": 3, "ival": 0},
        "length": {"min": 0.005, "max": 1.0, "bits": 3, "ival": 0},
        "use-aux-stage": {"min": 0, "max": 1, "bits": 1, "ival": 1},
      },
      "attachments": [
        {
          "connector": 1,
          "to": {"module": 5, "connector": 0},
          "side": "left",
          "twist": {"min": 0, "max": 270, "bits": 2, "ival": 0},
        },
      ],
    },
    {
      "class": "rubberWheel",
      "params": {
        "radius": {"min": 0.08, "max": 0.2, "bits": 4, "ival": 12},
        "width": {"min": 0.08, "max": 0.15, "bits": 4, "ival": 15},
        "kp": {"min": 100, "max": 5000, "bits": 4, "ival": 15},
        "kv": {"min": 10, "max": 500, "bits": 4, "ival": 12},
      },
      "attachments": [],
    },
  ],
}
```

## Component database

- `components`: grouped by class, then by name. A name only has to be unique
  within its class (there is a motor and a gearbox called `empty`).
- `dependencies` (the second pair of braces) and `componentLists`: names,
  grouped by class. Every list in the current files has a single class. The
  order of a list matters, since module parameters are indices into it.
- `contexts`: `parameter 0`, `parameter 1`, ... become an array with the name
  of the component list for each parameter.

### Example: part of componentDB

```json
// componentDB.json
{
  "components": {
    "rotaryActuator": {
      // 48V, 10W
      "servoMotor": {
        "l": 0.02, "d": 0.02, "m": 0.05, "mt": 1.0, "ct": 1.0,
        "v": 5080,
        "I": 1.02e-6,
        "i0": 0.00772, "R": 31.9, "kt": 0.0897, "ks": 106,
        "g": 37800,
      },
      // 48V, 10W
      "maxonRE25.118748": {
        "l": 0.055, "d": 0.025, "m": 0.13, "mt": 0.135, "ct": 0.029,
        "v": 5080,
        "I": 1.02e-6,
        "i0": 0.00772, "R": 31.9, "kt": 0.0897, "ks": 106,
        "g": 37800,
      },
      // 48V, 20W
      "maxonRE25.118755": {
        "l": 0.055, "d": 0.025, "m": 0.13, "mt": 0.262, "ct": 0.030,
        "v": 10300,
        "I": 1.01e-6,
        "i0": 0.0201, "R": 8.03, "kt": 0.0438, "ks": 218,
        "g": 39900,
      },
    },
    "gearBox": {
      "servoGearhead": {
        "l": 0.01, "d": 0.02, "m": 0.02, "mt": 3.0, "ct": 3.0,
        "r": 5.4, "e": 0.9, "v": 6000.0,
        "dependencies": {"rotaryActuator": ["servoMotor"]},
      },
      "maxon26.110396": {
        "l": 0.045, "d": 0.026, "m": 0.130, "mt": 3.0, "ct": 1.8,
        "r": 81.2, "e": 0.8, "v": 5000.0,
        "dependencies": {
          "rotaryActuator": [
            "maxonRE25.118748",  // 10W
            "maxonRE25.118755",  // 20W
          ],
        },
      },
    },
    "material": {
      "7075 aluminum": {"d": 2700, "e": 71e9, "g": 26.2e9, "sy": 542e6},
    },
  },
  "componentLists": {
    "ServoMotors": {"rotaryActuator": ["servoMotor"]},
    "ServoGearheads": {"gearBox": ["servoGearhead"]},
    "materials": {"material": ["7075 aluminum"]},
  },
  "contexts": {
    "servoJoint": ["ServoMotors", "ServoGearheads", "materials"],
  },
}
```

## Things to know before converting

- Many p-files set a variable twice in a section, like `driveKvi` above. The
  last one counts. A converter should report them, since JSON rejects them.
- An expression with an integer operand, such as `(90*TO_RAD)` in
  `p/manip/manip-eval.p`, is computed from an uninitialized variable: the
  parser stores the 90 as an `int` and then multiplies doubles.
- `json::Reader::unused()` lists values that no code asked for. In `rover.p` it
  would have found `newEvComponentSpec` and the terrain constants.

## Open questions

1. Angles: `{"deg": 90}`, always radians, or a real expression syntax such as
   `"=pi/2"`? Some variables, like `steeringThresh`, are in degrees already.
2. Is it acceptable to drop the lookup of missing values in the global
   section? The alternative is an explicit `"defaults"` section.
3. Should unknown names be warnings or errors? Warnings are suggested at first,
   since many existing files have obsolete ones.
4. Flags as `true`/`false` only, or 0 and 1 too? The library only accepts
   booleans.
5. Named module parameters as above, or positions as in the *.l files? Names
   are readable and survive new parameters, but population files get larger. A
   compact form such as `["var", 0.5, 2, 4, 3]` could be allowed as well.
6. Modules refer to each other by position. Should they have optional names,
   so that inserting one by hand does not renumber the rest?
7. Should `sel-motor` and the like accept a component name instead of an index?
   Then reordering a component list would not change existing robots.
8. Component properties: keep the short names (`mt`, `ct`, `i0`), or spell them
   out (`stallTorque`), perhaps with units?
9. Should files be able to include others (see "add #include capability for
   p-files" in TODO), for example to share a component database?
10. How long should the old formats stay readable after the switch?
