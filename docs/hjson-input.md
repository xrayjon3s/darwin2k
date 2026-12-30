# Hjson input files

How the parameter files, robot configurations, and component databases look in
[Hjson](https://hjson.github.io). The programs read only this format;
`scripts/to-hjson.py` converts files in the old ones (`.p`, `.l`, and component
databases). A unit test reads the examples below.

## Decisions

1. **Units** are part of the name: `stallTorque_Nm: 1.2`, `angle_deg: 90`, or
   `angle_rad: 1.57`. Values are plain numbers. There are no expressions.
2. **Globals**: a value that is missing in a section is looked up among the
   global values of the file.
3. **Unknown names** give a warning for now, and will become errors.
4. **Flags** are `true` or `false`; `1` and `0` work too.
5. **Module parameters** are given by name.
6. **Modules** can have a name. Attachments refer to a name or a position.
7. **Components** are chosen by name or by index.
8. **Component properties** have full names, with the unit.
9. **Includes**: a file can include others and override their values.
10. **Old formats** are read by a converter only. The simulator and the
    optimizer read only Hjson.

## Hjson in short

Comments start with `#` or `//`, or are between `/*` and `*/`. Quotes around
strings and names, commas at the end of a line, and the braces around the whole
file can be left out. Two rules are easy to forget:

- A string without quotes goes on to the **end of the line**. In
  `[left, right]` or `name: rover # comment`, the bracket and the comment become
  part of the string. Use quotes when something follows on the same line. The
  parser warns about strings that look like such a mistake.
- Anything that is not a valid number is a string, such as `.5` or `1.2.3`. The
  error message of the program shows it: `sim.dt_s: expected number, found
  string ".5"`.

A name can only occur once in an object. Strict JSON files work too, since they
are also Hjson.

## Units

| quantity | suffix |
| --- | --- |
| angle | `rad`, `deg` |
| angular velocity | `rad_per_s`, `deg_per_s`, `rpm` |
| angular acceleration | `rad_per_s2`, `deg_per_s2` |
| length, velocity, acceleration | `m`, `m_per_s`, `m_per_s2` |
| time | `s`, `h` |
| mass, mass per length, density | `kg`, `kg_per_m`, `kg_per_m3` |
| inertia | `kgm2` |
| force, torque, pressure, bending stiffness | `N`, `Nm`, `Pa`, `Nm2` |
| travel of a screw per angle | `m_per_rad` |
| stiffness, damping, angular damping | `N_per_m`, `Ns_per_m`, `Nms_per_rad` |
| current, resistance | `A`, `Ohm` |
| motor constants | `Nm_per_A`, `rad_per_s_per_V`, `rpm_per_V`, `rad_per_s_per_Nm`, `rpm_per_Nm`, `N_per_A`, `m_per_s_per_V`, `m_per_s_per_N` |

The program asks for a quantity in the unit that it needs, and the reader
converts it. Giving the same quantity in two units in one object is an error.
For an array or a parameter range, the unit applies to all of its numbers:
`gravity_m_per_s2: [0, 0, -3.68]`, `length_m: {min: 0.5, max: 2, ...}`.

Ratios, counts, directions, controller gains, and tolerances for a mix of
quantities have no suffix.

## Includes

```
include: ["componentDB.hjson", "materials.hjson"]
```

`include` is a list at the top level. Paths are relative to the file that
contains it. Included files can include others; a cycle is an error. (Other file
names, like `terrainFilename`, are still relative to the current directory.)

Files are merged in the order of the list, then the file itself. If a name
exists already:

- Two objects are merged member by member, by the same rules. So
  `d2kSimulator: {endTime_s: 5}` changes one value of an included section.
- Anything else is replaced as a whole. This includes arrays: a file that has
  `components` replaces all of the included `components`.
- A quantity replaces the same quantity in another unit: `angle_rad` replaces an
  included `angle_deg`.

Nothing can be removed. Values from included files at the top level are globals
like the file's own. Messages name the file that a value comes from.

## Parameter files

| p-file | Hjson |
| --- | --- |
| global variables | members at the top level |
| `#section` | an object with that name |
| `#component0`, `#component1`, ... | array `components`; also `cfgs`, `metrics`, `pmComponents` |
| `auxFunc0`, `libraryName0`, `moduleName1_0`, ... | arrays; of objects if several names share the number |
| `int`, `double`, `float` | number, with a unit in the name |
| `int` used as a flag | `true` or `false` |
| `char x[80]` | string of any length |
| `enum mode {MIN, MAX} = MAX` | `mode: MAX`; the program knows the names |
| `gravityX`, `gravityY`, `gravityZ` | `gravity_m_per_s2: [x, y, z]` |
| `initQR`, `initQI`, `initQJ`, `initQK` | `initQ: [r, i, j, k]` |
| `angleTol = (0.5*TO_RAD)` | `angleTol_deg: 0.5` |
| `componentDBFilename` | an include |

Sections that others refer to by name (`solverContext`, `defaultSoil`) stay
sections, and the reference stays a string.

A component can choose configurations by their labels: `cfgLabels: ["rover"]`, or
a name like `roverCfg: rover` if its class has names for them. The names used to
be `cfg0`, `cfg1`, and so on.

For an array that can be shortened with a count, like `metrics` with
`numMetrics` or `taskParams` with `numTaskParams`, all elements are used if there
is no count.

The globals are the top-level values that are not objects. A section can pick up a global that was meant for something else, for example `kp`
in the file below. A global counts as used as soon as one section takes it.

### Example: rover.p

```hjson
# rover.hjson
include: ["componentDB.hjson"]

evalType: d2kSimulator
dynoJointVelTol: 0.05  # rad/s or m/s

useFeatherstone: true
useFeatherstoneConstraints: true  # not read by any program
addJointLimitConstraints: false
useDisplay: true
endTime_s: 20.0

lowDetailTubeNumSides: 12
constraintVerboseLevel: 0

displayDt_s: 0.03
kp: 10000.0
kv: 1000.0

libraries: {
  auxFuncs: ["glDisplayInit"]
}

cfgs: [
  {initPos_m: [2, 6, 1.4], initQ: [1, 0, 0, 0]}
]

dynamicSystem: {
  ticksPerSecond: 100
  solverContext: rungeKutta4
}

rungeKutta4: {
  maxDt_s: 0.03
  minDt_s: 1e-4
  tol: 1e-3
  maxSteps: 20
  verboseLevel: 1
}

synGLDisplay: {
  useLowDetail: true
  smoothShading: true
  verboseLevel: 1
  eyePos_m: [3.0, 9.5, 2.5]
  lookAt_m: [1.0, 5.0, 1.6]
  vup: [0.0, 0.0, 1.0]
  fov_deg: 70.0
  background: [1.0, 1.0, 1.0]
}

d2kSimulator: {
  verboseLevel: 1
  maxRealtime_s: 120.0
  simTimeout_s: 22.0
  startPaused: true
  dt_s: 0.03
  recordFrames: false
  animBaseName: /user/blah/hopperAnim
  newEvComponentSpec: true  # not read; the code asks for newComponentSpec
  numTaskParams: 0
  useDynamicSimulation: true
  gravity_m_per_s2: [0.0, 0.0, -3.68]
}

components: [
  {
    class: roverController2
    label: controller
    verboseLevel: 1
    enabled: true
    alwaysUpdate: true
    maxDt_s: 0.01
    # gainFilename: gains.dat
    driveKp: 8
    driveKv: 4
    driveKvi: 0.1  # rover.p also sets 0.2 before; the last value counts
    driveKat: 4
    driveKvt: 2
    driveMaxAcc_rad_per_s2: 6.28

    steeringKp: 40
    steeringKv: 10
    steeringKi: 10.0
    steeringKvt: 5.0
    steeringKat: 2.0
    steeringThresh_deg: 8.0
  }
  {
    class: terrainModel
    label: terrain
    verboseLevel: 0
    enabled: true
    kr: 0  # kr, muS, and muD are not read by any program
    kp: -2000
    muS: 0.6
    muD: 0.5
    tol_m: 0.008
    terrainFilename: randTerrain2
    defaultSoil: rockMaterial
  }
  {
    class: glDisplayHook
    label: masterDisplay
    startPaused: true
  }
  {
    class: roverSequencer
    sequenceFilename: roverCmds.dat
    verboseLevel: 1
  }
]

# terrainMaterial::readParams() does not read any of these yet.
sandyMaterial: {
  materialType: SOIL
  grainSize_m: 1e-6
  bulkDensity_kg_per_m3: 1000
  cohesion: 0.4  # the unit is not documented
  internalFriction_deg: 15.0
  gravity_m_per_s2: 9.8
  Nc: 0.0
  Nq: 3.5
  Ng: 1.0
}
rockMaterial: {
  materialType: ROCK
}
```

## Configurations

A file has `modules`, and `taskParams` if there are any. A module has

- `class`, and `context` if the class needs a component context
- `name`, optional and unique. It must be a string, so a name like `2` needs
  quotes.
- `params`: `(var 0.5 2 4 3)` becomes `{min: 0.5, max: 2, bits: 4, ival: 3}`.
  The names are those of the module's `getParamSpec()`, plus the unit.
- For parameters that select a component (`sel-motor`), `component` takes the
  place of `ival`: the name of a component in the module's context, or its
  index in the list. If the parameter depends on another component, like a
  gearbox on the motor, only the components that work with it count. An index
  past the end stands for the last component.
- `attachments`: `(const 2 (1 0 left (var 0 270 2 0)))` is connector 2 of this
  module, attached to connector 0 of module 1. An attachment to `nil` has no
  `to`, `side`, or `twist`. `module` is a name or a position, counted from 0.

`flag` is `const`, `commp`, or `subp`, and is left out for `var`. `taskParams`
is an array of parameters without names.

A file can also have several configurations: `configurations: [{modules: [...]},
{modules: [...]}]`. That is what the optimizer reads as embryos, and writes for a
population. It adds the `id`, the number of `instances`, and the `fitness` for
each metric (`raw`, `std`, and `adj`; `norm` and `inverse` are only there for
people to read). A database of modules for the optimizer is just an array
`modules`.

A name can select a component whose index does not fit in `bits`; the joints
below use entry 10 with 2 bits. The old files do this as well.

### Example: rocker2.l

```hjson
# rocker2.hjson
modules: [
  {
    name: base
    class: rockerBase
    params: {
      length_m: {min: 0.5, max: 2, bits: 4, ival: 3}
      width_m: {min: 0.2, max: 1.2, bits: 4, ival: 3}
      height_m: {min: 0.05, max: 0.5, bits: 4, ival: 3}
      thickness_m: {min: 0.001, max: 0.01, bits: 3, ival: 0}
      rocker-hloc: {min: 0, max: 0.9375, bits: 4, ival: 8}
      rocker-vloc: {min: 0, max: 0.9375, bits: 4, ival: 8}
      tube-diameter_m: {min: 0.01, max: 0.06, bits: 3, ival: 3}
      tube-thickness_m: {min: 0.001, max: 0.006, bits: 3, ival: 0}
      tube-length_m: {min: 0.01, max: 0.1, bits: 3, ival: 3}
    }
    attachments: [
      {
        flag: const
        connector: 2
        to: {module: "rocker", connector: 0}
        side: left
        twist_deg: {min: 0, max: 270, bits: 2, ival: 0}
      }
      {
        flag: const
        connector: 3
        to: {module: "rocker", connector: 0}
        side: right
        twist_deg: {min: 0, max: 270, bits: 2, ival: 0}
      }
    ]
  }
  {
    name: rocker
    class: virtualLink
    params: {}
    attachments: [
      {
        flag: const
        connector: 1
        to: {module: "tube", connector: 2}
        side: inherit
        twist_deg: {min: 0, max: 270, bits: 2, ival: 1}
      }
    ]
  }
  {
    name: tube
    class: rockerTube
    context: hollowTube
    params: {
      sel-material: {min: 0, max: 1, bits: 2, component: "7075 aluminum"}
      length_m: {min: 0.5, max: 2.0, bits: 4, ival: 4}
      diameter_m: {min: 0.01, max: 0.06, bits: 3, ival: 7}
      thickness_m: {min: 0.002, max: 0.006, bits: 3, ival: 0}
      connector-loc: {min: 0, max: 0.9375, bits: 4, ival: 8}
    }
    attachments: [
      {
        flag: const
        connector: 0
        to: {module: "steering", connector: 0}
        side: inherit
        twist_deg: {min: 0, max: 270, bits: 2, ival: 2}
      }
      {
        flag: const
        connector: 1
        to: {module: "steering", connector: 0}
        side: inherit
        twist_deg: {min: 0, max: 270, bits: 2, ival: 2}
      }
    ]
  }
  {
    name: steering
    class: rightAngleJoint2
    context: twoStage
    params: {
      sel-motor: {min: 0, max: 1, bits: 2, component: "maxonRE25.118755"}
      sel-gearbox: {min: 0, max: 1, bits: 2, component: "hds.csf-20-120"}
      sel-aux-gearbox: {min: 0, max: 1, bits: 2, component: "maxon16.118184"}
      sel-material: {min: 0, max: 1, bits: 2, component: "7075 aluminum"}
      out-diameter_m: {min: 0.05, max: 0.15, bits: 3, ival: 3}
      wall-thick_m: {min: 0.005, max: 0.015, bits: 3, ival: 0}
      length_m: {min: 0.05, max: 0.3, bits: 3, ival: 7}
      use-aux-stage: {min: 0, max: 1, bits: 1, ival: 1}
    }
    attachments: [
      {
        connector: 1
        to: {module: 4, connector: 0}  # by position
        side: left
        twist_deg: {min: 0, max: 270, bits: 2, ival: 0}
      }
    ]
  }
  {
    class: rightAngleJoint2
    context: twoStage
    params: {
      sel-motor: {min: 0, max: 1, bits: 2, component: 4}  # by index
      sel-gearbox: {min: 0, max: 1, bits: 2, component: 10}
      sel-aux-gearbox: {min: 0, max: 1, bits: 2, component: 0}
      sel-material: {min: 0, max: 1, bits: 2, component: 0}
      out-diameter_m: {min: 0.05, max: 0.15, bits: 3, ival: 0}
      wall-thick_m: {min: 0.005, max: 0.015, bits: 3, ival: 0}
      length_m: {min: 0.005, max: 1.0, bits: 3, ival: 0}
      use-aux-stage: {min: 0, max: 1, bits: 1, ival: 1}
    }
    attachments: [
      {
        connector: 1
        to: {module: "wheel", connector: 0}
        side: left
        twist_deg: {min: 0, max: 270, bits: 2, ival: 0}
      }
    ]
  }
  {
    name: wheel
    class: rubberWheel
    params: {
      radius_m: {min: 0.08, max: 0.2, bits: 4, ival: 12}
      width_m: {min: 0.08, max: 0.15, bits: 4, ival: 15}
      kp_N_per_m: {min: 100, max: 5000, bits: 4, ival: 15}
      kv_Ns_per_m: {min: 10, max: 500, bits: 4, ival: 12}
    }
    attachments: []
  }
]
```

## Component database

Everything is inside `componentDB`, so that a parameter file can include it
without a conflict with its own `components`.

- `components`: grouped by class, then by name. A name only has to be unique
  within its class (there is a motor and a gearbox called `empty`).
- `dependencies` (the second pair of braces) and `lists`: names, grouped by
  class. Every list in the current files has a single class. The order of a list
  matters where modules use an index into it.
- `contexts`: `parameter 0`, `parameter 1`, ... become an array with the name of
  the component list for each parameter.

| class | old and new names |
| --- | --- |
| `rotaryActuator`, `gearBox` | `l` `length_m`, `d` `diameter_m`, `m` `mass_kg` |
| `rotaryActuator` | `mt` `stallTorque_Nm`, `ct` `contTorque_Nm`, `v` `maxVel_rpm`, `I` `inertia_kgm2`, `i0` `noLoadCurrent_A`, `R` `resistance_Ohm`, `kt` `torqueConstant_Nm_per_A`, `ks` `speedConstant_rpm_per_V`, `g` `speedTorqueGradient_rpm_per_Nm` |
| `gearBox` | `mt` `maxTorque_Nm`, `ct` `contTorque_Nm`, `momt` `momTorque_Nm`, `nt` `nominalTorque_Nm`, `r` `ratio`, `e` `efficiency`, `v` `maxVel_rpm`, `I` `inertia_kgm2`, `dryFriction` `dryFriction_Nm`, `stiction` `stiction_Nm`, `viscousFriction` `viscousFriction_Nms_per_rad` |
| `linearActuator` | `stallForce_N`, `contForce_N`, `maxVel_m_per_s`, `noLoadCurrent_A`, `resistance_Ohm`, `forceConstant_N_per_A`, `speedConstant_m_per_s_per_V`, `speedForceGradient_m_per_s_per_N`, and the size and mass as above |
| `leadScrew` | `d` `diameter_m`, `k` `distPerAngle_m_per_rad` (or `lead_m`), `mpl` `massPerLength_kg_per_m`, `mf` `maxForce_N`, `e` `efficiency`, and optionally `bucklingConstant_Nm2` |
| `material` | `d` `density_kg_per_m3`, `e` `elasticModulus_Pa`, `g` `shearModulus_Pa`, `sy` `yieldStrength_Pa` (optional; without it, the material does not limit the load) |

### Example: part of componentDB

```hjson
# componentDB.hjson
componentDB: {
  components: {
    rotaryActuator: {
      # 48V, 10W
      servoMotor: {
        length_m: 0.02
        diameter_m: 0.02
        mass_kg: 0.05
        stallTorque_Nm: 1.0
        contTorque_Nm: 1.0
        maxVel_rpm: 5080
        inertia_kgm2: 1.02e-6
        noLoadCurrent_A: 0.00772
        resistance_Ohm: 31.9
        torqueConstant_Nm_per_A: 0.0897
        speedConstant_rpm_per_V: 106
        speedTorqueGradient_rpm_per_Nm: 37800
      }
      # 48V, 10W
      maxonRE25.118748: {
        length_m: 0.055
        diameter_m: 0.025
        mass_kg: 0.13
        stallTorque_Nm: 0.135
        contTorque_Nm: 0.029
        maxVel_rpm: 5080
        inertia_kgm2: 1.02e-6
        noLoadCurrent_A: 0.00772
        resistance_Ohm: 31.9
        torqueConstant_Nm_per_A: 0.0897
        speedConstant_rpm_per_V: 106
        speedTorqueGradient_rpm_per_Nm: 37800
      }
      # 48V, 20W
      maxonRE25.118755: {
        length_m: 0.055
        diameter_m: 0.025
        mass_kg: 0.13
        stallTorque_Nm: 0.262
        contTorque_Nm: 0.030
        maxVel_rpm: 10300
        inertia_kgm2: 1.01e-6
        noLoadCurrent_A: 0.0201
        resistance_Ohm: 8.03
        torqueConstant_Nm_per_A: 0.0438
        speedConstant_rpm_per_V: 218
        speedTorqueGradient_rpm_per_Nm: 39900
      }
    }
    gearBox: {
      servoGearhead: {
        length_m: 0.01
        diameter_m: 0.02
        mass_kg: 0.02
        maxTorque_Nm: 3.0
        contTorque_Nm: 3.0
        ratio: 5.4
        efficiency: 0.9
        maxVel_rpm: 6000.0
        dependencies: {rotaryActuator: ["servoMotor"]}
      }
      maxon26.110396: {
        length_m: 0.045
        diameter_m: 0.026
        mass_kg: 0.130
        maxTorque_Nm: 3.0
        contTorque_Nm: 1.8
        ratio: 81.2
        efficiency: 0.8
        maxVel_rpm: 5000.0
        dependencies: {
          rotaryActuator: [
            # 10W and 20W
            maxonRE25.118748
            maxonRE25.118755
          ]
        }
      }
    }
    material: {
      "7075 aluminum": {
        density_kg_per_m3: 2700
        elasticModulus_Pa: 71e9
        shearModulus_Pa: 26.2e9
        yieldStrength_Pa: 542e6
      }
    }
  }
  lists: {
    ServoMotors: {rotaryActuator: ["servoMotor"]}
    ServoGearheads: {gearBox: ["servoGearhead"]}
    materials: {material: ["7075 aluminum"]}
  }
  contexts: {
    servoJoint: [
      ServoMotors
      ServoGearheads
      materials
    ]
  }
}
```

## Converting old files

```
cd src/d2k/test/demo
../../../../scripts/to-hjson.py --db componentDB rover.p rocker2.l componentDB
```

This writes `rover.hjson`, `rocker2.cfg.hjson`, and `componentDB.hjson` next to
the old files. Configurations have the ending `.cfg.hjson`, since there often is
a parameter file with the same name, like `moonPatrol.p` and `moonPatrol.l`.
Names of old files inside the files are changed in the same way. Run it in the
directory where the program runs, or give that directory with `--root`, since
names of files in p-files are relative to it.

The script needs Python 3.8. It keeps comments, and reports everything that needs
attention:

- **Units and names** come from the tables in `scripts/hjson/units.py`. A
  variable that is not there is an error. The parameters of modules are in
  `scripts/hjson/modules.json`; use `--modules` for modules of your own.
- **Expressions.** `(3.0*TO_RAD)` becomes `_deg: 3.0`, and `(0.5*M_PI)` becomes
  90 with `_deg`, `_deg_per_s`, or `_deg_per_s2`. The definitions of `TO_RAD` and
  `M_PI` disappear. They say `M_PI = 3.1415`, so results change slightly.
- **Expressions with an integer**, such as `(90*TO_RAD)` in
  `p/manip/manip-eval.p`, get the intended value. The old parser returned an
  arbitrary one.
- **Variables that are set twice**, like `driveKvi` in `rover.p`: the last one
  counts, as before.
- **Enums**: the list in the p-file has to be the same as in the program.
- **Sections named like a variable** get `Section` at the end of the name.
- **Component indices** become names with `--db`. If an index is past the end of
  the list, this is the last component, which is what the programs use.
- **`componentDBFilename`** becomes an include.
- **Old component formats** (`evComponent0`, or `evComponent_0 = "path"` with a
  section `path_0`) become `components`.
- **`checkSelfCollisions`** was ignored if it was an enum, so it becomes `false`.
- **Counts** like `numMetrics` are left out, unless they are smaller than the
  array. Then only that many are used.

Configurations that the programs cannot read any more, for example because a
module has more parameters now, are errors.
