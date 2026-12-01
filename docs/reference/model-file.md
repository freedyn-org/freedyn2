# The model file

A model is one YAML file with the extension `.fd2` (`pendulum.fd2`). It names the model, lists
bodies, joints and forces, and says how long and with which step to simulate. Everything else is
optional.

The extension tells model files from other YAML files (configurations, data) and opens them in
freedyn2 with a double click. The content is plain YAML: for syntax highlighting in another editor,
map `.fd2` to YAML (VS Code: `"files.associations": {"*.fd2": "yaml"}`; GitHub: `*.fd2
linguist-language=YAML` in `.gitattributes`). Model files of the release candidates before 0.1.0
end in `.yaml` or `.yml`: freedyn2 still reads and edits them; renamed to `.fd2`, they are the same
model.

```yaml
model: oscillator             # the name of the model (results: oscillator.csv)
gravity: [0, 0, -9.81]
parameters: {k: 200.0, d: 4.0}
bodies:
  mass:
    mass: 1.0
    inertia: [0.01, 0.01, 0.01]
    position: [0, 0, -0.5]
joints:
  slider: {type: prismatic, body1: mass, location: [0, 0, -0.5]}
forces:
  spring:
    type: spring_damper
    body1: mass
    point2: [0, 0, 0]          # on the ground
    stiffness: =k
    damping: =d
solver: {type: HHT, end_time: 2.0, step: 0.001, output_step: 0.01}
```

## Sections

<!-- keys: model -->

## Conventions

- **Units are SI**: m, kg, s, N, rad. The checks warn when gravity, lengths or masses look like
  another unit system.
- **Everything is given globally at t = 0**: the positions of bodies (their centers of mass),
  joint locations and frames, the points of springs and forces, the shapes. freedyn2 computes
  where each sits on its body. You never write a point in a body frame. Points used more than
  once get a name: [hardpoints and frames](hardpoints.md).
- **The ground** is the fixed frame; it is named `ground` where a body is expected (`body2`
  of a joint or spring defaults to it).
- **Names** of bodies, joints, forces, measures, parameters, inputs and splines are identifiers
  (letters, digits, `_`); they are the prefixes of the result channels (`rod.R_z`).

## Ids

Names are for people: the model refers to an element by its name (`body1: rod`). An element can
also carry an **id**, its stable identity for tools:

```yaml
bodies:
  upper_arm:
    id: onshape:MqRDHdI8Ht5vR9KbS/MLzm6Pj1fYoxiC1T6
    mass: 1.39
    ...
```

- The id is optional and has no effect on the simulation. It is unique in the model: letters,
  digits and `_ . : / + = -`, starting with a letter or digit.
- Bodies, joints, forces, measures, sensors, drivers, splines, frames and shapes have the key
  `id`. Parameters, inputs, outputs and points are a bare value; for an id they take the long
  form `{value: ..., id: ...}`, which means the same as the value alone:

  ```yaml
  parameters:
    k: {value: 5000, id: fds:parameter:3}       # the same as k: 5000
  points:
    pivot: {value: [0, 0, 0], id: onshape:connector:M2}
    tip: {from: pivot, offset: [1, 0, 0], id: my:tip}   # the other forms of a point: id beside
  outputs:
    angle: {value: phi * 180 / pi, id: my:angle}
  ```
- The importers write it: `onshape:...` ([Coming from Onshape](../from-onshape.md)), `fds:body:1`
  for the `BodyID` of a legacy model. The re-import finds an element by its id, so an element
  keeps its name in freedyn2 whatever it is called in the CAD system, and a renamed element
  keeps its id.

## Orientations

Orientations – of bodies (their principal axes), joint frames, bushing frames, shapes – are
unit quaternions `[θ0, θ1, θ2, θ3]` (Euler parameters, θ0 the scalar part), in global
components. They are normalized when read. The ones you need most:

| orientation | quaternion |
|---|---|
| identity (frame axes = global axes) | `[1, 0, 0, 0]` |
| z axis → global y (a hinge about y) | `[0.7071068, -0.7071068, 0, 0]` |
| z axis → global x | `[0.7071068, 0, 0.7071068, 0]` |
| 90° about z | `[0.7071068, 0, 0, 0.7071068]` |
| angle φ about a unit axis *n* | `[cos(φ/2), n_x sin(φ/2), n_y sin(φ/2), n_z sin(φ/2)]` |

With [formulas](#parameters-and-formulas) the last row can be written directly, e.g.
`orientation: [=cos(phi / 2), 0, 0, =sin(phi / 2)]` with a parameter `phi`.

## Parameters and formulas

`parameters` are named numbers. **Every number of the model may be a formula** of them,
written with `=` as in a spreadsheet – no quotes needed in YAML:

```yaml
parameters: {k_front: 30000, k_rear: =0.8 * k_front, h_mount: 0.55}
forces:
  susp_fl:
    type: spring_damper
    stiffness: =k_front
    point2: [2.6, 0.8, =h_mount]
```

- Formulas use the syntax of the [force expressions](measures.md#expressions): `+ - * / ^`,
  parentheses, `sqrt`, `sin`, `cos`, `exp`, `min`, `max`, `pi`, …, with the parameters as names.
- A parameter may be a formula of other parameters; the order does not matter, a cycle is
  reported.
- A formula is a **number fixed when the model is read** – not a function of time. Laws in
  time and state are force expressions, written without `=`.
- Parameters are used in force expressions and drivers by name (`force: -k * z`).
- In the viewer every parameter is a slider; everything written as a formula of it follows.

!!! warning "`#` starts a comment"
    `stiffness: #k` is an empty value in YAML. Formulas start with `=`; the error message
    says so if you slip.

## Runtime inputs

`inputs` are named numbers that the program running the model may change **between two
steps**: a rider's steering torque, a throttle position, a brake pressure, a set point coming
from outside. They are used in force expressions and driver motions by name, like parameters;
their value in the model file is the default.

```yaml
inputs: {T_steer: 0.0, p_brake: 0.0}
forces:
  rider_steering:
    type: expression_torque
    body1: front_frame
    body2: rear_frame
    axis: [-0.407, 0, 0.914]
    frame: body
    torque: T_steer - c_steer * steer_rate
```

- An input is **constant inside a step**, also inside its Newton iterations; the derivatives
  of the laws are exact for every value. A step in an input is a step in the force, so the
  response is first order in the step size around it; in an [FMU](../fmu.md) the inputs change
  at the communication points only, where the integrator restarts, and it stays second order.
- The runtime sets them with `fd::System::set_input` (C++,
  [architecture](../architecture.md#runtime-inputs)); `freedyn2 run` with `--input NAME=VALUE`
  (a constant) or `--inputs FILE.csv` (over time, [command line](../cli.md#runtime-options)).
- Inputs are not allowed in formulas: a formula is fixed when the model is read.
- Names must differ from the parameters and measures. An input no law uses can be set, it has
  no effect.

## Data files

Spline tables, `.tir` tire files, OpenCRG roads, meshes and reference curves are given as paths
relative to the model file.
