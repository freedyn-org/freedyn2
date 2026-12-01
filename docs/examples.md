# Examples

Every example comes with freedyn2: `freedyn2 examples` lists them, `freedyn2 examples NAME`
copies one into the current directory, `freedyn2 view NAME.fd2` opens it.

The viewers on this page are the real viewer, exported with `freedyn2 view --export`: drag to
rotate, space to play, click a channel to plot it. They run in your browser without freedyn2
(tuning and the other server functions need `freedyn2 view`).

## Quarter car over a bump

The model of the [tutorial](tutorial.md): a quarter of a car body on its suspension, a wheel
on a tire spring, a cosine bump at 10 m/s. Parameters for every spring and damper.

<iframe src="LIVE/quarter_car.html" width="100%" height="620" loading="lazy" style="border:1px solid #8884;border-radius:6px"></iframe>

`freedyn2 examples quarter_car`

## A car on an OpenCRG road

The car of the [OpenCRG tutorial](tutorial-crg.md): built from hardpoints, built-in tires on an
OpenCRG test track with a speed bump, washboard, a pothole under the left wheels and banking;
a speed controller and a sensor at the driver's head.

<iframe src="LIVE/car_on_crg.html" width="100%" height="620" loading="lazy" style="border:1px solid #8884;border-radius:6px"></iframe>

`freedyn2 examples car_on_crg`

## Double-wishbone suspension

A front suspension on a rig, built from [hardpoints](reference/hardpoints.md): control arms,
wheel carrier, tie rod and wheel, a coil-over on the lower arm, a tire spring on a road with a
bump. Tick *hardpoints* under View to see the named points; a sensor at the wheel center
gives the vertical acceleration from the solver.

<iframe src="LIVE/double_wishbone.html" width="100%" height="620" loading="lazy" style="border:1px solid #8884;border-radius:6px"></iframe>

`freedyn2 examples double_wishbone`

## Double pendulum

Two rods on hinges, released from the horizontal – chaotic: tiny changes of the start make a
different motion after a few seconds (try it: change a mass in the file with the viewer open).

<iframe src="LIVE/double_pendulum.html" width="100%" height="620" loading="lazy" style="border:1px solid #8884;border-radius:6px"></iframe>

`freedyn2 examples double_pendulum`

## Dzhanibekov effect

A free body spinning about its middle principal axis flips over and over – the intermediate
axis theorem. A test of the integrator: energy and angular momentum stay constant.

<iframe src="LIVE/dzhanibekov.html" width="100%" height="620" loading="lazy" style="border:1px solid #8884;border-radius:6px"></iframe>

`freedyn2 examples dzhanibekov`

## Elastic pendulum

A body hung on a spring at a point off its center of mass, started sideways, without damping:
a 3D motion that exchanges energy between swinging, bouncing and turning.

<iframe src="LIVE/spring_pendulum.html" width="100%" height="620" loading="lazy" style="border:1px solid #8884;border-radius:6px"></iframe>

`freedyn2 examples spring_pendulum`

## Driven rotor

A rotor driven at a constant speed (a driver on an angle), and a flywheel coupled to it by a
torsion spring: the flywheel oscillates about the rotor's motion.

<iframe src="LIVE/driven_rotor.html" width="100%" height="620" loading="lazy" style="border:1px solid #8884;border-radius:6px"></iframe>

`freedyn2 examples driven_rotor`

## Parallelogram linkage

Four revolute joints in a planar loop, released with the cranks at 45 degrees. In space such a
loop is overconstrained: three of its constraints repeat the others. The run finds and names
them at the start and moves on with the rest ([the initial state](reference/solver.md#the-initial-state));
with `statics: true` it starts hanging still in its equilibrium instead.

<iframe src="LIVE/parallelogram.html" width="100%" height="620" loading="lazy" style="border:1px solid #8884;border-radius:6px"></iframe>

`freedyn2 examples parallelogram`

## Bouncing ball

A ball dropped on the floor with a sideways throw and backspin: a [contact](reference/forces.md#contact)
with damping and friction. At the first impact the friction reverses the spin and the ball leaves
rolling; every bounce loses a part of the energy. The runtime locates each impact.

<iframe src="LIVE/bouncing_ball.html" width="100%" height="620" loading="lazy" style="border:1px solid #8884;border-radius:6px"></iframe>

`freedyn2 examples bouncing_ball`

## Flexible pendulum

A steel rod, 1 m long and 5 mm in radius, falls from horizontal on a hinge, swings and bends:
a [flexible body](reference/bodies.md#flexible-bodies) from a Nastran FE model of 20 beam
elements (`data/flex_rod.bdf`), which freedyn2 reduces itself (Craig-Bampton, the hinge and the
free end as interface nodes, 6 more modes; first bending at 46 Hz). The joint sits at a node of
the FE model (`node: 1`). The reduction is kept in `cms/` next to the model, so later runs start
at once. The minimal form of a flexible body:

```yaml
bodies:
  rod:
    flex: {fem: data/flex_rod.bdf, interfaces: [1, 21], modes: 6, damping: 0.02}
joints:
  hinge: {type: revolute, body1: rod, node: 1, orientation: [0.7071, -0.7071, 0, 0]}
```

<iframe src="LIVE/flex_pendulum.html" width="100%" height="620" loading="lazy" style="border:1px solid #8884;border-radius:6px"></iframe>

`freedyn2 examples flex_pendulum`

## Rigid to flex: a bar from its STL

A steel bar, 300 x 30 x 10 mm, hung on a hinge at its end face: the same model as a rigid body,
plus one line `flex: {material: steel, mesh_size: 0.006}`. freedyn2 meshes the STL with
tetrahedra (Netgen, `pip install "freedyn2[fem]"`), puts a spider on the end face for the hinge
and reduces the mesh (Craig-Bampton, 6 modes; in about 3 s, kept in `cms/`). Mass and inertia
then come from the mesh; the viewer draws the deformed surface (*deformation* magnifies it).

```yaml
bodies:
  bar:
    mass: 0.7065
    inertia: [5.89e-5, 5.305e-3, 5.352e-3]
    position: [0.15, 0, 0]
    shapes: [{type: mesh, file: data/flex_bar.stl, position: [0, 0, 0]}]  # STL in global coordinates
    flex: {material: steel, mesh_size: 0.006, modes: 6, damping: 0.02}
joints:
  hinge: {type: revolute, body1: bar, location: [0, 0, 0], orientation: [0.7071, -0.7071, 0, 0]}
```

<iframe src="LIVE/flex_bar.html" width="100%" height="620" loading="lazy" style="border:1px solid #8884;border-radius:6px"></iframe>

`freedyn2 examples flex_bar`

## More

`freedyn2 examples` lists the others: the pendulum of [Getting started](getting-started.md),
oscillators, a torsion pendulum, a bushing mount, a spline spring, a free body, constant loads
on a free body, two free bodies under internal forces, a winding spring, an oscillator and a
driven cart moved by runtime inputs (`input_oscillator`), an overhead crane whose cart force
and rope force are the controls of an [optimal control](python-api.md#optimal-control) problem
(`overhead_crane`). In the repository:
`examples/scaling/` (the legacy comparison car), `examples/compare/` (legacy `.fds` models).
