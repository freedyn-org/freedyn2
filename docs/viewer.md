# The viewer

```sh
freedyn2 view model.fd2                    # simulate and show; again after every save
freedyn2 view model.fd2 result.csv         # show these results
freedyn2 view model.fd2 --no-run           # the model at t = 0
freedyn2 view model.fd2 -- --end-time 2    # options for the solver after --
freedyn2 view model.fd2 --export page.html # one HTML file to pass on (no server needed)
```

The viewer is a page in your browser, served on `http://127.0.0.1:8765/` (`--port`). It works
offline. Every save of the model file – by you, in any editor, or by an assistant – rebuilds
and simulates again; an invalid model is reported over the last valid one, so you can keep
editing with the viewer open.

![The viewer](img/viewer.png)

## The app

```sh
freedyn2-gui                  # the start page (on Windows: the freedyn2 shortcut, no console)
freedyn2-gui model.fds        # open a model (also: a double click on a model file)
freedyn2 gui [model ...]      # the same from a console; --browser: in the web browser
```

`freedyn2-gui` is freedyn2 as a desktop program around the same viewer. With
[pywebview](https://pywebview.flowrl.com/) (`pip install "freedyn2[gui]"`; WebView2 on
Windows, GTK or Qt on Linux) the start page and every opened model get a window of their own,
titled *freedyn2*; without it, or with `--browser`, they open in the default web
browser. Closing the last window ends the program (in the browser: *Quit* on the start page, or
a few minutes after the last tab was closed).

![The start page](img/app-start.png)

The **start page** offers:

- **Open a model**: a `.fd2` or legacy `.fds` file, with the file dialog of the system (app
  window), or by its path, or dropped onto the page (browser; a dropped file is opened as a
  copy, so files it reads – meshes, roads – must be given with absolute paths).
- **New model**: an empty model file of the name you give, in the folder of the examples,
  opened in the viewer with its editor, which starts it as a pendulum to change (a file that
  exists already is kept: open it instead).
- **Recent models**, the newest first (kept in the per-user data folder, `recent.json`).
- **Examples**: a click copies the example, with the files it reads, into a folder you choose
  (default `Documents\freedyn2`; files already there are kept) and opens your copy.
- **Documentation**: links to this site.

Only one app runs per user: a second start – a double click on another model file – hands the
file to the running app, which opens it in a new window. The app writes its log to
`freedyn2.log` in the per-user log folder (Windows `%LOCALAPPDATA%\freedyn2\logs`, Linux
`~/.local/share/freedyn2/logs`); errors are shown on the page and in a dialog. Each model
window is the viewer described below, unchanged; it simulates again on every save of the file,
as `freedyn2 view` does.

### Update notice

At start the app asks GitHub, at most once a day and in the background, whether a newer
release is out. If so, the start page and the viewer windows show a small notice *freedyn2
X.Y.Z is available* with a link to the
[release page](https://github.com/freedyn-org/freedyn2/releases/latest). Nothing is downloaded
or installed; without a network nothing is shown. `freedyn2 update-check` asks right away and
prints the answer.

To turn the check off, set `"update_check": false` in `config.json` of the per-user settings
folder (Windows `%APPDATA%\freedyn2`, Linux `~/.config/freedyn2`), or the environment
variable `FREEDYN2_NO_UPDATE_CHECK=1`.

## 3D view and timeline

- Drag to rotate, right-drag to pan, wheel to zoom; *fit view*; *follow* a body (a model that
  drives away is followed by itself).
- Space plays, the arrow keys step, the speed menu slows down or speeds up.
- Bodies are drawn with their [shapes](reference/bodies.md#shapes), or as the box of their
  mass and inertia if they have none; joints, springs, bushings and tire contacts are marked,
  contacts with their spheres and planes (stronger while the bodies touch).
  *View* shows body frames, traces, **force arrows** (forces red, torques purple, scaled to
  the largest of the run) and the reference run.
- **Click an element** to inspect it: its data, its result channels (click to plot), its
  findings and its YAML text with the line in the model file. What it is connected to stays,
  the rest fades.
- **Flexible bodies** deform: their STL shapes (or, for a Nastran FE model without one, the
  surface of the mesh) move with the modal coordinates of the run. *deformation* magnifies the
  deformation (1: true size); magnified, only the deformation relative to the rigid motion
  that fits it best is scaled, so the body stays where it is. Eigenmodes show the deformation
  too. *spiders of flexible bodies* shows the RBE2 / RBE3 spiders of their interfaces (RBE2 in
  the joint colour, RBE3 in the point colour); a click on one inspects the joint or force at it.
  For a body meshed from its STL the inspector changes the spider (radius, RBE2 or RBE3) or
  makes it automatic again: an entry in `flex.interfaces` of the model file, meshed and reduced
  again.
  The mode shapes come from the own FE reduction; an MTX file gives them only at its nodes
  (with a few interface nodes, the body is drawn rigid).

## Edit the model

A click on the model name in the header (or the key **E**) opens the model file in an editor
beside the 3D view; so does a click on the YAML text in the inspector (at that element) or on an
error. The editor remembers whether it was open.

- **Ctrl+S** saves and simulates, as a save in any other editor would. Unsaved changes are
  marked in the editor's header.
- **Completion** while typing, or with Ctrl+Space: the keys an element can have (required ones
  first, those already there left out), the values of a key (`type: rev` → `revolute`), the
  bodies, points, frames, measures and parameters of the file where they fit (`body1:`,
  `point1:`, `orientation:`, `=` in a formula), the parameters, measures and functions in force
  expressions.
- **Templates** instead of menus: under `bodies:`, `joints:` or `forces:`, start typing a new
  name, e.g. `rev` or `spring`, and pick *revolute joint* or *spring-damper*; Tab goes from one
  field to the next. An empty model file is a new model, not an error: the viewer says so and
  opens the editor, which starts it as a pendulum named after the file; Ctrl+S saves and
  simulates it.
- **Errors while typing**, at their lines: YAML syntax, the schema (unknown keys, missing ones,
  wrong values) and the model rules (an unknown body); after a save, the findings of the
  checks at their elements. Hovering a key shows what it means and the values it takes.
- **F2 renames** the element under the cursor (on its name or on a reference to it) and every
  reference to it, as [`freedyn2 rename`](cli.md#rename) does: only where the name stands,
  comments stay. It is one change of the text: Ctrl+Z undoes it, Ctrl+S saves it.
- **Renamed by hand:** change the name of an element with an [id](reference/model-file.md#ids)
  (an imported one) and the editor sees by the id that it is the same element; it offers to
  update the references that still have the old name. A file renamed like that in another
  editor: the header offers the same (*Update*).
- **Linked to the 3D view:** the element under the cursor is selected in the 3D view and the
  inspector; an element clicked in the 3D view is shown in the editor.
- When the file is changed elsewhere (the assistant, another editor), the editor loads it again,
  or, with unsaved changes, asks whether to load it or to keep yours. A legacy `.fds` file is
  shown read-only; `freedyn2 convert` makes a YAML model file of it.

![The editor beside the 3D view](img/viewer-editor.png)

## Plots

Below the 3D view (drag the border to resize, ⤢ for large plots):

- **over time**: all plots share the time axis. Wheel zooms, dragging zooms to a range,
  shift+drag pans, double click resets. The values of every channel under the mouse; a click
  sets the time of the animation. Channels of very different size get their own lanes.
- **x-y**: a channel over another (toe over wheel travel), with a marker at the current time.
- **spectrum**: the amplitude spectrum of the visible time range, with its peak.
- **A|B cursors**: values at A and B, the difference, Δt and 1/Δt, min, max, mean and rms
  between them.
- **ƒ formula**: channels from formulas, e.g. `v_kmh = hypot(chassis1.Rdot_x, chassis1.Rdot_y) * 3.6`
  or `a = der(body.Rdot_z)`. Functions: sin, cos, tan, asin, acos, atan, atan2, sqrt, abs, exp,
  log, log10, min, max, hypot, sign, deg, rad, der (time derivative: central differences of the
  output samples, so it depends on `output_step` and smooths peaks), int (time integral:
  trapezoids). The raw accelerations are channels of their own: `Rddot_*` of the bodies and
  [sensors](reference/sensors.md).
- **+ page**: plots in pages. The plots of a page share its height; the other pages are tabs
  above the plots (double click: rename, drag: move, a channel dragged onto a tab opens that
  page). Keep a page per topic, e.g. *wheel loads*, *steering*, *K&C*.
- **PNG** and **CSV** export of the plots of the page shown (CSV: the visible time range).
  Pages, plots and formulas are saved next to the model as `<model>.view.json`: they are there
  again after a restart and for everyone who opens the model (commit the file to share them).

Add channels by clicking them in the list (to the active plot, marked at its left edge) or by
dragging them onto a plot.

## Checks

The *Checks* panel lists what `freedyn2 check` finds: errors (inertia no body has, springs of
length zero, non-finite results), likely slips (units, a joint far from its bodies, redundant
constraints, a tire in the air, parameters no expression uses) and what you should know
(degrees of freedom, bodies not connected to the ground, bodies not at rest at the start),
and the references of the model's `checks` section, passed or failed. Click a finding to
select the element. See [Checks and references](reference/checks.md).

## Is the result current?

The header shows whether the results belong to what is set:

| | |
|---|---|
| 🟢 **up to date** | the results are those of the values shown |
| 🟠 **N changes not computed** | values were changed: the 3D view and the curves fade. **Compute ⏎** or Enter computes, *discard* goes back |
| ▮ **computing N %** | the new curves grow over the faded ones while the simulation runs (in the cursor color: something is live) |
| 🔴 **error** | the message, over the last good results |

When to compute is set in *Tune*: **adaptive** (by itself when the last run took less than
1.5 s, else on Enter), **always**, or **on Enter**. A new computation stops the one still
running.

At the right of the header, **agent: *name*▮** says that an assistant opened this viewer over
MCP (tool `view` of `freedyn2 mcp`, *name* as the assistant reports itself): its notes reach the
assistant directly, and the cursor takes the cursor color. **no agent** for `freedyn2 view` and
the app; an assistant working in the repository still finds the notes next to the model file.

## Tune

The model's `parameters` get sliders; any other number joins them with a click on it in the
inspector (*tune: mass stiffness point1.z …*). Fields written as formulas (`stiffness:
=k_spring`) link to their parameters. Parameters no expression uses are greyed out.

Tuned values are **not written into the model file**: the server keeps them (until *reset
all*) and applies them to every rebuild. Take them over by editing the file, or send them to
the assistant (*→ assistant*).

Next to each slider: ↺ back to the file's value, **⌁** root locus, **≋** fan.

## Runs

Every simulation is a run in the strip above the plots, labelled with what differs from the
model file (tuned values, *file v2* after an edit). Click a run to show it dashed in the
plots; ☆ makes it the **reference** (grey bodies in 3D, dashed curves, the base of **Δ
reference**: every run minus the reference); ⟲ takes its values back into Tune; × removes it.

The strip shows the current run, the reference, the runs shown, kept or named and the newest.
**≡ all runs** opens the run table: every run with its tuned values as columns (empty: as in
the model file), sorted by a click on a column, so the runs of a study line up by their values.
In the table a run gets a **name** (shown in the strip instead of its values) and **keep**: the
viewer keeps the last 20 runs and drops the oldest, but never the reference and the runs
kept. **show none** hides all other runs in the plots, **remove the others** removes every run
that is neither current, reference, kept nor shown.

Kept and named runs are saved next to the model in `<model>.runs/` and are there again after a
restart, with their names and the reference; the other runs last for the session. Each run is
one `run_<id>.npz` (NumPy: one array per channel, the full precision, about a third of the
CSV; `numpy.load("car.runs/run_3.npz")["chassis.R_x"]`) and `index.json` holds the names and
tuned values. The folder ignores itself in git (`.gitignore`). Unticking *keep* or × deletes
the run's file.

Runs are compared by the names of their channels, so they stay comparable when the model
changes between them (a new body, another joint): a channel a run does not have, e.g. that of a
body added later, is drawn for the runs that have it and left out for the others (also in
*Δ reference*, where it is shown as it is); bodies missing in the reference run get no grey
copy. A renamed element is a new channel.

![Two runs: the reference dashed](img/runs-reference.png)

## Fan and key figures

**≋** at a slider simulates seven values over its range at once, in parallel: a fan of curves
in the time plots, blue for the first value, red for the last; a card in the run strip
(progress, show/hide, ×). **+ key figure** adds a plot of a key figure – max, min, max |x|,
peak-peak, mean, rms, final – of the channels over the swept value, taken over the visible
time range: zoom to an event to get its key figures.

## Fit and optimal control

*Fit & optimal control* (right, below Tune) matches the **plotted channels** of the page to a
**target**: the reference run (☆ in the run strip) or a measurement file, a CSV with the column
`t` and columns named as the channels (its path relative to the model file). Each channel counts
relative to its mean square, so channels of other units weigh alike. The gradients come from the
discrete adjoint (`freedyn2_adjoint`): one run forward and one backward per iteration, however
many values are varied. Everything starts from the values in Tune.

- **∂ sensitivities**: a bar per value in Tune, the change of the cost for +1 % of the value
  (right: the deviation grows; square-root scale, the number in the tooltip). One computation
  for all values: which numbers the plotted curves depend on.
- **fit**: the ticked values, within their bounds (default a tenth to ten times the value of the
  model file), that bring the channels to the target. The cost over the iterations is drawn as
  it falls; the result is a run *fit* in the run strip with the fitted values as its tuned values,
  and **→ Tune** takes them into Tune (the model file stays as it is).
- **optimize** (optimal control): the ticked runtime inputs of the model (`inputs`) over time,
  linear between *points* grid points over the run, within their bounds. With an **end** channel
  and value the cost ends where that channel first crosses the value (a finish line), and the
  **time weight** counts that time: time-optimal control; untick *match the target* for a cost of
  the time alone. The result is a run *optimal control* driven by the inputs found.

A target sampled more coarsely than the time step (a reference run with the model's output step)
is interpolated linearly: the fit reproduces the interpolated curve. For the gradients, the
methods and their limits: [Python API, Parameter identification](python-api.md#parameter-identification).

## Eigenmodes and root locus

*Eigenmodes* linearizes the model about the state at the current time and lists frequencies
and damping ratios; click a mode to animate it. This is meaningful in an equilibrium or a
steady motion (straight running, a steady turn). With **live**, the eigenvalues follow the
sliders at once, before simulating – about the positions and velocities of the current run,
with the constraint forces of the changed model.

**⌁** at a slider computes the eigenvalues for eleven values over its range: the **root
locus**, real part over frequency, coloured by the value, with lines of equal damping ratio.

## Notes to the assistant

*Notes to the assistant* takes a text; the time, the selected element, the plotted channels,
the tuned values, the eigenmode shown and (optionally) a picture of the view go with it. Notes
are files next to the model (`<model>.notes/`); the assistant reads them with the MCP tool
`notes`, answers with `answer_note`, and the answer appears under your note.

## Report and export

**Report** writes one HTML file with the view, the plots, the checks, the tuned values, the
eigenmodes and the notes – print it to PDF from the browser. `freedyn2 view --export page.html`
writes the whole viewer with the model and its results into one HTML file that anyone can
open without freedyn2 (the [examples](examples.md) on this site are such files).
