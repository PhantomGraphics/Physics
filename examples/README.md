# Phantom::Physics Headless Examples

These examples demonstrate fluid simulation without a window or GPU. They
link only `PhysicsCore` and are the easiest entry point to the module.

| Example | Description | Main APIs |
|---|---|---|
| `01_dam_break.cpp` | WCSPH dam break exported as PLY | `WCSPHFluid`, `WCSPHSolver` |
| `02_faucet.cpp` | Faucet with emitter and outflow | Emitter and outflow APIs |
| `03_solver_interface.cpp` | One scene with WCSPH and PBSPH | `ISPHSolver` |
| `stable_fluids.cpp` | Closed-box smoke on a 2D MAC grid with deterministic replay | `StableFluidsSolver` |
| `stable_fluids_3d.cpp` | Closed-box smoke on a 32³ MAC grid with XY slice export | `StableFluidsSolver3d` |

## Build and run

Use C++20, CMake 3.20+, and Ninja. The examples build without Vulkan.

```powershell
cmake -S Physics -B Physics/build_examples -DCMAKE_BUILD_TYPE=Release
cmake --build Physics/build_examples

./Physics/build_examples/examples/sph_example_01_dam_break.exe [output-directory]
./Physics/build_examples/examples/sph_example_02_faucet.exe [output-directory]
./Physics/build_examples/examples/sph_example_03_solver_interface.exe
./Physics/build_examples/examples/stable_fluids_example.exe [--red-black]
./Physics/build_examples/examples/stable_fluids_3d_example.exe [slice.pgm]
```

Alternatively, configure `Physics/examples` directly. Use
`-DPHYSICS_BUILD_EXAMPLES=OFF` to omit examples or `--target` to build one.
Release builds are strongly recommended.

The first two programs write binary little-endian PLY position sequences,
which can be opened in Blender, MeshLab, CloudCompare, Houdini, or Open3D.

The StableFluids example runs a 128 × 128 grid in a 1 m square with a fixed
1/60 s step. It injects smoke and acceleration for 120 steps and runs to step
600. It reports integrated smoke and peak concentration separately, along
with minimum concentration, maximum backtrace distance in cells, projection
statistics, mean projection time per step across both runs, and same-build
replay equality. Run with `--red-black` to compare red-black Gauss–Seidel
with the default preconditioned conjugate gradient at the same tolerances.

## SPH programming model

Fluids own particle data and parameters; solvers retain non-owning pointers,
so every fluid must outlive its solver.

```cpp
WCSPHFluid fluid;
WCSPHSolver solver;
solver.add(&fluid);
fluid.updateEmitters(dt);
solver.simulate(dt, maxIterations);
fluid.removeOutflowParticles();
```

`WCSPHSolver`, `DFSPHSolver`, and `PBSPHSolver` implement `ISPHSolver`.
Start with WCSPH. PBSPH is stable with tuned small-scale stiffness; DFSPH is
more sensitive to adaptive-substep parameters. Inspect `PhysicsTest/` and
`PhysicsView/scenarios/` for further validated examples.

## FLIP liquid example

`flip_dam_break_3d_example [output.ply]` runs the CPU `FlipSolver3d` on a
32³ MAC grid for 30 output steps. The initial water block occupies only part
of the depth of the box. The example writes the final particle positions as
an ASCII PLY point cloud and prints the particle count, mass, and liquid-cell
divergence RMS. The default output is `flip_dam_break_3d.ply`.

Run `flip_dam_break_example` for the 2D free-surface liquid comparison. It
checks five seconds of still water at each resolution, then writes 300 output
steps of CSV per resolution and blend ratio to stdout. The six dam-break
runs use 64 x 32 and 128 x 64 cells, with ratios 0 (PIC), 0.95, and 1 (FLIP).
Timing summaries and any failures go to stderr.

Open **Window > FLIP** in PhysicsView to select a scene and grid, adjust the
blend ratio, and inspect particles, occupied cells, pressure impulse, or MAC
face velocities. Reset before playing again to compare the same seed.
