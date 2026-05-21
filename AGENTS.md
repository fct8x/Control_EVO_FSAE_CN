# AGENTS.md

MATLAB/Simulink R2026a + CarSim 2024 FSAE DYC vehicle control project. No traditional build/lint/typecheck toolchain; no CI.

## Critical path setup

MATLAB path must include these before using any DYC functions:

```matlab
repo = '<path to this repo>';
addpath(fullfile(repo, 'control_EVO'));
addpath(fullfile(repo, 'control_EVO', 'tire_modeling'));
addpath(fullfile(repo, 'control_EVO', 'round9_pacejka_engineering_package', 'matlab'));
```

CarSim solver path (machine-dependent):
```matlab
addpath('<CarSim install>\Programs\solvers\Matlab');
```

## Key files to read first

| File | Why |
|---|---|
| `docs/control_evo_technical_design.md` | All formulas, architecture, control chain |
| `DYC_设计流程说明.md` | Design rationale, PID-vs-MPC strategy, project roadmap |
| `control_EVO/DYC_vehicle_params.m` | Single source of truth for all vehicle parameters (m, Iz, lf, lr, etc.) |

## Entrypoints

- **Main model**: `control_EVO/DYC_1_9_test.slx` — CarSim S-Function (`vs_sf`) ↔ `EVO_Control_System` closed loop
- **DIL model**: `control_EVO/DIL_26_5_1.slx` — Driver-in-the-Loop (uses `vs_sfv` for live video, not `vs_sf`)
- **DIL compat models**: `DIL_26_5_1_2025b.slx`, `DIL_26_5_1_2023b.slx`, `DIL_26_5_1_2020a.slx`

Topology: `CarSim S-Function.y1 → EVO_Control_System.sensor` / `EVO_Control_System.T → CarSim S-Function.u1`

## Tests

Run with:
```matlab
results = runtests(fullfile(repo, 'control_EVO', 'tire_modeling', 'tests'));
results = runtests(fullfile(repo, 'control_EVO', 'optimization', 'tests'));
results = runtests(fullfile(repo, 'control_EVO', 'round9_pacejka_engineering_package', 'tests'));
```

Tests are MATLAB unit tests. No test runner config (mocha, pytest, etc.). Tests cover: tire lookups, torque distribution (QP + load transfer), PID optimization pipeline, base motor torque. Some optimization tests (smoke) depend on CarSim being installed.

## Simulink model constraints

- **`.slx` files are binary**. Cannot diff them as text. Always use Simulink Agentic Toolkit for model reading/editing.
- **Never save `.slx` from an older MATLAB version** — it can corrupt library links, block parameters, and Bus structure.
- **Canonical workflow**: CarSim `Send to Simulink` (not just `open_system`). CarSim MUST launch the MATLAB/Simulink session to carry solver context, database links, and Run configuration.
- **`sim(...)` from MATLAB** is for automated validation only; not a substitute for CarSim-launched simulation for normal use.
- DIL requires `EnablePacing=on, PacingRate=1` and the `vs_sfv` (live video) variant of the CarSim S-Function.

## Control architecture (dual-route)

```
PID (fail-safe) ─┐
                  ├──→ TorqueAllocation ──→ ActuatorLimiter ──→ T (4 wheels)
MPC (advanced) ──┘         │
                    ┌──────┼──────┐
              Load Transfer  QP (quadprog)
```

- **PID**: default, use `optimize_dyc_pid_laptime()` / `optimize_dyc_pid_autocross_laptime()` for tuning
- **MPC**: requires `mpc` toolbox; uses 2-DOF bicycle model with prediction horizon
- **Tire lookup**: Pacejka (default) or Hoosier — configured in `control_EVO/DYC_tire_lookup_config.m`
- **Tire lookup ≠ CarSim internal tire model**: former is for control limit clipping; latter solves vehicle dynamics

## Agent-specific constraints

1. If you cannot run MATLAB/Simulink, you can still: read `.m` files directly; read `.slx` via Simulink Agentic Toolkit if installed; statically verify formulas, parameter consistency, and documentation.
2. Simulation success claims require actual simulation output. Opening a model without error ≠ simulation passed.
3. `git status` + `rg --files` are the only repository-level tooling available before MATLAB path setup.
4. Optimization results go to `control_EVO/optimization/results/` (gitignored). Local CarSim `.sim` files are gitignored except `*.template.sim`.
5. Private collaboration rules files (machine paths, toolchain config) exist locally but are NOT committed — check for them at session start per README agent workflow instructions.

## Git conventions

Conventional Commits: `type(scope): description`
Scopes used: `dyc`, `readme`, `docs`, `structure`

## External dependencies

- **CarSim 2024** (commercial, license required, NOT included)
- **MATLAB/Simulink R2026a** (commercial, license required)
- **CarSim S-Function** (`vs_sf` / `vs_sfv`): must be on MATLAB path
- **Optimization Toolbox** (`bayesopt`, `quadprog`) for QP allocation and PID tuning
- **MPC Toolbox** for MPC control route
- **MATLAB Agentic Toolkit** / **Simulink Agentic Toolkit** (optional, for agent-driven automation)
