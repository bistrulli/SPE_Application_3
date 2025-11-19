# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This repository contains **3-tier queueing network optimization** tools for **Software Performance Engineering (SPE)**. The codebase implements **Layered Queueing Network (LQN)** models using both MATLAB and Julia, focusing on optimizing resource allocation (CPU cores, threads, replicas) for distributed systems.

### Core Technologies
- **MATLAB**: Simulation and ODE solving (Gillespie method, stochastic simulation)
- **Julia**: Production optimization controller using DifferentialEquations.jl, Optim.jl
- **LQN Models**: Layered Queueing Network formalism for performance modeling

## Architecture

### Key Components

1. **LQN Model Definition** (`3Tier_synch/model.lqn`)
   - Declarative model format defining processors, tasks, entries, and activities
   - Specifies service times, synchronous/asynchronous calls, and resource constraints
   - Contains 3 processors (Proc0, Proc1, Proc2) with different multiplicities
   - Defines 3 tasks (Task0 as reference task, Task1, Task2)

2. **MATLAB Simulation** (`3Tier_synch/`)
   - `main.m`: Main entry point for MATLAB analysis, compares ODE vs stochastic simulation
   - `lqnODE.m`: ODE solver using MATLAB's ode15s, implements steady-state detection
   - `lqn.m`: Gillespie stochastic simulation algorithm (CTMC)
   - Both use **Markov Process with Piecewise-constant (MPP)** framework

3. **Julia Production Controller** (`3Tier_synch/3Tier_synch_controller.jl`)
   - **Auto-generated from LQN model** using NewLqn2MPP framework
   - Implements **Nelder-Mead optimization** for resource allocation
   - Two operational modes:
     - **Test mode**: Single optimization run, exports to .mat file
     - **Simulation mode**: Continuous polling loop reading user counts from CSV, writing optimized replica counts

### Mathematical Framework

The system models state transitions using:
- **Jump Matrix**: Defines state changes for each transition (9 states, 7 transitions)
- **Propensity Functions**: Calculate transition rates based on:
  - Service rates (MU parameters) for work activities
  - Delta-driven fast transitions for thread acquisition/synchronization
  - GPS (Generalized Processor Sharing) for resource contention
- **Smooth approximations**: Uses smooth_min/smooth_max to avoid ODE stiffness

### State Space

9 states represent the queueing network:
1. `XTask0_think`: Reference task thinking state (client load)
2. `XEntr0→Entr1`: Synchronous call counter
3. `XEntr1_a`: Entry 1 acquire state (waiting for thread)
4. `XEntr1_acti1`: Entry 1 work state (CPU bound)
5. `XEntr1→Entr2`: Nested synchronous call counter
6. `XEntr1_g`: Entry 1 ghost state (call completion)
7. `XEntr2_a`: Entry 2 acquire state
8. `XEntr2_acti2`: Entry 2 work state
9. `XEntr2_g`: Entry 2 ghost state

### Optimization Objective

The Julia controller optimizes a **normalized multi-objective function**:
- **Throughput maximization**: Improve system throughput vs baseline
- **CPU utilization targeting**: Drive task utilization toward TARGET_UTILIZATION (default 0.80)
- **Replica-based constraints**: Models Kubernetes-style scaling (cores/threads per replica)

## Common Development Commands

### MATLAB Analysis

```bash
# Run MATLAB simulation (from repository root)
cd 3Tier_synch
matlab -nodisplay -nosplash -r "run('main.m'); exit"
```

Key MATLAB variables:
- `X0`: Initial state (client load in thinking state)
- `MU`: Service rates vector (sparse, only work states have values)
- `NT`: Thread limits per task
- `NC`: Core limits per task

### Julia Optimization

```bash
# Install Julia dependencies (first time only)
julia -e 'using Pkg; Pkg.add(["DifferentialEquations", "MAT", "Optim", "Sundials"])'

# Run single optimization (test mode)
cd 3Tier_synch
julia 3Tier_synch_controller.jl
```

**Output**: `julia_3Tier_synch_solution.mat` containing optimized resource allocation

### Julia Simulation Mode (Continuous Controller)

```bash
# Set environment variables for simulation mode
export SIMULATION_MODE=true
export SIMULATION_USER_CSV=user_count.csv
export SIMULATION_CONTROL_CSV=controls.csv
export SIMULATION_POLLING_INTERVAL=1.0

# Run controller
julia 3Tier_synch_controller.jl
```

**Input format** (`user_count.csv`): Single float value per line (last line = current user count)

**Output format** (`controls.csv`): `timestamp, R1, R2, converged, objective`
- R1, R2: Replica counts (floats, actuator discretizes)
- converged: true/false
- objective: Final objective function value

## Configuration Parameters

Edit these constants in `3Tier_synch_controller.jl` (lines 17-73):

### Optimization Weights
- `WEIGHT_THROUGHPUT`: Weight for maximizing throughput (default 0.5)
- `WEIGHT_UTILIZATION`: Weight for targeting CPU utilization (default 0.5)

### Resource Constraints
- `CORES_PER_REPLICA`: CPU cores per replica (default 3.0)
- `THREADS_PER_REPLICA`: Threads per replica (default 10.0)
- `MIN_REPLICAS_PER_TASK`: Minimum replicas (default 0.0)
- `MAX_REPLICAS_PER_TASK`: Maximum replicas (default 300.0)

### Performance Mode
- `PERFORMANCE_MODE`: "FAST" | "BALANCED" | "ACCURATE" (default "ACCURATE")
  - FAST: Relaxed tolerances, 3-5x faster
  - BALANCED: Good trade-off
  - ACCURATE: High precision, strict tolerances

### Target Utilization
- `TARGET_UTILIZATION`: CPU utilization target (default 0.80)
- `MAX_TASK_UTILIZATION`: Safety barrier (default 0.95)

## Key Files

- `3Tier_synch/model.lqn`: LQN model definition
- `3Tier_synch/main.m`: MATLAB entry point
- `3Tier_synch/lqnODE.m`: MATLAB ODE solver
- `3Tier_synch/lqn.m`: MATLAB stochastic simulator
- `3Tier_synch/3Tier_synch_controller.jl`: Julia optimization controller (auto-generated)
- `3Tier_synch/optSol.csv`: Optimal solution export
- `3Tier_synch/julia_3Tier_synch_solution.mat`: Julia output for MATLAB interop

## Important Implementation Details

### Numerical Stability
- Uses **adaptive delta scaling** to prevent ODE stiffness (3Tier_synch_controller.jl:201-254)
- Implements smooth_min/smooth_max with adaptive epsilon for GPS factors
- CVODE_BDF solver optimized for stiff MPP systems

### Resource Allocation Model
- Replica-based scaling mirrors Kubernetes deployments
- Each replica has fixed cores/threads allocation
- Reference task (Task0) always has infinite resources (models external workload generator)

### Steady-State Detection
- MATLAB: Event function monitors max|dX/dt| < 1e-8 (lqnODE.m:85-91)
- Julia: Fixed time horizon (5x characteristic time) with post-validation

### Job Conservation
- Active states must sum to client_load at equilibrium
- Validated in metrics (job_conservation field)
- Async correction pairs handle asynchronous call tokens (empty for this model)

## Troubleshooting

### Julia Optimization Not Converging
1. Check PERFORMANCE_MODE (try "FAST" first)
2. Increase MAX_OPTIMIZATION_ITERATIONS
3. Verify client_load is reasonable (not too high)
4. Check baseline solve succeeds: look for "✅ Baseline: throughput=..."

### MATLAB Simulation Errors
1. Ensure Gillespie toolbox is in MATLAB path
2. Check X0 initial condition (only state 1 should be non-zero)
3. Verify MU vector has correct service rates at indices 1, 4, 8

### ODE Solver MaxIters
- Julia uses relaxed acceptance criteria for large models (N_STATES > 20)
- Check derivative tolerance vs EQUILIBRIUM_TOLERANCE
- Adaptive delta may need adjustment if system is too stiff

## Code Generation

The Julia controller (`3Tier_synch_controller.jl`) is **auto-generated** from the LQN model using the NewLqn2MPP framework. Key generated sections:
- Jump matrix (lines 85-93)
- State names (line 96)
- Propensity functions (lines 197-286)
- Active states identification (lines 176-186)

**Do not manually edit auto-generated sections** unless you understand the MPP framework conventions.
