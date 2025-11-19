# SPE_Application_3

A comprehensive Software Performance Engineering (SPE) toolkit for **3-tier queueing network analysis and optimization** using **Layered Queueing Networks (LQN)** methodology.

## Overview

This repository provides tools for modeling, simulating, and optimizing the performance of distributed 3-tier architectures. It implements both **stochastic simulation** (via Gillespie's algorithm) and **deterministic ODE-based analysis** to evaluate system behavior under various resource configurations.

The primary use case is **capacity planning and resource optimization** for distributed systems, answering questions like:
- How many CPU cores and threads should each tier have?
- What is the system throughput under a given client load?
- What is the CPU utilization of each component?
- How do I optimize resources to maximize throughput while maintaining target utilization?

## Repository Structure

```
SPE_Application_3/
├── 3Tier_synch/                    # Main analysis directory
│   ├── model.lqn                   # LQN model definition (declarative)
│   ├── main.m                      # MATLAB entry point (simulation driver)
│   ├── lqn.m                       # Gillespie stochastic simulator
│   ├── lqnODE.m                    # ODE solver with steady-state detection
│   ├── 3Tier_synch_controller.jl   # Julia optimization controller (auto-generated)
│   ├── optSol.csv                  # Optimization results export
│   └── main.asv                    # MATLAB autosave backup
├── CLAUDE.md                       # Developer documentation for Claude Code
├── README.md                       # This file
└── LICENSE                         # Apache 2.0 license
```

## Key Concepts

### Layered Queueing Networks (LQN)

LQN is a performance modeling formalism that extends traditional queueing networks to support:
- **Layered service requests**: Tasks can make synchronous/asynchronous calls to other tasks
- **Resource constraints**: CPU cores, threads, and other limited resources
- **Synchronous interactions**: Caller blocks until callee completes

This repository models a **3-tier synchronous architecture**:
1. **Task0** (reference task): External client workload generator with thinking time
2. **Task1** (Entry1): First application tier, makes synchronous calls to Task2
3. **Task2** (Entry2): Second application tier, performs work and returns

### Mathematical Framework

The system is modeled as a **Markov Process with Piecewise-constant propensities (MPP)**:
- **State vector X**: 9-dimensional vector representing token counts in each state
- **Propensity functions**: Calculate transition rates based on current state and resources
- **Jump matrix**: Defines how states change when transitions fire

## MATLAB Simulation Tools

### `3Tier_synch/main.m` - Simulation Driver

**Purpose**: Main entry point for performance analysis that compares ODE-based and stochastic simulation approaches.

**What it does**:
1. Defines the **initial state** (X0) with client population in the thinking state
2. Sets **service rates** (MU) for work activities
3. Configures **resource constraints** (NT = thread limits, NC = core limits)
4. Runs **both simulation methods** (ODE and stochastic) on the same model
5. Calculates **performance metrics**: throughput, CPU utilization for each task
6. Optionally plots state evolution over time

**Key Variables**:
```matlab
X0 = zeros(1,9)        % Initial state vector
X0(1) = 30             % 30 clients in thinking state

MU = zeros(1,9)        % Service rate vector (sparse)
MU(1) = 1.0/1.0        % Thinking time: 1 second
MU(4) = 1.0/0.1        % Entry1 work time: 0.1 seconds
MU(8) = 1.0/0.1        % Entry2 work time: 0.1 seconds

NT = [1 inf inf]       % Thread limits: [RefTask, Task1, Task2]
NC = [1000 3 3]        % Core limits: [RefTask, Task1, Task2]
```

**How to use**:
```bash
# From repository root
cd 3Tier_synch
matlab -nodisplay -nosplash -r "run('main.m'); exit"
```

Or within MATLAB:
```matlab
cd 3Tier_synch
main
```

**Outputs**:
- Console output with throughput and CPU utilization metrics
- Variables in workspace:
  - `t`, `y`: ODE solution (time vector and state trajectories)
  - `X`, `ssR`: Stochastic simulation results
  - `Tode`, `Tsim`: Throughput from ODE and simulation
  - `RTode`, `RTsim`: Response time estimates

**Example Output**:
```
=== ENTRY THROUGHPUT ===
Entry Entr1 throughput: 29.412
Entry Entr2 throughput: 29.412

=== TASK CPU UTILIZATION ===
Task Task1 CPU utilization: 2.941 (raw: 2.941, cores: 3)
Task Task2 CPU utilization: 2.941 (raw: 2.941, cores: 3)
```

**When to modify**:
- Change `X0(1)` to vary client load (e.g., 10, 30, 50, 100 clients)
- Modify `MU` values to change service times at different stages
- Adjust `NT` and `NC` to test different resource allocations
- Change time horizon in `lqnODE` call (default uses automatic steady-state detection)
- Modify stochastic simulation parameters: 100 runs, 1000 time units (line 36)

### `3Tier_synch/lqn.m` - Gillespie Stochastic Simulator

**Purpose**: Performs **exact stochastic simulation** of the queueing network using Gillespie's Direct Method for Continuous Time Markov Chains (CTMC).

**What it does**:
1. Converts the LQN model to a **CTMC representation** with propensity functions
2. Runs **Monte Carlo simulation** using the Gillespie Direct Method
3. Simulates individual state transitions randomly according to propensity rates
4. Produces **multiple replications** for statistical averaging
5. Returns time-interpolated state trajectories and steady-state rates

**Function Signature**:
```matlab
[X, ssR] = lqn(X0, MU, NT, NC, TF, rep, dt)
```

**Parameters**:
- `X0`: Initial state vector (1x9) - token counts in each state
- `MU`: Service rate vector (1x9) - rates for work activities
- `NT`: Thread limits vector (1x3) - max threads per task
- `NC`: Core limits vector (1x3) - max cores per task
- `TF`: Simulation time horizon (e.g., 100 time units)
- `rep`: Number of replications for averaging (e.g., 1000)
- `dt`: Time step for interpolated output (e.g., mean(diff(t)))

**Returns**:
- `X`: State trajectories matrix (9 × time_steps × replications)
  - Average over replications to get mean behavior
- `ssR`: Propensity rates matrix (7 × time_steps × replications)
  - ssR(1,:,:) contains throughput rates over time

**Algorithm Details**:

The function implements **Gillespie's Direct Method**:
1. Calculate all propensity functions (transition rates)
2. Draw random time to next event from exponential distribution
3. Select which transition fires based on propensity weights
4. Update state according to jump matrix
5. Repeat until time horizon reached

**Propensity Functions** (defined in `propensities_2state` subfunction):
```matlab
Rate(1) = MU(1) * X(1)                              % Thinking → Call Entry1
Rate(2) = delta * min(X(3), NT(2) - (X(4) + X(5))) % Acquire thread for Entry1
Rate(3) = MU(4) * min(X(4), NC(2))                 % Entry1 work (CPU-bound)
Rate(4) = delta * min(X(7), NT(3) - X(8))          % Acquire thread for Entry2
Rate(5) = delta * min(X(6), X(2))                  % Complete Entry1 call
Rate(6) = delta * min(X(9), X(5))                  % Complete Entry2 call
Rate(7) = MU(8) * min(X(8), NC(3))                 % Entry2 work (CPU-bound)
```

**How to use**:

Basic usage (called from main.m):
```matlab
[X, ssR] = lqn(X0, MU, NT, NC, 100, 1000, mean(diff(t(1:end-1))));
```

Standalone usage:
```matlab
% Setup
X0 = zeros(1,9); X0(1) = 30;
MU = zeros(1,9); MU(1) = 1.0; MU(4) = 10.0; MU(8) = 10.0;
NT = [1 inf inf];
NC = [1000 3 3];

% Run simulation: 100 time units, 500 replications, 0.1 time step
[X, ssR] = lqn(X0, MU, NT, NC, 100, 500, 0.1);

% Compute mean behavior
Xm = mean(X, 3);  % Average over replications
ssRm = mean(ssR, 3);

% Extract metrics
throughput = ssRm(1, end);  % Steady-state throughput
cpu_util_task1 = Xm(4, end);  % CPU utilization of Task1
```

**Key Parameters to Tune**:
- `p.delta = 10^5`: Context switch rate for fast transitions
  - Higher values → faster synchronization (may increase stiffness)
  - Lower values → slower but more stable
- `TF`: Simulation horizon (must be long enough to reach steady state)
- `rep`: Number of replications (more = better statistical accuracy, slower)

**Performance Considerations**:
- Stochastic simulation is **slower** than ODE but provides:
  - Exact statistical characterization (not an approximation)
  - Variance and distribution information (not just means)
  - Verification of ODE results
- Typical runtime: seconds for small models, minutes for large models
- Memory usage scales with: `states × time_steps × replications`

### `3Tier_synch/lqnODE.m` - ODE Solver with Steady-State Detection

**Purpose**: Solves the **fluid approximation** (deterministic ODE) of the stochastic model with automatic steady-state detection.

**What it does**:
1. Converts the CTMC to a **system of ODEs**: `dX/dt = Jump' * Propensities(X)`
2. Solves using MATLAB's `ode15s` (stiff ODE solver)
3. Monitors derivatives and **stops automatically** when steady state is reached
4. Returns steady-state solution and metrics

**Function Signature**:
```matlab
[t, y, ssR] = lqnODE(X0, MU, NT, NC)
```

**Parameters**:
- `X0`: Initial state vector (1x9)
- `MU`: Service rate vector (1x9)
- `NT`: Thread limits vector (1x3)
- `NC`: Core limits vector (1x3)

**Returns**:
- `t`: Time vector from integration
- `y`: State trajectory matrix (time_steps × 9)
  - `y(end, :)` is the steady-state solution
- `ssR`: Steady-state propensity rates vector (7×1)
  - `ssR(1)` is the steady-state throughput

**Steady-State Detection**:

The function uses an **event function** to detect equilibrium:
```matlab
function [x, isterm, dir] = eventfun(t, y, jump, T)
    dy = jump' * T(y);           % Compute derivatives
    x = max(abs(dy)) - 1e-8;     % Check if all derivatives < 1e-8
    isterm = 1;                   % Terminate integration when x=0
    dir = 0;
end
```

Integration stops when `max|dX/dt| < 1e-8`, indicating steady state has been reached.

**How to use**:

Called from main.m:
```matlab
[t, y, ssR] = lqnODE(X0, MU, NT, NC);
throughput = ssR(1);
final_state = y(end, :);
```

Standalone usage:
```matlab
% Setup
X0 = zeros(1,9); X0(1) = 30;
MU = zeros(1,9); MU(1) = 1.0; MU(4) = 10.0; MU(8) = 10.0;
NT = [1 inf inf];
NC = [1000 3 3];

% Solve ODE
[t, y, ssR] = lqnODE(X0, MU, NT, NC);

% Extract results
fprintf('Throughput: %.4f\n', ssR(1));
fprintf('Steady state reached at t = %.2f\n', t(end));
fprintf('Final state: [');
fprintf('%.2f ', y(end, :));
fprintf(']\n');
```

**Key Parameters**:
- `p.delta = 10^2`: Context switch rate (reduced from simulation to avoid ODE stiffness)
  - Lower value improves ODE solver stability
  - `lqn.m` uses `10^5`, `lqnODE.m` uses `10^2`
- Integration horizon: `linspace(0, 1000, 10001)` (0 to 1000 time units)
  - Usually terminates early due to steady-state detection

**ODE vs Stochastic Comparison**:

| Aspect | lqnODE.m | lqn.m |
|--------|----------|-------|
| Type | Deterministic (fluid approximation) | Stochastic (exact CTMC) |
| Speed | Fast (seconds) | Slower (minutes for many reps) |
| Output | Mean behavior only | Full distribution + variance |
| Accuracy | Excellent for mean values | Exact statistical characterization |
| Use case | Quick analysis, optimization | Verification, variance analysis |

## Julia Optimization Controller

The `3Tier_synch/3Tier_synch_controller.jl` file provides **production-grade resource optimization**:

- **Input**: Client load (number of active users)
- **Output**: Optimal replica counts (R), core counts (NC), thread counts (NT)
- **Algorithm**: Nelder-Mead optimization targeting throughput and CPU utilization
- **Modes**:
  - Test mode: Single optimization run
  - Simulation mode: Continuous control loop (reads user_count.csv, writes controls.csv)

See `CLAUDE.md` for detailed Julia documentation.

## Dependencies

### MATLAB
- MATLAB R2019b or later (tested on R2024a)
- **Gillespie Toolbox**: Required for `lqn.m` stochastic simulation
  - Import statement: `import Gillespie.*`
  - Must provide `directMethod` function
- No additional toolboxes required (uses base MATLAB)

### Julia (Optional)
- Julia 1.9 or later
- Packages: `DifferentialEquations`, `MAT`, `Optim`, `Sundials`, `CSV`, `DataFrames`

```bash
julia -e 'using Pkg; Pkg.add(["DifferentialEquations", "MAT", "Optim", "Sundials", "CSV", "DataFrames"])'
```

## Quick Start

### Basic Analysis with MATLAB

```bash
# 1. Clone repository
git clone <repository-url>
cd SPE_Application_3/3Tier_synch

# 2. Ensure Gillespie toolbox is in MATLAB path

# 3. Run analysis
matlab -nodisplay -nosplash -r "run('main.m'); exit"
```

### Parameter Exploration

Edit `main.m` to explore different scenarios:

```matlab
% Scenario 1: Light load
X0(1) = 10;  % 10 clients
NC = [1000 2 2];  % 2 cores per task

% Scenario 2: Heavy load
X0(1) = 100;  % 100 clients
NC = [1000 10 10];  % 10 cores per task

% Scenario 3: Asymmetric resources
NC = [1000 5 3];  % More cores to Task1 than Task2
```

### Optimization with Julia

```bash
cd 3Tier_synch

# Run optimization
julia 3Tier_synch_controller.jl

# Check output
cat julia_3Tier_synch_solution.mat  # Or load in MATLAB
```

## Understanding the Model

### State Flow Diagram

```
Client (Task0)
    ↓ thinking (MU[1])
    ↓ call Entry1 (sync)
    ↓
Entry1 (Task1)
    ↓ acquire thread (delta)
    ↓ work (MU[4], limited by NC[2])
    ↓ call Entry2 (sync)
    ↓
Entry2 (Task2)
    ↓ acquire thread (delta)
    ↓ work (MU[8], limited by NC[3])
    ↓ return
    ↓
Entry1 completes
    ↓
Client returns to thinking
```

### State Vector Interpretation

```matlab
% Example steady-state solution
X = [27.5,  % 27.5 clients thinking
     2.5,   % 2.5 pending call completions (Entry0→Entry1)
     0.1,   % 0.1 tokens waiting for Entry1 thread
     2.4,   % 2.4 tokens executing in Entry1 (≈80% of 3 cores)
     2.4,   % 2.4 pending nested calls (Entry1→Entry2)
     0.1,   % 0.1 Entry1 ghosts waiting
     0.1,   % 0.1 tokens waiting for Entry2 thread
     2.4,   % 2.4 tokens executing in Entry2
     0.1]   % 0.1 Entry2 ghosts waiting
```

Sum of active states ≈ 30 (total client load) due to job conservation.

## Performance Metrics

### Throughput
- **Definition**: Rate at which clients complete thinking→service→thinking cycles
- **Calculation**: `ssR(1)` (first propensity, thinking transition rate)
- **Units**: Requests per time unit

### CPU Utilization
- **Definition**: Fraction of available cores being used
- **Calculation**: `min(X_work, NC) / NC` where X_work is work state population
- **Target**: Typically 70-85% for good efficiency without overload

### Response Time
- **Definition**: Average time from call start to completion
- **Calculation**: `Client_load / Throughput` (Little's Law)

## Troubleshooting

### "Undefined function 'directMethod'"
- Install Gillespie toolbox and add to MATLAB path
- Or implement stochastic simulation algorithm

### ODE solver warnings about stiffness
- Normal for this model due to `delta` parameter
- `ode15s` handles stiff systems well
- If integration fails, try reducing `p.delta` in `lqnODE.m`

### Stochastic simulation too slow
- Reduce number of replications: `lqn(X0, MU, NT, NC, 100, 100, dt)` (100 instead of 1000)
- Reduce time horizon: `TF = 50` instead of 100
- Increase time step: `dt = 0.5` instead of mean(diff(t))

### Results don't match between ODE and stochastic
- Ensure sufficient replications (≥ 500) for statistical convergence
- Verify both methods reached steady state
- Small differences (<5%) are normal due to finite sampling

## License

Apache License 2.0 - See LICENSE file for details.

## Contributing

This is a research/educational repository. For questions or collaboration:
- Open an issue on GitHub
- Check `CLAUDE.md` for developer documentation

## References

- **LQN Methodology**: Layered Queueing Networks for software performance modeling
- **Gillespie Algorithm**: Exact stochastic simulation of chemical/queueing systems
- **MPP Framework**: Markov Process with Piecewise-constant propensities
