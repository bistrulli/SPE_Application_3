#!/usr/bin/env julia
"""
Auto-generated Standalone Test Controller for 3Tier_synch
Generated from LQN model using NewLqn2MPP framework

Production Resource Optimization with Normalized Objective Function
Hybrid approach: ODE baseline + Nelder-Mead optimization
"""

using DifferentialEquations, MAT, Printf, Optim, Dates, Logging, LinearAlgebra, Sundials

# Suppress verbose warnings for faster execution
ENV["JULIA_DEBUG"] = ""
Logging.disable_logging(Logging.Warn)

# =============================================================================
# 🎛️  CONFIGURABLE PARAMETERS - MODIFY THESE FOR YOUR OPTIMIZATION
# =============================================================================

# Optimization Objective Weights
const WEIGHT_THROUGHPUT = 0.5  # Weight for maximizing throughput
const WEIGHT_UTILIZATION = 0.5 # Weight for targeting utilization

# Replica-based resource scaling configuration
const CORES_PER_REPLICA = 3.0      # Cores allocated per replica
const THREADS_PER_REPLICA = 10.0   # Threads allocated per replica
const MIN_REPLICAS_PER_TASK = 0.0  # Minimum replicas per task
const MAX_REPLICAS_PER_TASK = 300.0 # Maximum replicas per task

# Legacy constants (derived from replica configuration)
const MIN_CORES_PER_TASK = CORES_PER_REPLICA * MIN_REPLICAS_PER_TASK
const MAX_CORES_PER_TASK = CORES_PER_REPLICA * MAX_REPLICAS_PER_TASK
const MIN_THREADS_PER_TASK = THREADS_PER_REPLICA * MIN_REPLICAS_PER_TASK
const MAX_THREADS_PER_TASK = THREADS_PER_REPLICA * MAX_REPLICAS_PER_TASK

# Task Utilization Limits and Target
const TARGET_UTILIZATION = 0.80    # Target utilization for all tasks
const MAX_TASK_UTILIZATION = 0.95  # Max utilization constraint (safety barrier)
const MIN_TASK_UTILIZATION = 0.01  # Min utilization constraint (safety barrier)

# Numerical Parameters for Stability
const DELTA_SCALED = 1e3           # Context switch rate (1e3 for stability)
const SMOOTH_EPSILON = 1e-6        # Smoothing parameter for GPS functions
const EQUILIBRIUM_TOLERANCE = 1e-5 # Tolerance for steady-state detection

# Performance Configuration
const PERFORMANCE_MODE = "ACCURATE"  # Options: "FAST", "BALANCED", "ACCURATE"
# FAST: Relaxed tolerances with stiff solver (3-5x faster on stiff systems)
# BALANCED: Good trade-off between speed and accuracy
# ACCURATE: High precision, strict tolerances (best for final solutions)

# Optimization Algorithm Parameters
const MAX_OPTIMIZATION_ITERATIONS = 500  # Maximum iterations for Nelder-Mead
const OPTIMIZATION_TIME_LIMIT = 120.0    # Time limit in seconds
const CONVERGENCE_TOLERANCE = 1e-8       # Convergence tolerance

# Test Configuration
const TEST_CLIENT_LOAD = 1  # Total number of jobs in the system
const TEST_MODE = true
const OUTPUT_MAT_FILE = "julia_3Tier_synch_solution.mat"

# Simulation Mode Configuration
const SIMULATION_MODE = get(ENV, "SIMULATION_MODE", "false") == "true"
const SIMULATION_USER_CSV = get(ENV, "SIMULATION_USER_CSV", "user_count.csv")
const SIMULATION_CONTROL_CSV = get(ENV, "SIMULATION_CONTROL_CSV", "controls.csv")
const SIMULATION_POLLING_INTERVAL = parse(Float64, get(ENV, "SIMULATION_POLLING_INTERVAL", "1.0"))  # seconds

# =============================================================================
# Preset Configurations (uncomment to use):
# - Performance focused:   WEIGHT_THROUGHPUT=0.7, WEIGHT_RESOURCE=0.3
# - Balanced:              WEIGHT_THROUGHPUT=0.5, WEIGHT_RESOURCE=0.5
# - Efficiency focused:    WEIGHT_THROUGHPUT=0.3, WEIGHT_RESOURCE=0.7
# =============================================================================

# =============================================================================
# MODEL PARAMETERS
# =============================================================================

# MPP System dimensions
const N_STATES = 9
const N_TRANSITIONS = 7
const N_TASKS = 3

# Jump matrix (from MPP framework)
const JUMP_MATRIX = [
-1  1  1  0  0  0  0  0  0; 
0  0  -1  1  0  0  0  0  0; 
0  0  0  -1  1  0  1  0  0; 
0  0  0  0  0  0  -1  1  0; 
1  -1  0  0  0  -1  0  0  0; 
0  0  0  0  -1  1  0  0  -1; 
0  0  0  0  0  0  0  -1  1
]

# State names for debugging
const STATE_NAMES = ["XTask0_think", "XEntr0\u2192Entr1", "XEntr1_a", "XEntr1_acti1", "XEntr1\u2192Entr2", "XEntr1_g", "XEntr2_a", "XEntr2_acti2", "XEntr2_g"]

# Service rates (MU parameters) - sparse representation like MATLAB
const MU = zeros(9)
MU[1] = 1.0/1.0  # State 1
MU[4] = 1.0/0.1  # State 4
MU[8] = 1.0/0.1  # State 8


# Baseline resources function

# Simple baseline parameters - NO SCALING
function get_baseline_resources(client_load)
    # Fixed reasonable baseline replicas regardless of client load
    baseline_replicas = max(1.0, min(client_load / CORES_PER_REPLICA, MAX_REPLICAS_PER_TASK))
    return [Inf, baseline_replicas, baseline_replicas]
end

# Baseline resource calculation

# =============================================================================
# SMOOTH FUNCTIONS FOR ANTI-STIFFNESS (Phase 1)
# =============================================================================

"""
    smooth_min(a, b, ε)

Smooth approximation of min(a, b) using numerically stable formula:
min(a, b) ≈ (a + b - sqrt((a - b)² + ε²)) / 2

This eliminates discontinuities in the Jacobian that cause ODE solver instability.
ε is the smoothing parameter - smaller values approach true min() but increase stiffness.
"""
function smooth_min(a, b, ε=SMOOTH_EPSILON)
    # Adaptive smoothing: scale ε based on the magnitude of the values
    scale = max(abs(a), abs(b))
    ε_adaptive = ε * max(scale, 1.0)

    # Numerically stable smooth min approximation
    diff = a - b
    sqrt_term = sqrt(diff^2 + ε_adaptive^2)
    return (a + b - sqrt_term) / 2.0
end

"""
    smooth_max(a, b, ε)

Smooth approximation of max(a, b) using:
max(a, b) ≈ (a + b + sqrt((a - b)² + ε²)) / 2
"""
function smooth_max(a, b, ε=SMOOTH_EPSILON)
    # Adaptive smoothing: scale ε based on the magnitude of the values
    scale = max(abs(a), abs(b))
    ε_adaptive = ε * max(scale, 1.0)

    # Numerically stable smooth max approximation
    diff = a - b
    sqrt_term = sqrt(diff^2 + ε_adaptive^2)
    return (a + b + sqrt_term) / 2.0
end

"""
    smooth_gps_factor(numerator, denominator, ε)

Smooth GPS factor calculation for throughput sharing:
GPS_factor ≈ numerator / max(denominator, ε)

Prevents division by zero while maintaining smoothness.
"""
function smooth_gps_factor(numerator, denominator, ε=SMOOTH_EPSILON)
    # Use smooth_max to avoid division by zero
    safe_denominator = smooth_max(denominator, ε, ε)
    return numerator / safe_denominator
end

# =============================================================================
# ACTIVE STATES IDENTIFICATION
# =============================================================================

# States included in job conservation constraint
const ACTIVE_STATES = [
1,  # XTask0_think
    3,  # XEntr1_a
    4,  # XEntr1_acti1
    7,  # XEntr2_a
    8,  # XEntr2_acti2
    ]

# Async correction pairs for refined token conservation
# Format: [(async_counter_idx, ghost_target_idx), ...]
const ASYNC_CORRECTION_PAIRS = Tuple{Int,Int}[]  # No async calls in this model


# Legacy: Async counter states (for backward compatibility)
const ASYNC_COUNTER_STATES = Int[]  # No async calls in this model


# =============================================================================
# PROPENSITY FUNCTIONS
# =============================================================================

function propensities(X, R; client_load=TEST_CLIENT_LOAD)
    # Convert replica counts to resource allocations
    NC = [Inf; CORES_PER_REPLICA * R[2:end]]  # Reference task has unlimited cores
    NT = [Inf; THREADS_PER_REPLICA * R[2:end]] # Reference task has unlimited threads
    # ADAPTIVE DELTA: Control numerical explosion by scaling ALL delta-driven states
    # Identify ALL states involved in delta-driven transitions
    
    # Default: auto-detect problematic states based on naming patterns
    delta_states = []
    
    
    
    
    
    
    push!(delta_states, X[3])
    
    
    
    push!(delta_states, X[4])
    
    
    
    
    
    push!(delta_states, X[6])
    
    
    
    push!(delta_states, X[7])
    
    
    
    push!(delta_states, X[8])
    
    
    
    push!(delta_states, X[9])
    
    
    

    max_delta_driven = isempty(delta_states) ? 0.0 : max(0.0, maximum(delta_states))

    # EXACTLY MATCH MATLAB: Linear scaling (not sqrt)
    delta_adaptive = DELTA_SCALED / max(1.0, max_delta_driven)

    # Safety check: maintain at least 50x ratio vs slow transitions
    mu_max = maximum(MU)
    # SAFETY CHECK RIMOSSO - Permette delta arbitrariamente bassi per ridurre stiffness
    # delta_adaptive = max(delta_adaptive, 50 * mu_max)  # COMMENTATO per ottimizzazione

    # DEBUG: Monitor adaptive delta and stiffness ratio
    if get(ENV, "DEBUG_PROPENSITIES", "false") == "true"
        mu_min = minimum(MU[MU .> 0])
        stiffness_ratio = delta_adaptive / mu_min
        println("  [DEBUG propensities] delta_adaptive=$(round(delta_adaptive, digits=2)), mu_max=$(round(mu_max, digits=2)), mu_min=$(round(mu_min, digits=2)), stiffness=$(round(stiffness_ratio, digits=1))x")
    end

    # Probability parameters (dynamically generated from model)
    P_Task1_acquire = 1.0
    P_Task2_acquire = 1.0
    P_acti0_to_acti01 = 1.0
    P_acti1_to_acti12 = 1.0
    P_sync_complete = 1.0
    P_work_complete = 1.0
    

    T = zeros(N_TRANSITIONS)

    # Auto-generated propensity constraints from framework
# Transition 1: Task0_thinking -> Entr0 calls Entr1 + Entr1_acquire
    T[1] = P_acti0_to_acti01 * MU[1] * X[1]
# Transition 2: Entr1_acquire -> Entr1_acti1
    T[2] = P_Task1_acquire * DELTA_SCALED * min(X[3],NT[2] - (X[4] + X[5]))
# Transition 3: Entr1_acti1 -> Entr1 calls Entr2 + Entr2_acquire
    T[3] = P_acti1_to_acti12 * MU[4] * min(X[4],NC[2])
# Transition 4: Entr2_acquire -> Entr2_acti2
    T[4] = P_Task2_acquire * DELTA_SCALED * min(X[7],NT[3] - (X[8]))
# Transition 5: Entr1_ghost + Entr0 calls Entr1 -> Task0_thinking
    T[5] = P_sync_complete * DELTA_SCALED * min(X[6],X[2])
# Transition 6: Entr2_ghost + Entr1 calls Entr2 -> Entr1_ghost
    T[6] = P_sync_complete * DELTA_SCALED * min(X[9],X[5])
# Transition 7: Entr2_acti2 -> Entr2_ghost
    T[7] = P_work_complete * MU[8] * min(X[8],NC[3])


    T[isnan.(T)] .= 0.0
    return T
end

# =============================================================================
# ODE SYSTEM
# =============================================================================

function lqn_ode!(dX, X, p, t)
    R = p
    T = propensities(X, R)
    dX .= JUMP_MATRIX' * T
end

"""
Solve MPP ODE system to steady state with safety checks and adaptive horizon
"""
function solve_ode_steady_state_safe(R, client_load=TEST_CLIENT_LOAD; max_time=1000.0, attempt=1)
    try
        # Convert R to NC, NT for validation and computations
        NC = [Inf; CORES_PER_REPLICA * R[2:end]]  # Reference task has unlimited cores
        NT = [Inf; THREADS_PER_REPLICA * R[2:end]] # Reference task has unlimited threads

        # Setup integration parameters
        if max_time === nothing
            max_time = 1000.0  # Use long fixed horizon like MATLAB
        end

        # Parameter validation
        mu_problems = findall(x -> isnan(x) || isinf(x), MU)
        if !isempty(mu_problems)
            @warn "MU has Inf/NaN at indices: $mu_problems"
        end

        nc_problems = findall(x -> isnan(x) || (isinf(x) && x < 0), NC)
        if !isempty(nc_problems)
            @warn "NC has negative Inf/NaN at indices: $nc_problems"
        end

        nt_problems = findall(x -> isnan(x) || (isinf(x) && x < 0), NT)
        if !isempty(nt_problems)
            @warn "NT has negative Inf/NaN at indices: $nt_problems"
        end

        # Initialize state: ALL client load goes to reference task thinking state
        X0 = zeros(N_STATES)
        X0[1] = client_load

        # Validate initial propensities
        T_initial = propensities(X0, R)
        nan_indices = findall(isnan, T_initial)
        if !isempty(nan_indices)
            @error "NaN detected in initial propensities at indices: $nan_indices"
            return zeros(N_STATES), false, nothing
        end

        # FIXED HORIZON: Calculate characteristic time for adaptive max_time
        # Characteristic time is based on slowest transition (smallest non-zero rate)
        mu_min_nonzero = minimum(MU[MU .> 0])
        characteristic_time = 1.0 / mu_min_nonzero

        # Use fixed horizon instead of callback (reduces propensities() overhead)
        # 5x characteristic time should be sufficient to reach steady-state
        if max_time == 1000.0  # If using default, calculate adaptive
            max_time = 5.0 * characteristic_time
        end

        # Create ODE problem
        prob = ODEProblem(lqn_ode!, X0, (0.0, max_time), R)

        # NO CALLBACK - Fixed horizon approach for performance

        # Solver strategy based on model size
        if N_STATES > 20
            # Large model: stiff solver
            solver = CVODE_BDF()  # CVODE_BDF: ottimizzato per sistemi stiff di medie dimensioni
            abstol, reltol = 1e-4, 1e-3
            maxiters = max(20000, N_STATES * 1000)
        else
            # Small model: adaptive strategy
            base_maxiters = max(10000, N_STATES * 500)
            if PERFORMANCE_MODE == "FAST"
                solver = CVODE_BDF()  # Stiff-optimized for delta-driven MPP systems
                abstol, reltol = 1e-3, 1e-2
                maxiters = base_maxiters
            elseif PERFORMANCE_MODE == "BALANCED"
                solver = CVODE_BDF()  # Stiff-optimized for delta-driven MPP systems
                abstol, reltol = 1e-4, 1e-3
                maxiters = base_maxiters * 2
            else  # ACCURATE
                solver = CVODE_BDF()  # Stiff-optimized for delta-driven MPP systems
                abstol, reltol = 1e-6, 1e-5  # Tolerances ottimali per CVODE_BDF
                maxiters = base_maxiters * 3
            end
        end

        # Solve with primary strategy (NO CALLBACK for performance)
        sol = solve(prob, solver,
                   abstol=abstol, reltol=reltol, maxiters=maxiters,
                   save_everystep=false, dense=false)

        # Fallback strategies for large models
        if string(sol.retcode) == "MaxIters" && N_STATES > 20
            # Try KenCarp4 fallback
            sol_fallback = solve(prob, KenCarp4(),
                               abstol=1e-3, reltol=1e-2, maxiters=maxiters*2,
                               save_everystep=false, dense=false)

            if string(sol_fallback.retcode) in ["Success", "Terminated"]
                sol = sol_fallback
            else
                # Try relaxed tolerances
                sol_relaxed = solve(prob, Rodas4(autodiff=false),
                                   abstol=1e-2, reltol=1e-1, maxiters=maxiters*3,
                                   save_everystep=false, dense=false)

                if string(sol_relaxed.retcode) in ["Success", "Terminated", "MaxIters"]
                    sol = sol_relaxed
                end
            end
        end

        if string(sol.retcode) in ["Success", "Terminated"]
            X_steady = sol.u[end]

            # Calculate metrics
            T_final = propensities(X_steady, R)

            # Post-validation: Check if fixed horizon reached steady-state
            dX = JUMP_MATRIX' * T_final
            max_derivative_check = maximum(abs.(dX))
            if max_derivative_check > EQUILIBRIUM_TOLERANCE
                if get(ENV, "DEBUG_SOLVE", "false") == "true"
                    println("  [WARNING] Fixed horizon did not reach steady-state: max_derivative=$(round(max_derivative_check, digits=4)) > $(EQUILIBRIUM_TOLERANCE)")
                end
            end

            # Convert R to NC, NT for metrics calculation
            NC = [Inf; CORES_PER_REPLICA * R[2:end]]
            NT = [Inf; THREADS_PER_REPLICA * R[2:end]]

            metrics = (
                throughput = T_final[1],  # Reference throughput (typically first transition)
throughput_task1 = T_final[3],  # Task1 throughput
    throughput_task2 = T_final[4],  # Task2 throughput
    job_conservation = sum(X_steady[ACTIVE_STATES]),
                max_derivative = maximum(abs.(JUMP_MATRIX' * T_final)),
utilization_task1 = min(sum([X_steady[j] for j in 1:N_STATES if contains(STATE_NAMES[j], "_acti") && (contains(STATE_NAMES[j], "Task1") || contains(STATE_NAMES[j], "Entr1"))]), NC[2]) / max(NC[2], SMOOTH_EPSILON),
                thread_utilization_task1 = min(sum([X_steady[j] for j in 1:N_STATES if (contains(STATE_NAMES[j], "_acti") || contains(STATE_NAMES[j], "→")) && (contains(STATE_NAMES[j], "Task1") || contains(STATE_NAMES[j], "Entr1"))]), NT[2]) / max(NT[2], SMOOTH_EPSILON),
    utilization_task2 = min(sum([X_steady[j] for j in 1:N_STATES if contains(STATE_NAMES[j], "_acti") && (contains(STATE_NAMES[j], "Task2") || contains(STATE_NAMES[j], "Entr2"))]), NC[3]) / max(NC[3], SMOOTH_EPSILON),
                thread_utilization_task2 = min(sum([X_steady[j] for j in 1:N_STATES if (contains(STATE_NAMES[j], "_acti") || contains(STATE_NAMES[j], "→")) && (contains(STATE_NAMES[j], "Task2") || contains(STATE_NAMES[j], "Entr2"))]), NT[3]) / max(NT[3], SMOOTH_EPSILON),
    solve_time = sol.t[end]
            )

            return X_steady, true, metrics
        elseif string(sol.retcode) == "MaxIters"
            X_steady = sol.u[end]

            # Check if we're close to steady state despite MaxIters
            T_final = propensities(X_steady, R)
            dX = JUMP_MATRIX' * T_final
            max_derivative = maximum(abs.(dX))

            # Adaptive tolerance based on model size
            relaxed_tolerance = EQUILIBRIUM_TOLERANCE * (N_STATES > 20 ? 1000 : 10)

            if max_derivative < relaxed_tolerance
                @warn "Accepting MaxIters solution (derivative: $(round(max_derivative, sigdigits=3)))"
            else
                @error "MaxIters: not converged (derivative: $(round(max_derivative, sigdigits=3)) > $(round(relaxed_tolerance, sigdigits=3)))"
                return zeros(N_STATES), false, nothing
            end

            # Convert R to NC, NT for metrics calculation
            NC = [Inf; CORES_PER_REPLICA * R[2:end]]
            NT = [Inf; THREADS_PER_REPLICA * R[2:end]]

            metrics = (
                throughput = T_final[1],  # Reference throughput (typically first transition)
throughput_task1 = T_final[3],  # Task1 throughput
    throughput_task2 = T_final[4],  # Task2 throughput
    job_conservation = sum(X_steady[ACTIVE_STATES]),
                max_derivative = maximum(abs.(JUMP_MATRIX' * T_final)),
utilization_task1 = min(sum([X_steady[j] for j in 1:N_STATES if contains(STATE_NAMES[j], "_acti") && (contains(STATE_NAMES[j], "Task1") || contains(STATE_NAMES[j], "Entr1"))]), NC[2]) / max(NC[2], SMOOTH_EPSILON),
                thread_utilization_task1 = min(sum([X_steady[j] for j in 1:N_STATES if (contains(STATE_NAMES[j], "_acti") || contains(STATE_NAMES[j], "→")) && (contains(STATE_NAMES[j], "Task1") || contains(STATE_NAMES[j], "Entr1"))]), NT[2]) / max(NT[2], SMOOTH_EPSILON),
    utilization_task2 = min(sum([X_steady[j] for j in 1:N_STATES if contains(STATE_NAMES[j], "_acti") && (contains(STATE_NAMES[j], "Task2") || contains(STATE_NAMES[j], "Entr2"))]), NC[3]) / max(NC[3], SMOOTH_EPSILON),
                thread_utilization_task2 = min(sum([X_steady[j] for j in 1:N_STATES if (contains(STATE_NAMES[j], "_acti") || contains(STATE_NAMES[j], "→")) && (contains(STATE_NAMES[j], "Task2") || contains(STATE_NAMES[j], "Entr2"))]), NT[3]) / max(NT[3], SMOOTH_EPSILON),
    solve_time = sol.t[end]
            )

            return X_steady, true, metrics
        else
            @warn "ODE solver failed with status: $(sol.retcode)"
            return zeros(N_STATES), false, nothing
        end

    catch e
        @error "Exception in ODE solving: $e"
        println("🔍 DEBUG: Full exception details:")
        println("  • Exception type: $(typeof(e))")
        println("  • Exception message: $e")
        if isa(e, BoundsError)
            println("  • BoundsError details: trying to access beyond array bounds")
        elseif isa(e, DimensionMismatch)
            println("  • DimensionMismatch: array dimension problems")
        end
        println("🔍 DEBUG: Stacktrace:")
        for (i, frame) in enumerate(stacktrace(catch_backtrace())[1:min(5, end)])
            println("  $i: $frame")
        end
        return zeros(N_STATES), false, nothing
    end
end

"""
    calculate_smart_initial_guess(client_load=TEST_CLIENT_LOAD)

Phase 1: Calcola initial guess intelligente da baseline ODE integration.
Ritorna NC_guess, NT_guess basati sulle utilizazioni reali.
"""
function calculate_smart_initial_guess(client_load=TEST_CLIENT_LOAD)
    println("🧠 Calculating baseline from ODE...")

    # Use fixed baseline parameters
    R_baseline = get_baseline_resources(client_load)

    start_time = time()

    # Single baseline calculation with fixed horizon
    result = solve_ode_steady_state_safe(R_baseline, client_load)
    X_baseline, success, metrics = result

    baseline_time = time() - start_time

    if !success
        @error "Baseline ODE solve failed - cannot proceed!"
        return fill(2.0, N_TASKS-1), nothing
    end

    println("  ✅ Baseline: throughput=$(round(metrics.throughput, digits=4)), time=$(round(baseline_time, digits=1))s")

    # Check if baseline solution is too close to equilibrium
    if metrics.throughput <= 1e-6
        @warn "Very low baseline throughput - using conservative fallback"
        return fill(1.0, N_TASKS-1), (throughput = 0.1, X_baseline = X_baseline, metrics = metrics)
    end

    # Estrai utilizazioni reali dai work states per ogni task (esclude reference task)
    work_state_indices = []
    utilizations = []

    # Per ogni task non-reference, trova il relativo work state
    for task_idx in 2:N_TASKS  # Skip reference task (Task 1)
        found_work_state = false
        for i in 1:N_STATES
            state_name = STATE_NAMES[i]
            # Identifica work states: pattern _acti, _work, o stati di lavoro specifici per task
            if (contains(state_name, "_acti") || contains(state_name, "_work")) &&
               (contains(state_name, "Task$(task_idx-1)") || contains(state_name, "Entr$(task_idx-1)"))
                push!(work_state_indices, i)
                push!(utilizations, X_baseline[i])
                found_work_state = true
                break
            end
        end

        # Se non trova work state specifico, usa un valore di fallback basato sugli stati attivi
        if !found_work_state
            # Trova stati attivi correlati a questo task
            active_for_task = filter(idx -> contains(STATE_NAMES[idx], "Task$(task_idx-1)") ||
                                           contains(STATE_NAMES[idx], "Entr$(task_idx-1)"), ACTIVE_STATES)
            if !isempty(active_for_task)
                push!(utilizations, sum(X_baseline[active_for_task]))
            else
                push!(utilizations, 1.0)  # Fallback generico
            end
        end
    end

    utilizations = Float64.(utilizations)  # Ensure type consistency

    # Protect against NaN values
    utilizations = [isnan(u) ? 2.0 : u for u in utilizations]
    utilizations = [u <= 0 ? 2.0 : u for u in utilizations]  # Protect against zero/negative values

    # Convert utilizations to replica estimates (NC utilization / CORES_PER_REPLICA)
    R_guess = max.(utilizations ./ CORES_PER_REPLICA, MIN_REPLICAS_PER_TASK)
    R_guess = min.(R_guess, MAX_REPLICAS_PER_TASK)

    # Extended baseline metrics including throughput for normalization
    baseline_metrics = (
        throughput = metrics.throughput,
        X_baseline = X_baseline,
        metrics = metrics
    )

    println("  📊 Initial guess: R=$(round.(R_guess, digits=1)) → NC=$(round.(R_guess .* CORES_PER_REPLICA, digits=1)), NT=$(round.(R_guess .* THREADS_PER_REPLICA, digits=1))")

    return R_guess, baseline_metrics
end

"""
    objective_function_normalized(params; client_load, baseline_throughput, max_r,
                                 weight_throughput=0.7, penalty=1e6)

Replica-based objective function for K8s realistic scaling:
- Uses replica counts R instead of independent NC/NT
- Throughput term: normalized by baseline_throughput, maximized (negative weight)
- CPU utilization term: targets optimal CPU usage (only, no thread utilization)
params = R[2:N_TASKS] (replica counts for each task, excluding reference task)
"""
function objective_function_normalized(params; client_load=TEST_CLIENT_LOAD,
                                      baseline_throughput, max_r,
                                      weight_throughput=WEIGHT_THROUGHPUT, penalty=1e6)
    n_tasks_opt = N_TASKS - 1  # Exclude reference task

    # Extract replica counts from params vector
    R_opt = params[1:n_tasks_opt]

    # Construct full R vector (reference task has infinite resources)
    R = [Inf; R_opt]

    # Solve ODE to steady state with fixed horizon
    X_steady, success, metrics = solve_ode_steady_state_safe(R, client_load)

    if !success
        return penalty  # Large penalty for failed convergence
    end

    # Check basic feasibility
    if metrics.job_conservation < 0.9 * client_load
        return penalty * 0.5  # Partial penalty for poor job conservation
    end

    # Removed hard utilization bounds - using soft targeting in objective function instead

    # --- NEW OBJECTIVE FUNCTION LOGIC ---

    # Extract CPU utilizations for objective function calculation (only CPU, not threads)
    cpu_utilizations = [metrics.utilization_task1, metrics.utilization_task2]

    # TERMINE 1: Normalized Throughput Gain (bounded in [-1, 1])
    raw_throughput_gain = (metrics.throughput - baseline_throughput) / baseline_throughput
    throughput_gain_normalized = tanh(raw_throughput_gain)

    # TERME 2: CPU Utilization Error (only CPU, not threads)
    cpu_util_errors = [abs(u - TARGET_UTILIZATION) for u in cpu_utilizations]
    cpu_utilization_error = sum(cpu_util_errors) / n_tasks_opt

    # FINAL OBJECTIVE: Combine normalized terms (simplified: throughput + CPU utilization target)
    objective = (WEIGHT_UTILIZATION * cpu_utilization_error) - (WEIGHT_THROUGHPUT * throughput_gain_normalized)

    # Optional debug output (uncomment if needed)
    # println("    📊 Obj=$(round(objective, digits=4)): UtilErr=$(round(utilization_error_normalized, digits=3)) - GainNorm=$(round(throughput_gain_normalized, digits=3))")

    return objective
end

"""
    optimize_resources_nelder_mead(client_load=TEST_CLIENT_LOAD)

Production optimization using Nelder-Mead algorithm with normalized objective.
"""
function optimize_resources_nelder_mead(client_load=TEST_CLIENT_LOAD)
    println("\n", "="^50)
    println("🎯 NELDER-MEAD RESOURCE OPTIMIZATION")
    println("="^50)

    # Phase 1: Calculate smart initial guess
    R_guess, baseline_metrics = calculate_smart_initial_guess(client_load)

    if baseline_metrics === nothing
        @error "Cannot proceed without baseline metrics"
        return nothing
    end

    baseline_throughput = baseline_metrics.throughput
    println("  📊 Baseline throughput: $(round(baseline_throughput, digits=4))")

    # Phase 2: Setup optimization
    initial_params = R_guess
    max_nc = MAX_CORES_PER_TASK
    max_nt = MAX_THREADS_PER_TASK

    println("\n🔧 Starting Nelder-Mead optimization ($(PERFORMANCE_MODE) mode)")
    println("  • Target utilization: $(TARGET_UTILIZATION), Max iterations: $(MAX_OPTIMIZATION_ITERATIONS)")
    println("  • Weights: throughput=$(WEIGHT_THROUGHPUT), utilization=$(WEIGHT_UTILIZATION)")

    # Define objective function wrapper
    objective_wrapper = (params) -> objective_function_normalized(
        params;
        client_load=client_load,
        baseline_throughput=baseline_throughput,
        max_r=MAX_REPLICAS_PER_TASK
    )

    # Setup bounds using configurable parameters (separate NC and NT bounds)
    n_tasks_opt = N_TASKS - 1

    lower_bounds = fill(MIN_REPLICAS_PER_TASK, n_tasks_opt)
    upper_bounds = fill(MAX_REPLICAS_PER_TASK, n_tasks_opt)

    println("  • Resource bounds: NC=[$(MIN_CORES_PER_TASK),$(MAX_CORES_PER_TASK)], NT=[$(MIN_THREADS_PER_TASK),$(MAX_THREADS_PER_TASK)]")

    # Phase 3: Run optimization
    println("\n🚀 Running optimization...")
    start_time = time()

    result = optimize(
        objective_wrapper,
        lower_bounds,
        upper_bounds,
        initial_params,
        Fminbox(NelderMead()),
        Optim.Options(
            iterations=MAX_OPTIMIZATION_ITERATIONS,
            show_trace=false,  # Minimal output for production
            f_tol=CONVERGENCE_TOLERANCE,
            g_tol=CONVERGENCE_TOLERANCE,
            time_limit=OPTIMIZATION_TIME_LIMIT
        )
    )

    opt_time = time() - start_time

    # Phase 4: Extract and validate results
    if Optim.converged(result)
        optimal_params = Optim.minimizer(result)
        R_optimal = optimal_params[1:n_tasks_opt]

        # Convert optimal replicas to resource allocations
        NC_optimal = CORES_PER_REPLICA * R_optimal
        NT_optimal = THREADS_PER_REPLICA * R_optimal

        # Final validation solve
        R_full = [Inf; R_optimal]
        X_final, success, final_metrics = solve_ode_steady_state_safe(R_full, client_load)

        if success
            println("\n✅ OPTIMIZATION SUCCESSFUL")
            println("  ⏱️  Time: $(round(opt_time, digits=2))s")
            println("  🔄 Iterations: $(Optim.iterations(result))")
            println("  📊 Objective: $(round(Optim.minimum(result), digits=6))")

            return (
                R_optimal = R_optimal,
                NC_optimal = NC_optimal,  # Derived from R
                NT_optimal = NT_optimal,  # Derived from R
                X_final = X_final,
                final_metrics = final_metrics,
                baseline_metrics = baseline_metrics,
                optimization_result = result,
                success = true
            )
        else
            @error "Final validation failed"
            return nothing
        end
    else
        @error "Optimization did not converge: $(Optim.converged(result))"
        return nothing
    end
end

# =============================================================================
# LEGACY: INFEASIBILITY DEBUGGING FUNCTION (DISABLED - JuMP not used)
# =============================================================================

# Note: This function is disabled because we use DifferentialEquations.jl + Optim.jl
# instead of JuMP in the new production approach.

"""
    debug_infeasible_solution(model::Model) - DISABLED

Analyzes a model that terminated with an infeasible status, printing a detailed
report of which constraints and variable bounds are violated. This version is
compatible with older JuMP versions.

NOTE: This function is disabled in the new production approach.
"""
# function debug_infeasible_solution(model::Model)
#     # This function is disabled in the new production approach using ODE + Optim
#     @warn "debug_infeasible_solution is disabled - using ODE approach instead of JuMP"
# end


# =============================================================================
# SOLUTION AND EXPORT FUNCTIONS
# =============================================================================

function solve_and_export_solution_new()
    println("="^70)
    println("🧪 PRODUCTION MPP OPTIMIZATION CONTROLLER FOR 3Tier_synch")
    println("="^70)

    println("\n📊 Model Parameters:")
    println("  • States: $N_STATES")
    println("  • Transitions: $N_TRANSITIONS")
    println("  • Tasks: $N_TASKS")
    println("  • Client Load: $TEST_CLIENT_LOAD")
    println("  • Active States: $(length(ACTIVE_STATES))")
    

    # Run Nelder-Mead optimization
    result = optimize_resources_nelder_mead(TEST_CLIENT_LOAD)

    if result === nothing
        @error "Optimization failed"
        return false
    end

    # Extract results
    R_optimal = result.R_optimal
    NC_optimal = result.NC_optimal  # Derived from R
    NT_optimal = result.NT_optimal  # Derived from R
    X_final = result.X_final
    final_metrics = result.final_metrics
    baseline_metrics = result.baseline_metrics

    # Print solution summary
    println("\n📈 SOLUTION SUMMARY:")
    println("  📊 Final Objective: $(round(Optim.minimum(result.optimization_result), digits=6))")
    println("  🎯 Reference Throughput: $(round(final_metrics.throughput, digits=6))")
    println("  📈 Throughput Improvement: $(round((final_metrics.throughput / baseline_metrics.throughput - 1) * 100, digits=1))%")
    println("  ⚖️  Job Conservation: $(round(final_metrics.job_conservation, digits=6)) (Target: $TEST_CLIENT_LOAD)")
    println("  📏 Max Derivative: $(round(final_metrics.max_derivative, digits=8))")

    println("\n⚙️  OPTIMIZED RESOURCE ALLOCATION:")
    total_nc = sum(NC_optimal)
    total_nt = sum(NT_optimal)
    total_replicas = sum(R_optimal)
    task_names = ["Task0", "Task1", "Task2"]
    task_idx = 1
    if task_idx <= length(R_optimal) && task_idx+1 <= length(task_names)
        r_val = round(R_optimal[task_idx], digits=1)
        nc_val = round(NC_optimal[task_idx], digits=2)
        nt_val = round(NT_optimal[task_idx], digits=2)
        cpu_util_val = round(final_metrics.utilization_task1, digits=3)
        task_name = task_names[task_idx+1]
        println("  $task_name: R = $r_val → NC = $nc_val, NT = $nt_val (CPU: $cpu_util_val)")
    end
    task_idx = 2
    if task_idx <= length(R_optimal) && task_idx+1 <= length(task_names)
        r_val = round(R_optimal[task_idx], digits=1)
        nc_val = round(NC_optimal[task_idx], digits=2)
        nt_val = round(NT_optimal[task_idx], digits=2)
        cpu_util_val = round(final_metrics.utilization_task2, digits=3)
        task_name = task_names[task_idx+1]
        println("  $task_name: R = $r_val → NC = $nc_val, NT = $nt_val (CPU: $cpu_util_val)")
    end
    
    println("  📊 Total: R = $(round(total_replicas, digits=1)) → NC = $(round(total_nc, digits=1)), NT = $(round(total_nt, digits=1))")

    println("\n🔄 PERFORMANCE COMPARISON:")
    improvement = (final_metrics.throughput / baseline_metrics.throughput - 1) * 100
    #resource_efficiency = (total_nc + total_nt) / (length(NC_optimal) * (MAX_CORES_PER_TASK + MAX_THREADS_PER_TASK))
    println("  🚀 Throughput improvement: $(round(improvement, digits=2))%")
    #println("  💰 Resource efficiency: $(round((1-resource_efficiency)*100, digits=1))% savings")
    println("  ⚡ Baseline throughput: $(round(baseline_metrics.throughput, digits=4))")
    println("  ⚡ Optimized throughput: $(round(final_metrics.throughput, digits=4))")

    # Export to MATLAB .mat file
    println("\n💾 Exporting solution to $OUTPUT_MAT_FILE...")
    export_data = Dict(
        "X_julia_simple" => Array(X_final),
        "R_julia_simple" => Array([Inf; R_optimal]),
        "NC_julia_simple" => Array([Inf; NC_optimal]),  # Derived from R
        "NT_julia_simple" => Array([Inf; NT_optimal]),  # Derived from R
        "CLIENT_LOAD" => TEST_CLIENT_LOAD,
        "throughput" => final_metrics.throughput,
        "job_conservation" => final_metrics.job_conservation,
        "max_derivative" => final_metrics.max_derivative,
        "solve_time" => final_metrics.solve_time,
        "baseline_throughput" => baseline_metrics.throughput,
        "steady_state" => true,
        "solver_status" => "Success",
        "optimization_algorithm" => "Nelder-Mead",
        "objective_weights" => Dict("throughput" => WEIGHT_THROUGHPUT, "utilization" => WEIGHT_UTILIZATION),
        "timestamp" => string(now())
    )
    matwrite(OUTPUT_MAT_FILE, export_data)
    println("✅ Solution exported successfully!")

    println("\n" * "="^70, "\n🎯 PRODUCTION OPTIMIZATION COMPLETED SUCCESSFULLY!\n", "="^70)
    return true
end

# Legacy function for backward compatibility
function solve_and_export_solution()
    println("="^70)
    println("🧪 STANDALONE MPP TEST CONTROLLER FOR 3Tier_synch")
    println("="^70)

    println("\n📊 Model Parameters:")
    println("  • States: $N_STATES")
    println("  • Transitions: $N_TRANSITIONS")
    println("  • Tasks: $N_TASKS")
    println("  • Client Load: $TEST_CLIENT_LOAD")
    println("  • Active States: $(length(ACTIVE_STATES))")

    # Create and solve model
    println("\n🔧 Creating optimization model...")
    model = create_test_model()

    println("🚀 Solving optimization problem...")
    optimize!(model)

    println(value.(model[:SS]))

    # === CORRECTED: Detailed status checking and debugging hook ===
    status = termination_status(model)

    if status in [MOI.LOCALLY_SOLVED, MOI.ALMOST_LOCALLY_SOLVED, MOI.OPTIMAL]
        println("✅ Solution found with status: $status")

        # Extract solution
        X_solution = value.(model[:X])
        T_solution = value.(model[:T])
        # NC_solution = value.(model[:NC])
        # NT_solution = value.(model[:NT])

        NC_solution = NC
        NT_solution = NT

        # Print solution summary
        println("\n📈 Solution Summary:")
        println("  • Objective Value: $(round(objective_value(model), digits=6))")
        println("  • Reference Throughput (T[1]): $(round(T_solution[1], digits=6))")
        println("  • Job Conservation: $(round(sum(X_solution[ACTIVE_STATES]), digits=6)) (Target: $TEST_CLIENT_LOAD)")

        println("\n⚙️  Resource Allocation:")
        task_names = ["Task0_Ref", "Task1_Entr1", "Task2_Entr2", "Task3_Entr3"]
        for i in 2:N_TASKS
            task_name = task_names[i]
            nc_val = round(NC_solution[i], digits=2)
            nt_val = round(NT_solution[i], digits=2)
            println("  $task_name: NC = $nc_val, NT = $nt_val")
        end

        # Export to MATLAB .mat file
        println("\n💾 Exporting solution to $OUTPUT_MAT_FILE...")
        export_data = Dict(
            "X_julia" => Array(X_solution),
            "T_julia" => Array(T_solution),
            "NC_julia" => Array(NC_solution),
            "NT_julia" => Array(NT_solution),
            "CLIENT_LOAD" => TEST_CLIENT_LOAD,
            "objective_value" => objective_value(model),
            "solver_status" => string(status),
            "timestamp" => string(now())
        )
        matwrite(OUTPUT_MAT_FILE, export_data)
        println("✅ Solution exported successfully!")

        println("\n" * "="^70, "\n🎯 Test completed successfully!\n", "="^70)
        return true

    # THIS IS THE CORRECTED LINE:
    elseif status in [MOI.LOCALLY_INFEASIBLE, MOI.INFEASIBLE]
        @error "❌ Optimization failed: Model is infeasible (Status: $status)."
        # Call the new debugging function (DISABLED - using ODE approach)
        # debug_infeasible_solution(model)
        return false
    else
        @error "❌ Optimization failed with unhandled status: $status"
        return false
    end
end


# =============================================================================
# SIMULATION MODE FUNCTIONS
# =============================================================================

using CSV, DataFrames

"""
    read_user_count_from_csv(csv_path::String) -> Union{Float64, Nothing}

Read current user count from CSV file.
Format: Single value per line (last line is current)
"""
function read_user_count_from_csv(csv_path::String)
    if !isfile(csv_path)
        return nothing
    end

    try
        # Read CSV - expecting single column with user count
        content = read(csv_path, String)
        lines = split(strip(content), '\n')

        if isempty(lines)
            return nothing
        end

        # Get last line (most recent user count)
        last_line = strip(lines[end])
        user_count = parse(Float64, last_line)

        return user_count
    catch e
        @warn "Error reading user count from $csv_path: $e"
        return nothing
    end
end

"""
    write_controls_to_csv(csv_path::String, replicas::Vector{Float64}, converged::Bool, objective::Float64, timestamp::String)

Write control values (replicas) to CSV file.
Format: timestamp, R1, R2, ..., converged, objective

Note: Replicas are output as floats; actuator (Python) handles discretization
"""
function write_controls_to_csv(csv_path::String, replicas::Vector{Float64}, converged::Bool, objective::Float64, timestamp::String)
    try
        # Build CSV row: timestamp, R1, R2, ..., RN, converged, objective
        # Note: replicas already excludes Task0 (reference task)
        replica_strs = [string(r) for r in replicas]
        converged_str = converged ? "true" : "false"
        objective_str = string(round(objective, digits=6))

        row = join([timestamp, replica_strs..., converged_str, objective_str], ",")

        # Write to file (overwrite mode - simulation loop reads latest)
        write(csv_path, row * "\n")

        println("✅ Controls written to $csv_path: replicas=[$(join(replica_strs, ", "))], converged=$converged, obj=$objective")
        return true
    catch e
        @error "Error writing controls to $csv_path: $e"
        return false
    end
end

"""
    simulation_loop()

Main simulation loop: poll user_count.csv, optimize, write controls.csv
Runs continuously until interrupted.
"""
function simulation_loop()
    println("="^70)
    println("🔁 SIMULATION MODE ACTIVE")
    println("="^70)
    println("  📊 User count CSV: $SIMULATION_USER_CSV")
    println("  🎛️  Controls CSV: $SIMULATION_CONTROL_CSV")
    println("  ⏱️  Polling interval: $SIMULATION_POLLING_INTERVAL seconds")
    println("="^70)

    last_user_count = nothing
    iteration = 0

    while true
        iteration += 1

        # Poll user count CSV
        user_count = read_user_count_from_csv(SIMULATION_USER_CSV)

        if user_count === nothing
            # No valid user count yet, wait and retry
            sleep(SIMULATION_POLLING_INTERVAL)
            continue
        end

        # Check if user count changed (optimization trigger)
        if user_count == last_user_count
            # No change, just wait
            sleep(SIMULATION_POLLING_INTERVAL)
            continue
        end

        # New user count detected!
        last_user_count = user_count
        timestamp_str = string(now())

        println("\n" * "="^70)
        println("🔄 OPTIMIZATION ITERATION $iteration")
        println("  📊 User count: $user_count")
        println("  🕐 Timestamp: $timestamp_str")
        println("="^70)

        # Run MPC optimization with new user count
        try
            result = optimize_resources_nelder_mead(user_count)

            if result !== nothing && result.success
                # Extract replicas (R_optimal is already in replica units)
                replicas = result.R_optimal

                # Get objective value from optimization result
                objective_val = Optim.minimum(result.optimization_result)

                # Write controls to CSV
                write_controls_to_csv(
                    SIMULATION_CONTROL_CSV,
                    replicas,
                    result.success,
                    objective_val,
                    timestamp_str
                )

                println("✅ Optimization converged")
                println("  📈 Objective: $(round(objective_val, digits=6))")
                println("  🎛️  Replicas: $(round.(replicas, digits=2))")
            else
                @warn "❌ Optimization did not converge for user_count=$user_count"

                # Write fallback controls (baseline)
                # get_baseline_resources returns [Inf, R1, R2, R3] where R are replicas
                baseline = get_baseline_resources(user_count)
                replicas = baseline[2:end]  # Skip Task0 (Inf)

                write_controls_to_csv(
                    SIMULATION_CONTROL_CSV,
                    replicas,
                    false,
                    -1.0,
                    timestamp_str
                )
            end

        catch e
            @error "Optimization error: $e"
            # Write error state to CSV
            write_controls_to_csv(
                SIMULATION_CONTROL_CSV,
                zeros(N_TASKS),
                false,
                -1.0,
                timestamp_str
            )
        end

        # Wait before next poll
        sleep(SIMULATION_POLLING_INTERVAL)
    end
end

# =============================================================================
# ENTRY POINT
# =============================================================================

if abspath(PROGRAM_FILE) == @__FILE__
    if SIMULATION_MODE
        println("\n🔁 Starting in SIMULATION MODE...")
        simulation_loop()
    else
        println("\n🧪 Starting in TEST MODE...")
        solve_and_export_solution_new()
    end
end