# Full Aircraft Design, Analysis and Optimization Platform
## Technical Development Plan for Codex

## 1. Project Overview

Develop an educational platform that connects aircraft design and software engineering throughout the course. The first deliverable is a Python geometry evaluator. It accepts one user-defined geometry, validates it, and reports its derived dimensions and any issues. Start with a trapezoidal wing that students can check by hand, then extend the evaluator to the horizontal and vertical tails of a conventional aircraft.

Later phases build on the evaluator to teach API integration, software testing, system design, and machine learning through aerodynamic analysis, stability, performance, and optimization. The first optimizer maximizes trimmed lift-to-drag ratio with the stock Bubble Dancer in its initial population. Machine-learning experiments can build on the resulting evaluation data in a later phase.

The platform will use Python as its central orchestration layer. Future solver integrations include:

- **AVL (Athena Vortex Lattice):** The primary and exclusive aerodynamic solver within the optimization loop.
- **MATLAB Aerospace Toolbox:** Complementary aircraft modeling, stability analysis, and computational capabilities.
- **Python:** Aircraft modeling, geometry generation, solver integration, performance calculations, optimization, and application orchestration.

XFOIL is explicitly outside the scope of the initial implementation.

The objective is to create a modular, extensible, and educational software platform that allows users to define a complete aircraft, evaluate its aerodynamic and stability characteristics, and optimize its design subject to aerodynamic, stability, and operational constraints.

This is not intended to be a simple wrapper around AVL. The project must establish a well-defined computational architecture in which aircraft models, solver interfaces, analysis methods, and optimization algorithms are independent components.

### Main principles

1. Python is the central orchestration layer.
2. AVL is the only aerodynamic solver used within the optimization loop.
3. MATLAB is complementary and must not duplicate AVL capabilities unnecessarily.
4. Aeronautical concepts and data structures must be independent of solver-specific implementations.
5. All physical quantities must have explicit units and coordinate conventions.
6. Each computational stage must produce structured, validated outputs.
7. Failed analyses must be distinguishable from physically invalid designs.
8. Optimization must consider aerodynamic efficiency, stability, and operational requirements.
9. The platform must prioritize educational clarity, maintainability, and extensibility.

---

# 2. Overall Architecture

The architecture consists of six major layers.

## 2.1. Domain Layer

Contains the fundamental aeronautical models and concepts.

Examples:

- Aircraft
- Wing
- Horizontal tail
- Vertical tail
- Fuselage
- Airfoil
- Control surface
- Mass properties
- Flight condition
- Aerodynamic coefficients
- Stability derivatives
- Atmospheric conditions

These objects must not depend on AVL or MATLAB.

## 2.2. Geometry Layer

Responsible for generating and validating aircraft geometry.

Responsibilities:

- Parametric aircraft geometry.
- Wing geometry generation.
- Horizontal and vertical tail geometry.
- Fuselage representation.
- Control surface definitions.
- Coordinate transformations.
- Geometric validation.
- Conversion to AVL-compatible geometry.

The internal representation must remain independent of AVL file formats.

## 2.3. Infrastructure Layer

Responsible for communication with external computational tools.

Components:

- AVL adapter.
- MATLAB Engine adapter.
- File generation and parsing.
- Process execution.
- Error handling.
- Configuration management.

Each adapter must implement a clearly defined interface.

## 2.4. Analysis Layer

Contains the mathematical models and engineering analyses.

Responsibilities:

- Aerodynamic analysis.
- Trim analysis.
- Static stability.
- Dynamic stability.
- Performance analysis.
- Stall speed estimation.
- Operational envelope evaluation.

The analysis layer must consume standardized data structures rather than solver-specific files.

## 2.5. Optimization Layer

Responsible for:

- Design variables.
- Objective functions.
- Constraints.
- Optimization algorithms.
- Candidate evaluation.
- Convergence criteria.
- Results tracking.
- Optimization history.

## 2.6. Presentation Layer

Provides an educational interface for users to:

- Define aircraft configurations.
- Configure flight conditions.
- Execute analyses.
- Visualize aerodynamic results.
- Inspect stability characteristics.
- Evaluate performance.
- Run optimization studies.
- Compare aircraft configurations.

The presentation layer must remain independent of solver implementations.

---

# 3. Aircraft Modeling

The platform must represent a complete conventional fixed-wing aircraft.

## 3.1. Aircraft Components

### Wing

- Span.
- Root and tip chord.
- Taper ratio.
- Sweep.
- Dihedral.
- Incidence.
- Airfoil distribution.
- Twist distribution.
- Geometric reference position.

### Horizontal Tail

- Span.
- Root and tip chord.
- Sweep.
- Incidence.
- Airfoil.
- Position relative to the aircraft reference frame.

### Vertical Tail

- Height.
- Root and tip chord.
- Sweep.
- Airfoil.
- Position.

### Fuselage

- Length.
- Maximum diameter or height.
- Cross-sectional geometry.
- Position relative to the aircraft reference frame.

### Control Surfaces

- Ailerons.
- Elevators.
- Rudder.
- Flaps, if applicable.

### Mass Properties

- Total mass.
- Center of gravity.
- Moments of inertia.
- Products of inertia.

The architecture should allow additional components and aircraft configurations to be introduced without modifying the fundamental aircraft abstraction.

## 3.2. Geometry Representation

Represent geometry in a common aircraft frame defined by the platform. Each lifting surface is described by ordered sections from root to tip, with leading-edge positions and chords. Use the following conventions for the first evaluator.

| Quantity | Internal convention |
| --- | --- |
| Reference origin | Leading edge of the main wing at the centerline. |
| Axes and positive directions | Right-handed frame. `+x` points aft, `+y` toward the aircraft's right wing, and `+z` upward. |
| Units | Lengths in meters, areas in square meters, and geometry input angles in degrees. Convert to radians for trigonometric calculations. |
| Angle signs | Positive leading-edge sweep moves the leading edge aft toward the tip. Positive dihedral raises the tip. Positive incidence means the leading edge is raised relative to the trailing edge, and positive twist increases local incidence relative to the root. |
| Surface orientation | Model symmetric wing and horizontal tail geometry using the right half mirrored across `y = 0`. Model the vertical tail with sections running upward from its root. |
| Reference area, `S_ref` | Main wing planform area projected onto the `xy` plane, including both halves. |
| Reference span, `b_ref` | Full projected span of the main wing along the `y` axis. |
| Reference chord, `c_ref` | Mean aerodynamic chord of the projected main wing planform. |

Derive the reference dimensions from the geometry. For a symmetric trapezoidal wing with projected root and tip chords of 1.0 m and 0.5 m and a projected semispan of 2.0 m, the reference span is 4.0 m, the reference area is 3.0 m², and the mean aerodynamic chord is approximately 0.778 m. The aspect ratio is then `b_ref² / S_ref`, approximately 5.33.

When AVL or MATLAB integration is added, verify each tool interface's conventions. Its adapter owns the conversion of positions, axes, units, and angle signs wherever the conventions differ. Geometry validation and reference calculations use the platform frame.

## 3.3. Geometry Validation

For the first evaluator, check that dimensions are finite and positive, sections follow the declared orientation, and the reference dimensions can be derived from the input geometry. Return issues with the affected component and field. As the input model expands, add checks for:

- Negative or zero dimensions.
- Invalid taper ratios.
- Invalid wing and tail positioning.
- Intersecting or inconsistent surfaces.
- Invalid airfoil geometries.
- Inconsistent reference dimensions.
- Invalid mass properties.

Geometrically invalid candidates must be rejected before invoking AVL.

---

# 4. AVL Integration

AVL is the primary and exclusive aerodynamic solver in the optimization loop.

It will be used for three-dimensional aircraft aerodynamic analysis through the Vortex Lattice Method.

## 4.1. Input Contract

The AVL adapter must receive:

- Complete aircraft geometry.
- Wing geometry.
- Horizontal and vertical tail geometry.
- Fuselage representation, where applicable.
- Control surface definitions.
- Flight conditions.
- Aircraft mass properties.
- Reference geometry.

## 4.2. Geometry Generation

Generate the appropriate AVL geometry file.

Generate mass and inertia information when required.

The geometry generator must translate the internal aircraft model into the AVL input format.

It must also handle:

- Surface positioning.
- Section definitions.
- Chord and span discretization.
- Control surface definitions.
- Airfoil section geometry where relevant.
- Coordinate transformations.

The geometry generator must be independently testable.

## 4.3. Execution

AVL must be executed as an external process.

The adapter must:

1. Generate the required input files.
2. Execute AVL.
3. Configure flight conditions.
4. Request aerodynamic outputs.
5. Request stability derivatives.
6. Request trim calculations when applicable.
7. Parse generated results.
8. Validate the results.
9. Capture stdout, stderr, and exit status.

Preserve solver outputs for debugging and reproducibility.

## 4.4. Output Contract

Return structured data containing, where applicable:

- Lift coefficient.
- Drag coefficient.
- Side force coefficient.
- Pitching moment coefficient.
- Rolling moment coefficient.
- Yawing moment coefficient.
- Stability derivatives.
- Control derivatives.
- Spanwise aerodynamic distributions.
- Trim conditions.
- Aircraft force and moment information.

The adapter must distinguish between:

- Aerodynamic coefficients.
- Dimensional aerodynamic derivatives.
- Nondimensional aerodynamic derivatives.
- Stability derivatives.
- Control derivatives.

Do not assume these quantities are interchangeable.

## 4.5. AVL Limitations

AVL is based on potential-flow aerodynamic methods.

Document its limitations regarding:

- Viscous effects.
- Flow separation.
- Stall.
- Compressibility.
- Fuselage aerodynamics.
- Nonlinear aerodynamic behavior.

Do not interpret AVL results as high-fidelity CFD results.

The optimization framework must account for these limitations.

---

# 5. MATLAB Aerospace Toolbox Integration

MATLAB will provide complementary computational capabilities for aircraft modeling and stability analysis.

Python must communicate with MATLAB through the MATLAB Engine API for Python.

## 5.1. Input Contract

The MATLAB adapter must receive standardized aircraft parameters and aerodynamic data.

Examples:

- Aircraft mass.
- Center of gravity.
- Moments of inertia.
- Reference wing area.
- Mean aerodynamic chord.
- Wingspan.
- Flight speed.
- Air density.
- Aerodynamic coefficients.
- Stability derivatives.

## 5.2. Computational Responsibilities

Investigate the appropriate use of MATLAB Aerospace Toolbox for:

- Aircraft modeling.
- Coordinate transformations.
- Static stability analysis.
- Dynamic stability analysis.
- State-space representation.
- Eigenvalue analysis.
- Aircraft response analysis.

The exact MATLAB functions and toolbox capabilities must be verified against the installed MATLAB version and official documentation.

Do not assume that all stability calculations are natively provided by Aerospace Toolbox.

Where necessary, implement the mathematical models explicitly in MATLAB.

## 5.3. Execution Contract

The MATLAB adapter must:

1. Convert Python data structures into MATLAB-compatible inputs.
2. Call the appropriate MATLAB functions.
3. Capture outputs.
4. Convert MATLAB results into Python data structures.
5. Validate the returned results.

MATLAB integration should be modular and optional for the initial AVL-only optimization loop.

It must not introduce a second independent aerodynamic model that conflicts with AVL results.

If MATLAB is used to evaluate a candidate, its execution and results must be traceable to the corresponding aircraft configuration and flight condition.

---

# 6. Aerodynamic and Stability Analysis

## 6.1. Aerodynamic Analysis

Use AVL results to evaluate:

- Lift.
- Drag.
- Lift-to-drag ratio.
- Pitching moment.
- Lateral and directional aerodynamic coefficients.
- Spanwise loading.
- Aerodynamic behavior across different flight conditions.

The analysis module must provide a consistent aerodynamic data model.

## 6.2. Trim Analysis

Evaluate aircraft equilibrium under specified flight conditions.

Consider:

- Angle of attack.
- Elevator deflection.
- Rudder deflection.
- Aileron deflection, where applicable.
- Force equilibrium.
- Moment equilibrium.

The aircraft must satisfy the required equilibrium conditions before its performance and stability are evaluated at that flight condition.

Clearly document the variables and equations used for trim.

## 6.3. Static Stability

Evaluate longitudinal and lateral-directional static stability.

Consider:

- Longitudinal static stability.
- Pitching moment behavior.
- Directional static stability.
- Lateral static stability.
- Static margin.
- Neutral point.

The analysis must use consistent reference geometry and coordinate conventions.

## 6.4. Dynamic Stability

Develop the mathematical models necessary to evaluate aircraft dynamic behavior.

### Longitudinal Dynamics

- Short-period mode.
- Phugoid mode.

### Lateral-Directional Dynamics

- Dutch roll.
- Roll subsidence.
- Spiral mode.

Use aerodynamic derivatives obtained from AVL, together with mass properties and flight conditions, to construct the relevant linearized equations of motion.

Calculate:

- State-space matrices.
- Eigenvalues.
- Natural frequencies.
- Damping ratios.
- Dynamic mode classification.

MATLAB may be used for state-space modeling and eigenvalue analysis.

The mathematical models must document their assumptions and distinguish between dimensional and nondimensional derivatives.

---

# 7. Performance Analysis

Performance analysis is a fundamental component of the optimization framework.

Create a dedicated `PerformanceAnalysis` module.

## 7.1. Atmospheric Model

Implement an atmospheric model that calculates:

- Temperature.
- Pressure.
- Density.
- Dynamic viscosity.
- Speed of sound.

Use altitude and atmospheric assumptions as inputs.

The model must provide consistent atmospheric conditions to all computational modules.

## 7.2. Stall Speed Estimation

Implement stall speed estimation using:

\[
V_{stall} =
\sqrt{\frac{2W}{\rho S C_{L_{\max}}}}
\]

Where:

- \(W\): Aircraft weight.
- \(\rho\): Air density.
- \(S\): Reference wing area.
- \(C_{L_{\max}}\): Maximum lift coefficient.

### Important Limitation

AVL does not predict flow separation or stall.

Therefore, do not interpret the maximum lift coefficient calculated by AVL as the physical maximum lift coefficient of the aircraft.

The platform must implement a separate, explicitly documented methodology for estimating or supplying \(C_{L_{\max}}\).

Potential approaches:

- Experimental aerodynamic data.
- Empirical correlations.
- User-provided maximum lift coefficient.
- A configurable preliminary aerodynamic model.

The selected methodology must account for aircraft configuration and, when applicable, flap settings.

Every stall speed result must include its underlying assumptions and the source of its \(C_{L_{\max}}\) value.

The optimization must not claim a validated stall speed when only an unverified estimate is available.

## 7.3. Additional Performance Metrics

Where appropriate, calculate:

- Lift-to-drag ratio.
- Minimum drag.
- Cruise performance.
- Maximum lift under the adopted aerodynamic model.
- Stall speed.
- Operational speed margins.
- Climb and glide performance when sufficient propulsion and aerodynamic data are available.

Do not implement propulsion-dependent performance metrics without a propulsion model.

---

# 8. Optimization Framework

The optimization engine must be independent of AVL, MATLAB, and the analysis modules.

AVL will be the only aerodynamic solver executed within the optimization loop.

## 8.1. Design Variables

Potential design variables include:

- Wingspan.
- Root chord.
- Taper ratio.
- Aspect ratio.
- Sweep.
- Dihedral.
- Wing twist.
- Horizontal tail area.
- Vertical tail area.
- Tail arm.
- Tail incidence.
- Control surface dimensions.
- Center of gravity, where physically justified.

The design variables must be configurable, with upper and lower bounds.

Not all variables need to be optimized simultaneously.

Start with a small number of variables and progressively increase the dimensionality of the optimization problem.

## 8.2. Objective Functions

Initial objective:

**Maximize trimmed lift-to-drag ratio at a specified glide speed.** Solve for steady unpowered glide at that speed, including force balance and moment trim. Rank only candidates that satisfy the configured AVL trim and stability checks by AVL's `CLtot / CDtot`.

\[
\max \frac{L}{D}
\]

The operating condition at which this objective is evaluated must be clearly defined.

Future objectives may include:

- Minimize drag.
- Minimize aircraft mass.
- Improve stability characteristics.
- Optimize cruise performance.
- Multi-objective optimization.

## 8.3. Constraints

Organize constraints into three categories.

### Aerodynamic Constraints

- Minimum required lift.
- Maximum allowable drag, if specified.
- Valid aerodynamic solution.
- Required lift coefficient at the operating condition.

### Stability Constraints

- Minimum and maximum static margin.
- Longitudinal static stability.
- Directional stability.
- Lateral stability.
- Dynamic stability requirements.
- Trim feasibility.

### Operational Constraints

- Maximum allowable stall speed.
- Minimum cruise speed.
- Operational speed margins.
- Geometric and mass limitations.

## 8.4. Stall Speed Constraint

Include stall speed as a mandatory design constraint.

For example:

\[
V_{stall} \leq V_{stall,\max}
\]

The maximum allowable stall speed must be a user-defined design requirement.

If an approach speed requirement is defined, it may also be evaluated using:

\[
V_{approach} \geq kV_{stall}
\]

The factor \(k\) must be configurable and justified by the applicable design requirements.

Do not hardcode arbitrary regulatory requirements.

## 8.5. Candidate Evaluation

Implement a dedicated `CandidateEvaluator`.

Its responsibilities:

1. Receive a design candidate.
2. Validate the aircraft geometry.
3. Generate the AVL input files.
4. Execute AVL.
5. Validate the aerodynamic results.
6. Execute trim analysis when required.
7. Execute stability analysis.
8. Execute performance analysis.
9. Evaluate objective functions.
10. Evaluate constraints.
11. Return a structured candidate evaluation.

The candidate evaluator must distinguish between:

- Valid candidate.
- Invalid geometry.
- Solver execution failure.
- Numerical convergence failure.
- Trim failure.
- Stability constraint violation.
- Performance constraint violation.

Do not silently replace failed results with zero.

Use the earlier [AVL-Optimization experiment](https://github.com/LorenzaBriz0t0/AVL-Optimization) as a reference for isolated AVL runs, output parsing, trim residual checks, and baseline comparisons. The evaluator returns the measured quantities and the margin for each constraint. The search strategy consumes those results to compare candidates.

## 8.6. Optimization Algorithms

Use the same candidate evaluator for the baseline, evaluator checks, and optimization trials.

Use a three-point wingspan sweep to verify that the evaluator preserves wing area, re-trims each candidate, and reproduces the stock result at the center point.

For the first optimization study, use SciPy differential evolution over bounded span and taper multipliers. Seed the initial population with the unmodified Bubble Dancer at `(1.0, 1.0)` and sample the remaining population within the bounds. Derive section chords to preserve the stock wing area. Use common airspeed and density and hold mass, center of gravity, and inertia fixed for the initial geometry study. Re-trim and assess every candidate in AVL. Pass the AVL shortlist to Aerospace Toolbox on the host and check it in descending lift-to-drag ratio at the same speed and pitch attitude. Declare the first candidate that passes both solver checks as the winner. If the shortlist is exhausted, report that the study found no winner. Report the change in lift-to-drag ratio from stock and the number of evaluations.

The optimization engine must support:

- Design variable bounds.
- Objective functions.
- Constraints.
- Candidate evaluation.
- Convergence criteria.
- Evaluation budgets.
- Optimization history.
- Best candidate tracking.

Implement caching for previously evaluated configurations.

Cache keys must account for all parameters that influence the computational results, including flight conditions and solver settings.

---

# 9. Data Contracts

Define explicit, solver-independent Python data structures.

Initial conceptual examples:

```python
@dataclass
class FlightCondition:
    altitude: float
    velocity: float
    alpha: float
    beta: float
    mach: float
    reynolds: float


@dataclass
class AerodynamicResults:
    CL: float
    CD: float
    Cm: float
    CY: float
    Cl: float
    Cn: float


@dataclass
class StabilityResults:
    longitudinal_derivatives: dict
    lateral_derivatives: dict
    state_matrix: object
    eigenvalues: object


@dataclass
class PerformanceResults:
    stall_speed: float
    lift_to_drag_ratio: float
    max_lift_coefficient: float
    cl_max_source: str


@dataclass
class CandidateEvaluation:
    valid: bool
    objective_value: float
    constraints: dict
    aerodynamic_results: AerodynamicResults
    stability_results: StabilityResults
    performance_results: PerformanceResults
```

These are conceptual examples. Refine the schemas according to actual computational requirements.

Use explicit units and consider a dedicated unit-management library.

Avoid ambiguous public interfaces.

Document all coordinate conventions and sign conventions.

---

# 10. Software Engineering Requirements

## 10.1. Modularity

Keep domain models, geometry generation, solver adapters, analysis modules, optimization algorithms, and presentation components separated.

## 10.2. Testing

Implement:

- Unit tests for domain models.
- Unit tests for geometry generation.
- Tests for AVL input generation.
- Tests for AVL output parsing.
- Integration tests for AVL execution.
- Tests for MATLAB Engine communication.
- Tests for performance calculations.
- Tests for stability models.
- End-to-end pipeline tests.
- Optimization tests using deterministic mock solvers.

External solvers should be mockable so most tests can run without MATLAB or AVL installations.

## 10.3. Error Handling

Create meaningful exceptions for:

- SolverNotFoundError.
- SolverExecutionError.
- SolverConvergenceError.
- InvalidGeometryError.
- InvalidFlightConditionError.
- TrimFailureError.
- DataContractError.
- InvalidCandidateError.

## 10.4. Reproducibility

Store:

- Aircraft configuration.
- Flight conditions.
- Solver version.
- Solver settings.
- Atmospheric assumptions.
- Stability analysis settings.
- Stall speed estimation methodology.
- Optimization settings.
- Execution metadata.
- Results.

Each analysis should be reproducible from its configuration.

## 10.5. Documentation

Document:

- Installation.
- Dependencies.
- Solver configuration.
- Data contracts.
- Computational assumptions.
- Coordinate conventions.
- Units.
- Mathematical models.
- Optimization methodology.
- Known limitations.

---

# 11. Proposed Project Structure

Use the following as an initial proposal.

```text
aircraft-platform/
│
├── src/
│   └── aircraft_platform/
│       │
│       ├── domain/
│       │   ├── aircraft.py
│       │   ├── wing.py
│       │   ├── airfoil.py
│       │   ├── fuselage.py
│       │   ├── empennage.py
│       │   ├── control_surface.py
│       │   ├── mass_properties.py
│       │   └── flight_conditions.py
│       │
│       ├── geometry/
│       │   ├── generator.py
│       │   ├── validation.py
│       │   └── transformations.py
│       │
│       ├── solvers/
│       │   ├── base.py
│       │   ├── avl/
│       │   │   ├── adapter.py
│       │   │   ├── geometry_generator.py
│       │   │   ├── input_generator.py
│       │   │   └── output_parser.py
│       │   │
│       │   └── matlab/
│       │       ├── adapter.py
│       │       └── functions/
│       │
│       ├── analysis/
│       │   ├── aerodynamics.py
│       │   ├── trim.py
│       │   ├── static_stability.py
│       │   ├── dynamic_stability.py
│       │   ├── performance.py
│       │   └── atmosphere.py
│       │
│       ├── pipeline/
│       │   ├── workflow.py
│       │   └── execution.py
│       │
│       ├── optimization/
│       │   ├── variables.py
│       │   ├── objectives.py
│       │   ├── constraints.py
│       │   ├── evaluator.py
│       │   └── optimizer.py
│       │
│       ├── infrastructure/
│       │   ├── process_manager.py
│       │   ├── file_manager.py
│       │   ├── cache.py
│       │   └── configuration.py
│       │
│       └── visualization/
│
├── matlab/
│   └── stability/
│
├── tests/
│   ├── unit/
│   ├── integration/
│   └── end_to_end/
│
├── examples/
├── docs/
├── pyproject.toml
└── README.md
```

---

# 12. Development Roadmap

Implement the project incrementally.

## Phase 0 — Technical Discovery

Before implementing the geometry evaluator:

1. Inspect the existing repository.
2. Identify existing implementations and dependencies.
3. Document the internal coordinate system and unit conventions.
4. Define the first geometry input, validation rules, and report.
5. Identify hand-calculated reference cases.

Deliverables:

- Technical assessment.
- Dependency inventory.
- Initial architecture document.
- Identified technical risks.
- Geometry evaluator contract and reference cases.

Verify AVL and MATLAB installations, toolboxes, interfaces, and solver capabilities before their respective integration phases. Define the stall speed methodology before implementing performance analysis.

## Phase 1 — Domain Modeling

Begin with the geometry types needed to describe a trapezoidal wing. Extend the domain model as later phases require the following:

- Aircraft.
- Wing.
- Airfoil.
- Horizontal tail.
- Vertical tail.
- Fuselage.
- Control surfaces.
- Mass properties.
- Flight conditions.
- Atmospheric conditions.

Establish coordinate conventions and unit handling.

Deliverable: A validated, solver-independent aircraft model.

## Phase 2 — Geometry Evaluator

Accept one user-defined geometry, validate it, and return normalized geometry, derived dimensions, and a structured list of issues. Begin with a symmetric trapezoidal wing, then add horizontal and vertical tails.

Verify the first implementation using hand calculations for a valid wing and an input with an invalid dimension. Complete this phase in Python with no external solver dependency.

Deliverable: A working evaluator for the initial aircraft geometry model.

## Phase 3 — AVL Adapter

Implement:

- AVL input generation.
- Aircraft geometry file generation.
- Mass file generation.
- Process execution.
- Flight condition configuration.
- Output parsing.
- Stability derivative extraction.
- Trim analysis integration.

Use the published Bubble Dancer zero-bank case as the first end-to-end reference. Capture authentic `FT` and `ST` reports from AVL, verify the requested lift and moment residuals, and use those reports as parser fixtures. Resolve control names from each report so that control indices follow the aircraft definition.

Deliverable: A working Python interface for complete-aircraft aerodynamic analysis.

## Phase 4 — Stability and Performance Analysis

Implement:

- Static stability.
- Dynamic stability.
- Trim analysis.
- Atmospheric model.
- Stall speed estimation.
- Performance metrics.

Validate mathematical models using reference cases.

Deliverable: A complete analysis layer.

## Phase 5 — Integrated Analysis Pipeline

Connect the domain model, geometry generator, AVL adapter, and analysis modules.

Implement error handling, result consolidation, and reproducibility.

MATLAB integration may be added for complementary stability analysis.

Deliverable: An end-to-end aircraft analysis pipeline.

## Phase 6 — Optimization

Implement:

- Design variables.
- Objective functions.
- Constraints.
- Candidate evaluator.
- Optimization algorithms.
- Caching.
- Convergence tracking.

Verify the evaluator with the Bubble Dancer wingspan sweep and then run the seeded optimization defined in section 8.6. Compare trimmed lift-to-drag ratio, trim residuals, control deflections, and stability margins against the stock aircraft. Record the stall speed constraint as unevaluated for any candidate without an applicable maximum lift coefficient.

Deliverable: A functional aircraft optimization framework.

## Phase 7 — Educational Interface

Develop the user interface and visualization capabilities.

Prioritize interpretability and transparency of the mathematical models.

Deliverable: An educational aircraft analysis and optimization application.

---

# 13. Instructions for Codex

Work as a senior software engineer with experience in computational engineering, aerospace engineering, and scientific software architecture.

Follow these instructions:

1. Begin by inspecting the existing repository.
2. Do not immediately generate the entire project.
3. First produce a technical assessment and implementation plan based on the actual repository.
4. Identify missing information and technical uncertainties.
5. Verify AVL interfaces against official documentation and actual installed software.
6. Never fabricate AVL commands, file formats, MATLAB functions, or toolbox capabilities.
7. Do not introduce XFOIL into the initial architecture.
8. AVL must remain the only aerodynamic solver in the optimization loop.
9. MATLAB must remain a complementary module.
10. Implement each phase independently.
11. After each phase, provide a summary of implementation, tests, and remaining limitations.
12. Prioritize explicit contracts and type-safe interfaces.
13. Avoid unnecessary abstractions and overengineering.
14. Keep the software understandable for engineering students.
15. Preserve mathematical traceability: users must be able to understand where computed results originate.
16. Clearly document all assumptions and limitations of the Vortex Lattice Method.
17. Never claim that AVL directly predicts physical stall.
18. Never use an unverified maximum lift coefficient as a validated stall prediction.

**First task:** Inspect the existing workspace and define the input, validation rules, and report for the trapezoidal-wing evaluator. Verify external solver capabilities when preparing the corresponding integration phases.
