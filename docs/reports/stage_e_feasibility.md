# Tracking-error attribution and actuator compensation feasibility

## Residual tracking error before compensation

On six actuator-study development draws, supplying true states to the original controller reduced mean post-onset position RMSE from 0.1242 to 0.1022 m for the strong actuator model with a T2 fault. Matched actuators with the same fault gave 0.0799 and 0.0378 m respectively. The residual strong-minus-matched difference under true feedback was 0.0644 m. Navigation contributes in both conditions, and eliminating its error leaves a large actuator-dependent penalty. The earlier actuator-study faulted cases had an aiding outage. The isolated fault families use continuous normal aiding. [Actuator mismatch and replay timing results](stage_d_report.md) · [Compensation feasibility protocol](../protocols/stage_e_gate_protocol.md)

The strong mismatch changes the lag, dead zone and static command-to-shaft map. Separate actuator-model interventions added mean post-onset error of 0.0001 m for lag alone, 0.0142 m for the dead zone alone and 0.0271 m for the exponent alone, relative to matched faulted E with estimated navigation. The full combination added 0.0443 m. The static response changes carry the largest individual tracking penalties on this trajectory. Each change produces a new closed-loop command history, so their differences cannot be added to recover the full response. [Mechanism pairs](../../results/stage_d/mechanism_pairs.csv)

For the faulted strong actuator trials the requested-minus-applied scaled wrench RMS was 0.703. Nominal allocation contributed 0.013 RMS and commanded-minus-nominal-shaft response contributed 0.053. Error in physical shaft response and loss at the physical shaft contributed 0.402 and 0.361 RMS respectively. Directions and correlations matter. The matched-actuator fault retained a loss term of 0.319. This evidence rules out a large nominal numerical allocation residual as the leading explanation. Unit-health allocation also sends the wrong thrust combination for the true changed plant. The latter contribution encompasses model mismatch and unavailable fault information, even when the numerical allocator meets its own objective. [Physical wrench decomposition](../../results/stage_d/mechanisms.csv)

## How much of that wrench could the vehicle produce?

The control interval is 20 ms, with four 5 ms RK4 plant steps under one constant thruster command. Let $q$ be the requested body wrench and $S$ the allocator scale matrix with diagonal $(100,100,100,40,40,70)$ in N and N·m. For an attainable set $W$ the reported distance is $\min_{w\in W}\|S^{-1}(q-w)\|_2$. The nested sets below use the known health and true actuator law **offline**. Distances are calculated independently for each hold and summarized as root mean square across holds. The intervention does not change the recorded trajectory.

1. **Steady-state authority.** Each scalar actuator can reach the entire interval between its static map at the negative and positive command limits. The continuous monotone map includes its dead zone and reaches both physical endpoint values. Mapping the Cartesian product of those intervals through the known health and geometry gives the true steady-state wrench set at that epoch.
2. **Next endpoint with immediate command changes.** Start at the recorded true shaft state. Propagate the low and high commands through the same rate-limited lag and RK4 integration as the plant. The shaft response is monotone in the held command at the integration steps used here. The resulting endpoints bound exactly the continuously attainable interval per thruster. This removes only the allocator's command slew restriction for the counterfactual.
3. **Next endpoint with all constraints.** Intersect each static command interval with the command slew box centered on the preceding issued command, then propagate its endpoints as above. Independent thruster inputs and the linear health and geometry map give a product of two three-dimensional zonotopes in scaled wrench coordinates. Each of the two banks has four generators. Each generator pair defines opposite support parallelograms. For an exterior target, minimizing the squared Euclidean distance on those faces, including their edges, gives the closest reachable wrench. For an interior target the distance is zero. The squared distances of the two bank projections add.
4. **Observed next endpoint.** Score the recorded applied wrench at the next control tick against this tick's held request. A hold crossing a change in health is excluded. Post-onset holds from 15 s inclusive to 40 s exclusive all have constant health here. Actual command propagation checks the reconstruction against the archived endpoint before any distances are reported.

The table uses the four original actuator-study traces available for development seed 8501 at 20 N excitation with estimated feedback. Each row contains 1,250 post-onset or corresponding healthy holds. Only one seed has archived high-rate records. The independent box-constrained least-squares calculation on the same endpoints recovered the four RMS columns to displayed precision. The largest reconstructed endpoint component error was below $1.5\times 10^{-14}$ N or N·m. [Base MATLAB computation](../../experiments/stage_e/stage_e_authority.m) · Archived trace inputs (research archive) · [Measured distances and constraint occupancy](../../results/stage_e/archived_authority.csv)

| Profile | Steady-state distance | Next endpoint without command slew | Next endpoint with all constraints | Observed endpoint error | Outside next-step set |
|---|---:|---:|---:|---:|---:|
| Healthy matched | 0 | .0044 | .0168 | .0349 | 11.9% |
| Matched actuators, fault | 0 | .2109 | .2956 | .3238 | 96.2% |
| Healthy strong actuator mismatch | 0 | .1314 | .3550 | .3809 | 100% |
| Strong actuator mismatch, fault | 0 | .5324 | .6719 | .6894 | 100% |

No recorded command reached a static limit during these holds. At least one commanded thruster reached its slew limit on 0.08% of the matched fault holds and 0.40% of the strong mismatch fault holds. Low observed slew-limit occupancy coexists with large slew-constrained distances because the nominal allocator is pursuing the target in an incorrect actuator model. Moving far enough from its chosen command to correct the physical deficit would usually require a larger step. Even permitting an immediate command jump leaves a large dynamic shortfall. Error from a single held request gives neither a bound on trajectory tracking error nor a measure of what earlier bias compensation could achieve. The zone of attainable wrenches changes with the whole history of commands, shaft states and current health.

## Why a slow oracle is informative

For a local translational axis with ideal force delivery and exact state feedback, neglecting rotational coupling and drag-model error gives $\ddot e+k_v\dot e+k_v k_p e=0$. The replay-controller gains put translational natural frequencies near 1.70–1.99 rad/s for this linearization. They provide proportional restoring action against a constant force deficit, with a corresponding persistent position offset. The mission's low-frequency references at 0.157 and 0.314 rad/s leave time for a bounded supplementary command to alter shaft history. The strong plant lag reaches 0.153 s before slew limitation. The short-horizon distances alone cannot establish whether that extra command helps once competent velocity integral feedback is also acting. [Original cascade](../../src/control/fault_tolerant_ctrl.m) · [Dynamics and observer bandwidth](stage_e_math.md)

On archived seed 8501 the normalized actuator deficit $S^{-1}(B f_{nom}-\tau_{applied})$ after onset had RMS 0.307 for matched actuators with a fault, 0.369 for healthy actuator mismatch and 0.675 for faulted actuator mismatch. Passing the complete history through a first-order filter with a 0.35 s time constant at 50 Hz gave post-onset RMS values 0.291, 0.362 and 0.665 respectively. The complementary residuals had RMS 0.092, 0.074 and 0.094. Neither filtering nor these offline RMS values measures the achievable closed-loop gain. The matched healthy signal was zero to numerical precision. The archive uses the 20 N probe. Fresh no-probe comparisons test the chosen operational policy. Source traces (research archive) · [Independent spectral analysis](stage_e_math.md)

The feasibility test uses the same two-second-integral-time PI for paired oracle and reference runs. Only the diagnostic oracle has access to the applied-minus-nominal-shaft wrench from preceding commands. It uses a stable 0.35 s low-pass and a bounded correction through the same allocator. The known health used to calculate geometric distances stays in the scorer. The isolated actuator runs in the controller comparison have matched currents and hydrodynamics. Environmental and hydrodynamic deficits are excluded from this particular oracle. The decision rule, effect size, paired interval and effort allowance were frozen before the fresh outcomes. [Compensation feasibility protocol](../protocols/stage_e_gate_protocol.md) · [Experiment plan](../../results/stage_e/gate_plan.csv)

## Independent paired feasibility comparison

The feasibility comparison completed all 120 scheduled runs. The following six-seed means use the same initial conditions, probe and plant parameters within each comparison. Differences are oracle minus PI. The intervals here enumerate all $6^6$ ordered resamples of the six paired seeds and take the 2.5th and 97.5th percentiles of the mean difference. Under true feedback these draws share the same fault, trajectory and plant and differ mainly in the initial physical state. The very narrow intervals characterize only that restricted experiment. [Feasibility run records](../../results/stage_e/gate) · [Pre-specified plan](../../results/stage_e/gate_plan.csv)

| True-state profile | Original post RMSE, m | PI post RMSE, m | PI + oracle post RMSE, m | Difference, m (paired 95% interval) | Mean paired produced effort ratio |
|---|---:|---:|---:|---:|---:|
| Healthy matched | .00066 | .00530 | .00530 | 0 [0, 0] | 1.000 |
| Fault only | .03822 | .01603 | .00890 | −.00712 [−.007126, −.007123] | 1.001 |
| Healthy strong actuator mismatch | .07561 | .01650 | .01221 | −.00429 [−.004302, −.004275] | 1.123 |
| Fault with strong actuator mismatch | .11246 | .03530 | .02088 | −.01442 [−.014426, −.014407] | 1.117 |

**The true-state feasibility criterion is met for a fault under strong actuator mismatch.** The six post-onset increments span −0.01443 to −0.01440 m, and the effort ratio is below the protocol's 1.20 limit. Mean integrated squared commanded thrust rose from 185,821 to 195,911 N²·s and mean integrated squared produced thrust from 29,093 to 32,493 N²·s. The 15–20 s transient RMSE fell from 0.05980 to 0.03872 m and 25–40 s late RMSE fell from 0.01955 to 0.01344 m. Every requested wrench remained statically attainable. For PI the mean one-step minimum was 0.773 against 0.799 observed. For PI plus oracle these figures were 0.768 and 0.794. The allocator request in each comparison includes its corresponding supplemental control. Persistently large endpoint error against that moving target is compatible with better tracking of the mission.

The matched fault-only arm fell short of the predeclared 0.010 m minimum, despite improving early tracking from 0.03345 to 0.01342 m. Late RMSE changed from 0.00665 to 0.00678 m. Most of the strong-mismatch improvement over the original controller came from adding integral control itself. Healthy matched true-state operation incurred a 0.00464 m post-onset RMSE cost from that PI change. The fault detector's label was absent from allocation, PI and the oracle input in every scored feasibility case.

Estimated-state feedback reduced the apparent value of privileged wrench information. For matched fault only, the mean paired improvement was 0.00207 m with an oracle-minus-PI interval of [−0.00442, +0.00020] m. For strong mismatch with a fault the paired improvement was 0.00516 m [−0.00856, −0.00124] and mean produced effort ratio was 1.164. On one of those six draws the oracle worsened post-onset RMSE by 0.00260 m. The zero-probe, healthy strong-mismatch comparison changed estimated-feedback post-onset RMSE by −0.00090 m [−0.00331, +0.00151]. The differences across matched healthy and fault profiles separate general actuator-model effects from the fault contribution. A single controller with privileged actuator residual is an operating reference, and does not establish an upper bound on all possible control laws.

Proceed to one bounded, navigation-driven observer against this same PI. The evidence specifically supports the possibility of a useful *slow* correction in strong actuator mismatch. It establishes neither general passive fault accommodation nor individual fault identification. Preserve the smaller estimated-feedback margins, the effort increases and the fault-only failure to meet the diagnostic effect threshold in the final assessment. The helper, archival recomputation and all true-state feasibility rows record the steady-state and one-hold distance checks for independent review.

## Access and reproduction

No reserved trial or result was loaded or run. Reading the nominal configuration for thruster geometry also displayed its trailing legacy seed declaration. It was not copied into experimental inputs or used in selecting cohorts. The existing high-rate tapes contain only the named actuator-study draw. To regenerate the archived authority table from the repository root use base MATLAB.

```matlab
files = dir('results/stage_d/traces/8501*.mat');
out = table;
for f = files'
    s = load(fullfile(f.folder,f.name),'log','nominal','physical','mismatch');
    row = stage_e_authority(s.log,s.nominal,s.physical,s.mismatch);
    id = table(string(f.name),'VariableNames',{'SourceTrace'});
    out = [out; id, struct2table(row)];
end
writetable(out,'results/stage_e/archived_authority.csv');
```
