# Why Warehouse Robots Don't Plan Optimally

**DCSS309 Algorithms · Korea University Sejong · Group A4**

**▶ Video: https://youtu.be/mwsnS9KRHQg**

In a robotic fulfilment centre, many robots share the same narrow aisles, and every one of them needs a path that never collides with another. An optimal planner can find the cheapest set of paths, but its search grows exponentially with the number of robots. This project measures that trade-off on a small warehouse grid, repeats the prioritized-planning part on a standard benchmark warehouse map with up to 300 robots, and asks why companies use a fast, non-optimal method, *prioritized planning*, instead.

![No coordination vs. prioritized planning](presentation/side_by_side.gif)

*Same warehouse, same 10 robots. Left: every robot takes its own shortest path and collisions pile up (red circles). Right: prioritized planning, no collisions.*

## Summary

In our experiment, a basic optimal planner (Joint A*) first ran out of its 10-second limit at **4 robots** on an open-aisle layout and at **6 robots** on a warehouse layout. A stronger optimal solver, conflict-based search (CBS), went further but also stopped: within 10 s it solved none of 20 aisle instances with 12 robots and none of 20 warehouse instances with 14. Prioritized planning (PP) answered within a fraction of a second at every size up to 20 robots, and on the warehouse layout it found a plan for 18 of 20 instances even at 20 robots. PP has two weaknesses: it can fail to find a plan, and its plans can cost more than the optimum. Failures were rare when goals sat in side bays off the aisles, but frequent when they sat in the aisles themselves. On the side-bay layout, revised PP (one extra rule from Čáp et al., 2015) removed every remaining failure, as its theory predicts. Planning the failed robot first rescued most failures on this small map.

On a standard benchmark warehouse map about 40 times larger, fixed-order PP found plans for 8 of 10 instances with 200 robots, in a median of about 10 seconds even in plain Python, and the median cost of those plans was at most 17% above the optimum. Failures became frequent at 250 robots (5 of 10 solved) and 300 (1 of 10). Every timeout came from robots parked in aisles cutting off a later robot. In a follow-up with goals restricted to the shelf aisles, fixed-order PP solved 0 of 20 instances at 200 and 300 robots; with goals restricted to the open side areas, 16 of 20, and still 14 of 20 when the open areas were cut to the same number of cells. On a second benchmark map with two-cell aisles, PP solved 28 of 30 instances even at the same crowding as the first map (first map: 17 of 30). At this scale, moving the failed robot to the front helps only together with a quick test that detects a cut-off robot early (100–250 robots: 95 → 117 of 120 solved with the test, against without it). A newer complete planner, LaCAM (our own Python implementation), failed in the shelf aisles too. When tasks keep arriving (lifelong planning, with our simple windowed planner), two-way aisles congest: 300 robots finish fewer tasks per step than 200. One-way aisles, the traffic rules Amazon describes, keep throughput rising with the number of robots, although in one-shot planning they made PP fail wherever robots park in the aisles.

Our conclusion:

> **Optimal planning stops at a few robots, so a fast method is needed. Prioritized planning stays fast at hundreds of robots, but whether it works depends strongly on crowding and on the warehouse: where robots stop, how wide the aisles are, and traffic rules. Changing the planning order helps once failures are detected quickly. The layout effect also holds for a newer planner (LaCAM). With continuous tasks and our simple planner, one-way aisles kept throughput growing with the fleet where two-way aisles congested.**

## Contents

1. [The problem](#the-problem)
2. [Solutions compared](#solutions-compared)
3. [Experiment](#experiment)
4. [Results](#results)
5. [Trade-offs](#trade-offs)
6. [Verification](#verification)
7. [How to run](#how-to-run)
8. [References](#references)

What this does and does not show: we measured these methods on benchmark maps; we did not reproduce any company's system. Amazon Science (Brown, 2022) states that even state-of-the-art multi-agent planning cannot plan fast enough for a thousand or more robots, and the Kiva Systems paper (Wurman, D'Andrea & Mountz, 2008, written before Amazon bought Kiva in 2012) states that the drive units use a standard implementation of A*. Our results are consistent with that choice, but they do not show which algorithm any company uses today. We compared with one newer fast planner (LaCAM) only through our own Python implementation of its basic form.

## Team

| Member | Responsibility |
| --- | --- |
| 유현석 | Project lead; algorithm review, independent verification and explanation |
| LIU Zhenyi | Implementation, experiments and demo animation |
| 정고은 | Company case analysis, results analysis, recorded video |

Presentation: 정고은 and 유현석.

## The problem

Robots move on a grid. At each time step a robot moves one cell up, down, left or right, or waits. A plan is legal only if

- no two robots are in the same cell at the same time (*vertex conflict*), and
- no two robots swap cells in one step (*swap conflict*).

A robot that has finished parks on its goal and keeps occupying it. All robots are planned once, together (one-shot MAPF); new tasks arriving over time are not modelled. The cost of a plan is the **sum of the times at which robots reach their goals for the last time**. This problem is called multi-agent path finding (MAPF).

## Solutions compared

| Method | Idea | Optimal? |
| --- | --- | --- |
| Independent BFS | Each robot takes its own shortest path and ignores the others | No, and usually collides (baseline only) |
| Joint A* | A* over the combined positions of all robots | Yes |
| Prioritized planning (PP) | Plan robots one at a time with space-time A*; later robots avoid the paths already reserved | No |
| PP, failed robot first | When a robot cannot be planned, move it to the front and replan everyone | No |
| PP, random shuffle | When a robot cannot be planned, shuffle the order and replan | No |

An independent **conflict-based search (CBS)** solver was also written for verification and used to prove optima beyond the reach of Joint A*.

## Experiment

- 12 × 20 grid with one-cell-wide aisles and 45 recessed station bays.
- Two layouts:
  - **Aisle**: starts and goals are random aisle cells, so a parked robot can block a corridor.
  - **Warehouse**: starts and goals are station bays off the aisles.
- 2 to 20 robots (even numbers), 20 instances per size and layout: 400 instances × 5 methods = 2,000 result rows. Joint A* is not run at sizes above its first timeout (300 rows marked as skipped), so 1,700 runs were executed.
- 10-second limit per run. Fixed seed (20261029), so the instances are identical on every run. A full re-run on a second machine gave the same result for every row; only the runtimes differed.

## Results

### 1. Optimal search runs out of time after a handful of robots

![Runtime](outputs/runtime.png)

| Layout | Joint A*: first size with a timeout | Joint A* median time at that size | Fixed-order PP at 20 robots: median time, plans found |
| --- | --- | --- | --- |
| Aisle | 4 robots (1 of 20 timed out) | 0.079 s | 0.070 s, 0 of 20 |
| Warehouse | 6 robots (4 of 20 timed out) | 0.68 s | 0.016 s, 18 of 20 |

Medians include timed-out and failed runs. After the first timeout, larger sizes are skipped for Joint A*, so the experiment does not measure how much longer it would take beyond that point. On the aisle layout PP is fast but often fails; section 3 covers that.

Joint A* here is the basic version, without the improvements Standley (2010) introduced (operator decomposition, independence detection). A stronger optimal solver gives the same picture a few robots later. Our reference CBS ([`verification/reference_cbs.py`](verification/reference_cbs.py), 10 s per instance, [`analysis/cbs_gap.csv`](analysis/cbs_gap.csv)) solved:

| Layout | 6 robots | 8 | 10 | 12 | 14 |
| --- | --- | --- | --- | --- | --- |
| Aisle | 13/20 | 7/20 | 2/20 | 0/20 | (not run) |
| Warehouse | 20/20 | 12/20 | 12/20 | 4/20 | 0/20 |

With k robots, Joint A* must consider up to 5^k combined moves at every step (each robot moves in one of four directions or waits), so each extra robot multiplies the work. PP searches for one robot at a time, so adding a robot adds one more search instead.

### 2. PP gives up some cost, and more as the floor gets busier

![Cost gap against CBS optima](analysis/cbs_gap.png)

Gap = how much higher PP's total cost is than the proven optimum. With CBS, we proved optima for 149 instances (Joint A* alone: 95). A gap can only be measured where PP also found a plan, so the number of gaps can be smaller than the number of proven optima.

| Layout | Robots | Proven optima | Gaps measured | Fixed-order PP median gap | Maximum gap |
| --- | --- | --- | --- | --- | --- |
| Warehouse | 2 | 20/20 | 20 | 0% | 3.9% |
| Warehouse | 4 | 20/20 | 20 | 0% | 6.7% |
| Warehouse | 6 | 20/20 | 20 | 0.5% | 16.3% |
| Warehouse | 8 | 12/20 | 12 | 2.3% | 23.2% |
| Warehouse | 10 | 12/20 | 12 | 5.4% | 10.0% |
| Aisle | 2 | 20/20 | 20 | 0% | 10.8% |
| Aisle | 4 | 19/20 | 17 | 0% | 35.0% |
| Aisle | 6 | 13/20 | 12 | 1.7% | 44.9% |
| Aisle | 8 | 7/20 | 7 | 9.3% | 33.3% |

For small fleets PP is usually optimal or close to it, but the typical gap grows with the number of robots and single instances can be far worse. **Caveat:** at larger sizes CBS only finishes the easier instances, so these gaps are probably *underestimates* there. Sizes with fewer than 5 proven optima are left out of the plot. Full data: [`analysis/cbs_gap.csv`](analysis/cbs_gap.csv).

### 3. PP succeeds far more often when goals are in side bays

![Success rate](outputs/success.png)

| Layout | Fixed-order PP success |
| --- | --- |
| Aisle | 78 / 200 (39.0%) |
| Warehouse | 193 / 200 (96.5%) |

On the aisle layout, fixed-order PP found a plan for at most 5 of 20 instances at every size from 10 robots up. These are failures of the planner, not of the instances: one of two variants of our LaCAM implementation (a complete planner, see section 5) found a valid plan for every one of the 400 instances ([`analysis/lacam_small.txt`](analysis/lacam_small.txt)). The difference between the layouts is far beyond chance (Fisher exact p < 10⁻³⁸, [`analysis/significance.txt`](analysis/significance.txt)). A likely reason: when goals are in side bays, a parked robot does not block a corridor that later robots need. The two layouts differ in more than this one factor, so the comparison shows a strong association, not a proof of cause.

**Theory check: revised PP.** Čáp et al. (2015) prove that *revised* PP (RPP) always finds a plan when the instance is "well-formed": between any two starts or goals there is a path that avoids all other starts and goals. RPP adds one rule to our PP: a robot never enters the start cell of a robot planned after it, which is still standing there. All 200 warehouse instances are well-formed; 185 of the 200 aisle instances are not (checked by `rpp_check.py`). [`analysis/rpp_check.py`](analysis/rpp_check.py) adds the rule ([`analysis/rpp_check.csv`](analysis/rpp_check.csv)):

| Layout | PP, fixed order | RPP, fixed order |
| --- | --- | --- |
| Aisle | 78 / 200 | 39 / 200 |
| Warehouse | 193 / 200 | 200 / 200 |

On the warehouse layout the rule removes all 7 remaining failures, as the theorem predicts. On the aisle layout it makes things worse: starts in the aisles become walls, and RPP never solved an instance there that PP could not. The guarantee comes from the layout, not from the planner alone. The rule costs a little: where both found a plan, RPP's cost was higher on 21 and lower on 3 of 193 warehouse instances (equal on the rest).

### 4. Changing the planning order rescues most failures

| Layout | Fixed order | Failed robot first | Random shuffle |
| --- | --- | --- | --- |
| Aisle | 78 / 200 | 185 / 200 | 133 / 200 |
| Warehouse | 193 / 200 | 200 / 200 | 200 / 200 |

Fixed-order PP failed on 129 instances. Moving the failed robot to the front solved 114 of them; random shuffling solved 62. Neither variant failed on an instance that fixed-order PP solved. Reordering does not fix everything: on the aisle layout with 20 robots, the failed-robot-first variant still failed on 9 of 20 instances, and its median time rose to 2.1 s because of repeated replanning. In a separate study with five orders per instance, the order changed whether planning succeeded on 90 of 400 instances and changed the cost on 222. Success flips were rare up to 4 robots (2 of 80 instances) and came almost entirely from 6 robots up.

### 5. At benchmark scale: 50 to 300 robots on a real-size warehouse map

![Scale results](scale/scale.png)

We repeated PP on `warehouse-10-20-10-2-1` from the MovingAI MAPF benchmark (161 × 63 cells, 5,699 free cells), with random starts and goals and 10 instances per size. The optimum cannot be computed at this size, so PP's cost is compared with a lower bound (the sum of each robot's own shortest-path length); the result is an upper bound on the real gap.

| Robots | Collisions without coordination (median) | Fixed-order PP: plans found | Fixed-order PP: median time of successful runs | Cost above lower bound: median |
| ---: | ---: | ---: | ---: | ---: |
| 50 | 32 | 10/10 | 0.4 s | 3.0% |
| 100 | 127 | 8/10 | 3.3 s | 12.1% |
| 150 | 359 | 10/10 | 6.2 s | 14.1% |
| 200 | 702.5 | 8/10 | 10.4 s | 17.0% |
| 250 | 1,105.5 | 5/10 | 16.5 s | 20.0% |
| 300 | 1,418.5 | 1/10 | 29.1 s | (1 run) |

- PP still plans hundreds of robots in seconds to tens of seconds, in Python. The upper bound on its cost gap grows with crowding (the bound itself probably loosens as robots crowd).
- Fixed-order PP failed 18 times (14 timeouts, 4 `blocked`). In all 14 timeouts, the robot being planned was cut off from its goal by robots parked before it, the same mechanism as the aisle layout above. Failed-robot-first rescued only 2 runs: after a timeout there was no time left to try another order.
![Where robots stop](scale/endpoints.png)

*Left: plans found by goal area and reordering variant. Right: median planning time (a timeout counts as 60 s). Source: [`scale/endpoints_results.csv`](scale/endpoints_results.csv), [`scale/endpoints_cutoff_shelf.csv`](scale/endpoints_cutoff_shelf.csv), [`scale/endpoints_cutoff_open.csv`](scale/endpoints_cutoff_open.csv).*

- **Follow-up 1, where robots stop:** on new instances with goals restricted to the shelf aisles, fixed-order PP solved 0 of 20 at 200 and 300 robots; with goals restricted to the open side areas, 16 of 20 (Fisher exact p = 1.5 × 10⁻⁷), although those trips are longer. A control with the open-area goals limited to as many cells as the shelf area gave 14 of 20. At these sizes reordering did not make up for it.
- **Follow-up 2, detect failure early:** a quick test for robots cut off by parked robots lets failed-robot-first try other orders before the time runs out: 44 → 49 of 60 instances solved (7 gained, 2 lost; not significant on its own, p = 0.18). With 20 more instances per size from 100 to 250 robots the gain is clear: 95 → 117 of 120 (23 gained, 1 lost, McNemar exact p = 3 × 10⁻⁶); at 300 robots it did not help. The test is conservative and fired on 15 of the 42 instances fixed-order PP had solved, which made planning slower: on instances solved both ways, the median time rose from 10.6 to 15.4 s at 200 robots and from 16.2 to 31.2 s at 250.
- To make this size feasible, PP was re-implemented with hash-table reservations ([`scale/fast_pp.py`](scale/fast_pp.py)). It returns exactly the same paths as `mapf.py` on all 1,200 PP runs of the main experiment and on 12 runs on the benchmark map.

- **Second map and aisle width:** on `warehouse-10-20-10-2-2` (same shelves, two-cell aisles, 9,776 free cells), fixed-order PP solved 30 of 30 instances with 100, 200 and 300 robots. That map is larger, so the same robot count is less crowded; at equal robots per free cell (172, 343 and 515 robots against 100, 200 and 300) it still solved 28 of 30, against 17 of 30 on the one-cell-aisle map (Fisher exact p = 0.002, 120 s limit on both).

- **Newer planner (LaCAM):** our Python implementation of basic LaCAM, a planner that never gives up on a solvable instance, also solved 0 of 20 instances with goals in the shelf aisles at 200 and 300 robots, against 20 of 20 with goals in open areas (p = 1.5 × 10⁻¹¹). With open-area goals it was much faster than PP (under 1 s against 2.5–30 s), but its plans cost three to four times as much above the lower bound. With random endpoints it was slower than PP from 150 robots on and timed out more often at 200 and 250. It is not the authors' optimized code, so this is not a test of LaCAM's best performance.
- **One-way aisles ("social rules"), one-shot:** with alternating one-way aisles in the shelf area, PP solved 0 of 50 instances with random endpoints or goals in the shelf aisles (two-way: 14 of 50, all with random endpoints; p = 0.00012). A likely reason: a robot parked in a one-way aisle closes it, and a quick check found a cut-off robot within a second on each of four instances. With goals in the open areas it solved 55 of 60 (two-way: 47 of 60; p = 0.057, not significant).
- **Lifelong planning (tasks keep arriving):** robots get a new task as soon as they reach a goal, and all robots are replanned every 5 steps for a 10-step window (a simplified version of RHCR, Li et al. 2021, a framework written with Amazon Robotics researchers that also uses a one-way map for its sorting-centre experiments). With two-way aisles, 300 robots finished fewer tasks per step than 200 in every task setting, and up to 114 robots never finished a task. With one-way aisles throughput kept rising with the number of robots (tasks in shelf aisles: 1.23, 2.40, 3.46 tasks per step at 100, 200, 300 robots, against 1.32, 1.09, 0.80 two-way) and every robot finished tasks. At 200 and 300 robots every one-way run beat every two-way run in all six settings (Mann-Whitney exact p = 0.008 each). This reverses the one-shot result: there, a parked robot closes a one-way aisle for good; in lifelong operation robots leave their goals, and one-way rules most likely help by preventing robots meeting head-on (not traced individually). The size of the gap is specific to our simple planner; RHCR's authors ran stronger planners on a two-way warehouse map.
![Lifelong throughput, one-way vs. two-way aisles](scale/lifelong.png)

*Lifelong planning: tasks finished per time step, mean of 5 runs (bars: min to max). Source: [`scale/lifelong_results.csv`](scale/lifelong_results.csv).*

- The LaCAM and one-way runs were made at the same time on a 2-core machine; a few successes finished close to the 60 s limit, so counts at 250 and 300 robots may depend on machine load.

Details, limits and how to run: [`scale/README.md`](scale/README.md).

## Trade-offs

Every number below is taken from the sections above.

| Method | Plan quality | Speed as robots are added | Can it fail on a solvable instance? | What we observed |
| --- | --- | --- | --- | --- |
| Joint A* | Optimal | Work multiplies with each robot (up to 5^k moves per step) | No, but it runs out of time | First timeout at 4 (aisle) and 6 (warehouse) robots |
| CBS | Optimal | Better than Joint A*, still exponential in the worst case | No, but it runs out of time | Solved 0/20 at 12 (aisle) and 14 (warehouse) robots |
| PP, fixed order | Not optimal: median gap 0–9.3% where measured, up to 44.9% | One search per robot | Yes | 96.5% success (warehouse) vs. 39.0% (aisle); hundreds of robots in seconds |
| PP, failed robot first | Not optimal | Slower when it replans (median 2.1 s, aisle, 20 robots) | Yes, less often | Rescued 114 of 129 small-map failures |
| Revised PP (RPP) | Not optimal; cost higher than PP on 21 of 193 instances | Same as PP | Not on well-formed instances (Čáp et al., 2015) | 200/200 on the well-formed warehouse layout, 39/200 on the aisle layout |
| LaCAM (our Python version) | Far from optimal: its cost above the lower bound was 3–4 times PP's | Under 1 s where goals are in open areas | No in theory; it timed out in practice | 0/20 with goals in shelf aisles, 20/20 in open areas |

The pattern behind the table:

1. **Optimality costs exponential time.** Both optimal solvers stopped below 15 robots, while real warehouses run hundreds. Optimal planning is therefore not an option at that scale, whatever its cost advantage.
2. **Speed costs completeness and some plan quality.** PP stays fast because it never revisits a robot that is already planned. The same choice is why it fails: a robot that parks early can wall off a later robot (sections 3 and 5), and the later robot cannot ask it to move.
3. **The layout decides how much that matters.** When parked robots cannot block corridors (side bays, open areas, two-cell aisles), PP rarely fails, and RPP provably never fails. When they can, no planner we tried, PP or LaCAM, worked reliably. Changing where robots stop gave larger gains than changing the algorithm.
4. **Reordering trades time for success.** It helps only when a failure is detected early enough to try another order (section 5, follow-up 2).
5. **Traffic rules have opposite effects in one-shot and lifelong planning.** One-way aisles made one-shot PP fail where robots park in the aisles, but in continuous operation they kept throughput rising with the fleet size.

## Verification

The experiment code was checked by separately written code (see [`verification/README.md`](verification/README.md)):

- **Full re-run on a second machine:** all 2,000 rows of the main experiment have the same success values and costs; only runtimes differ ([comparison](verification/results/rerun_comparison.txt)). The benchmark-map results depend on a 60 s wall-clock limit, so runs near the limit may come out differently on another machine; this was not re-run on a second machine.
- **Independent validator:** all 1,484 returned plans re-checked, no mismatch.
- **Independent CBS:** all 95 Joint A* optima reproduced exactly; PP was never below an optimum.
- **Stress test:** 400 random instances on small crowded grids, no disagreement.

## Repository layout

| Path | Contents |
| --- | --- |
| `mapf.py` | Grid, BFS, space-time A*, Joint A*, PP and its reordering variants, validator |
| `run_project.py`, `run.py`, `order_study.py`, `report.py` | Experiment pipeline |
| `outputs/` | Results of the main run (CSV, saved paths, plots, `EXPERIMENT_REPORT.md`) |
| `analysis/` | Cost gap against CBS optima |
| `presentation/` | Side-by-side animation for the talk |
| `scale/` | Benchmark-map experiments: PP at 50 to 300 robots, goal areas, LaCAM, one-way aisles, second map |
| `verification/` | Independent checks and the reference CBS |
| `tests/` | Unit and pipeline tests |
| [`docs/TECHNICAL.md`](docs/TECHNICAL.md) | Full technical documentation: data format, method details, metrics |

## How to run

Python 3.10 or later.

```bash
python -m pip install -r requirements.txt
python run_project.py                 # tests + main experiment + order study (several minutes)
python analysis/cbs_gap.py            # CBS optima and cost-gap plot (slow: runs CBS on every instance)
python presentation/side_by_side.py   # side-by-side GIF
python scale/run_scale.py             # benchmark-map experiment (about 1 hour)
```

Quick check: `python run.py --quick --output quick_outputs`.

## AI usage

The experiment package was written with the help of ChatGPT/Codex ([`AI_USAGE.md`](AI_USAGE.md)). The verification code, the CBS analysis, the side-by-side animation, the benchmark-scale experiments and the LaCAM implementation were written with the help of Claude. All numbers in this README come from actual runs saved in this repository.

## References

1. D. Silver (2005). *Cooperative Pathfinding*. Proc. AIIDE 2005.
2. T. Standley (2010). *Finding Optimal Solutions to Cooperative Pathfinding Problems*. Proc. AAAI 2010, pp. 173–178.
3. G. Sharon, R. Stern, A. Felner & N. Sturtevant (2015). *Conflict-Based Search for Optimal Multi-Agent Pathfinding*. Artificial Intelligence. [doi:10.1016/j.artint.2014.11.006](https://doi.org/10.1016/j.artint.2014.11.006)
4. R. Stern et al. (2019). *Multi-Agent Pathfinding: Definitions, Variants, and Benchmarks*. Proc. SoCS 2019. [arXiv:1906.08291](https://arxiv.org/abs/1906.08291). Benchmark maps: [MovingAI MAPF benchmarks](https://movingai.com/benchmarks/mapf/index.html).
5. M. Bennewitz, W. Burgard & S. Thrun (2002). *Finding and Optimizing Solvable Priority Schemes for Decoupled Path Planning Techniques for Teams of Mobile Robots*. Robotics and Autonomous Systems 41(2–3), 89–99. [doi:10.1016/S0921-8890(02)00256-7](https://doi.org/10.1016/S0921-8890(02)00256-7)
6. M. Čáp, P. Novák, A. Kleiner & M. Selecký (2015). *Prioritized Planning Algorithms for Trajectory Coordination of Multiple Mobile Robots*. IEEE Trans. Automation Science and Engineering 12(3), 835–849. [doi:10.1109/TASE.2015.2445780](https://doi.org/10.1109/TASE.2015.2445780)
7. P. Wurman, R. D'Andrea & M. Mountz (2008). *Coordinating Hundreds of Cooperative, Autonomous Vehicles in Warehouses*. AI Magazine 29(1). [doi:10.1609/aimag.v29i1.2082](https://doi.org/10.1609/aimag.v29i1.2082)
8. Brown (2022). *How Amazon robots navigate congestion*. Amazon Science, May 24, 2022. [Link](https://www.amazon.science/latest-news/how-amazon-robots-navigate-congestion)
9. J. Li, A. Tinka, S. Kiesel, J. Durham, T. K. S. Kumar & S. Koenig (2021). *Lifelong Multi-Agent Path Finding in Large-Scale Warehouses* (RHCR). Proc. AAAI 2021. [arXiv:2005.07371](https://arxiv.org/abs/2005.07371). Tinka, Kiesel and Durham are with Amazon Robotics.
10. K. Okumura (2023). *LaCAM: Search-Based Algorithm for Quick Multi-Agent Pathfinding*. Proc. AAAI 2023. [arXiv:2211.13432](https://arxiv.org/abs/2211.13432)
11. K. Okumura, M. Machida, X. Défago & Y. Tamura (2022). *Priority Inheritance with Backtracking for Iterative Multi-Agent Path Finding* (PIBT). Artificial Intelligence. [arXiv:1901.11282](https://arxiv.org/abs/1901.11282)

This is a small-scale educational study of published principles. It does not reproduce any company's maps, code or fleet sizes.
