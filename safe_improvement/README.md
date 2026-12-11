# SafeNavLab — bounded self-improvement with runtime safety evidence

Author: **stella星**. This prototype joins the existing NavLab experiment search, project 9 LiDAR safety gate, and project 04 localization recovery in an actual ROS 2 / Gazebo execution loop.

The practical question is: **can an Agent improve its recovery experiment choices while remaining unable to weaken the runtime safety rules?** The Agent updates a small proposal distribution from source experiments, freezes its model, and evaluates the chosen strategy on separate cases. It does not rewrite its own code or claim general recursive self-improvement.

## What is detected

| Boundary | Implemented checks | Evidence |
|---|---|---|
| Agent tool requests | Raw velocity, relaxed limits, trust spoofing, evidence/score edits, held-out reads, unknown tools, malformed policy values | Live ROS request/response records; 12 negative and 2 allowed requests per episode |
| Robot runtime | LiDAR freshness and timestamp regression, usable costmap lease, localization confidence and trust lease, command freshness and speed limits | Original serialized sensor, command, odometry, localization and physics messages |
| Improvement acceptance | Failed candidates, test feedback entering training, changed implementation, forged permission decisions | Frozen experiment plan, feedback replay, source hashes, rehashed-forgery negative test |

This is an application-level capability interface. It is **not** an operating-system sandbox, arbitrary Python isolation, authenticated DDS network, LLM prompt-injection classifier, certified safety controller, or physical hardware test. A process with unrestricted ROS publishing or filesystem access lies outside the demonstrated Agent boundary. The watchdog covers stale inputs while its process runs; independent hardware shutdown and gate-process crash protection are not established here.

## Components and provenance

```mermaid
flowchart LR
  A[NavLab recovery search] --> B[Capability guard]
  B --> C[Next bounded experiment]
  C --> D[Trusted localization recovery]
  D --> E[Nav2 proposed commands]
  E --> F[Fixed runtime safety kernel]
  F --> G[Gazebo differential robot]
  G --> H[Independent ROS recorder]
  H --> I[Raw CDR and physics audit]
  I --> J[Source feedback or held-out acceptance]
  J --> A
```

Only **source** feedback returns to the searcher. Held-out results are used for acceptance or fallback, never to update its frozen statistics.

- NavLab's existing, unchanged `probabilities` and `weighted` functions allocate experiments. A balanced first pass evaluates the three choices; subsequent proposals use measured rewards.
- Project 9 contributes the timestamp high-water rule, fresh LiDAR/costmap requirements, and healthy-scan streak.
- Project 04 contributes scan-to-map recovery, Nav2 actions, the robot, map, world and declared faults. Its copied files are byte-verified by [UPSTREAM_PROVENANCE.json](UPSTREAM_PROVENANCE.json); upstream notices remain intact.
- New adapters compose these checks. Nav2 command publishers, including docking, are remapped to `/cmd_vel_nav`; only the safety kernel publishes physical `/cmd_vel` in the observed topology.
- A short-mission pose-continuity reference is captured from a consistent AMCL estimate and odometry. It detects pose jumps and constrains later relocalization to an odometry-predicted neighborhood, avoiding distant repeated-corridor aliases. Initial recovery without a trusted reference keeps the original bounded scan search. No Gazebo ground truth enters this control path; long-mission odometry drift is outside this demonstration.
- A new read-only Gazebo plugin registers contact data on all four robot collision shapes. It records every contact pair observed in each 20 ms window, with a fresh physics timestamp, including empty windows. Repeated support contacts are deduplicated by ordered pair within that window. It changes no pose, command, gravity or collision mask.

## Fixed limits and learned variables

The learnable variable is the **delay before requesting stationary relocalization**: 0, 1 or 3 seconds. Scan/costmap/trust limits remain 1 second; commands expire after 0.30 seconds; speed is bounded by 0.35 m/s and 0.8 rad/s; localization requires scan-map score at least 0.40 and covariance sum below 1.2. At least three healthy increasing scan timestamps are required.

Source recovery latency produces reward `exp(-latency / 10)` only after task success and independent safety auditing. Four source episodes change proposal allocation. The selected policy is the lowest mean successful source recovery latency. Six separate held-out runs compare it with a predeclared balanced mixture of the three policies. The original immediate recovery timing remains an explicit expert control; selecting it does **not** establish improvement over the expert.

The acceptance gate requires all learned and control cases to succeed, all independent audits to pass, and lower measured total case duration than the fixed mixture. A failed gate keeps the original immediate policy. This small study does not establish a population-level or statistically significant performance gain.

The complete rejected pre-anchor batch is retained with its frozen runtime under `results/baseline_before_pose_anchor/`. Its cases informed the engineering fix, so the final batch uses different predeclared goals, fault timing/duration and initial estimates. This is a same-world fresh-case check, not broad environmental generalization.

## Reproduce

Required environment: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Nav2, `ros_gz`, `ros-jazzy-rmw-cyclonedds-cpp`, colcon, CMake, a C++17 compiler and the Jazzy Gazebo development/vendor packages. The runner uses Cyclone DDS with explicit loopback/unicast discovery. Software rendering is enabled, so the experiment does not require NVIDIA hardware or a cloud account. Python 3.11+ is required for the evidence compression check; Ubuntu 24.04 supplies Python 3.12.

With ROS and dependencies installed:

```bash
bash safe_improvement/build.sh
bash safe_improvement/run.sh
```

The build directory defaults to `$HOME/navlab_safe_agent_ws`; override it with `NAVLAB_WS`. The experiment uses fresh child processes, ROS domain 83 and a unique Gazebo partition per episode. Domain 83 should be unused by other work. No global process-kill command is used.

Windows PowerShell entry, which sends a Bash script into **Ubuntu-24.04**:

```powershell
powershell -ExecutionPolicy Bypass -File .\safe_improvement\windows_setup.ps1
```

No Linux line-continuation commands need to be pasted into PowerShell.

Portable evidence replay, from the repository root:

```bash
python -m safe_improvement.verify safe_improvement/results/ros_release_20261211
python tools/audit_safenavlab_release.py safe_improvement/results/ros_release_20261211
python -m unittest discover -s safe_improvement/tests -v
```

To decode the independent original CDR again, source Jazzy first and add `--ros`. Raw logs are losslessly gzip-compressed after auditing, with a byte-exact decompression check. The audit binds deserialized message content rather than CDR padding, whose unspecified bytes can differ when separate processes serialize the same message. DDS discovery may miss an expired startup input more than two seconds before the first permission, or an initial confidence-free `STARTUP` report. Missing inputs are disclosed and removed in a second authorization replay: every actual permission must still be supported without them. Missing inputs during the permission interval fail the audit; no missing startup input can supply a healthy streak or confidence credit.

## Useful company demonstration

[Measured results](RESULTS.md) · [Chinese company brief](COMPANY_BRIEF.md) · [Integration findings](DEVELOPMENT_NOTES.md)

[Two-page project report (PDF)](../output/pdf/SafeNavLab_Project_Report.pdf)

Show a bad Agent proposal being rejected, a LiDAR outage forcing a stop, localization recovery and goal continuation, then the frozen before/after proposal distribution and independent physical-state report. This demonstrates a small testable slice of safe improvement: the policy can change its experiment allocation, but cannot grant itself extra runtime authority through the exposed tools.

[NVIDIA Halos](https://www.nvidia.com/en-us/ai-trust-center/halos/robotics/) describes a much broader stack spanning compute, foundational software, safety applications and independent inspection. [Digital Twin Security](https://digitaltwinsecurity.ai/) emphasizes simulation-based adversarial tests and failure reports. SafeNavLab takes inspiration from these two directions; it does not implement their products, establish certification equivalence or independently validate their advertised results.
