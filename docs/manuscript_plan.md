# Scientific manuscript plan

## Working title

**From Generated Images to Robot Motion: Tabletop Rearrangement with TIAGo**

Alternative title for a paper explicitly framed as a reproduction study:
**Reproducing DALL-E-Bot with TIAGo in a Simulated Tabletop Environment**

## Research question and scope

How can an image of a desired tabletop arrangement be translated into object
poses and feasible manipulation actions for TIAGo?

The paper will investigate the reproduction and adaptation of the DALL-E-Bot
approach to a dining scene containing a fork, a knife and a plate. It will
connect the perception, geometric transformation and robotic manipulation
modules, explain the engineering decisions made during the project, and evaluate
the achieved arrangement against the requested arrangement.

The evidence currently supports a successful Gazebo manipulation sequence using
recorded targets. The full integration with live YOLOE perception and the
physical robot are further validation milestones. The manuscript should
identify the scope of each reported experiment.

## Proposed manuscript structure

Use the conventional scientific structure of Introduction, Related Work,
Materials and Methods, Results, Discussion and Conclusion. Place Materials
and Methods before Results because readers need the experimental setup and
pose conventions to interpret the measurements. [main.tex](main.tex) contains
the manuscript layout and includes the individual files in `sections/`, so
each part can be drafted independently.

### Abstract (200–250 words)

- State the problem of imagining a desirable arrangement and reproducing it
  through robotic manipulation.
- Introduce the DALL-E-Bot inspiration, the TIAGo implementation and the
  three-object dining scene.
- Summarize the perception-to-pose method and the collision-aware manipulation
  strategy.
- Report the main measured findings once the experiments and their scope are
  established.
- Conclude with the implications of the reproduction and its current scope.

### 1. Introduction

1. **Context and motivation.** Introduce tabletop rearrangement as an example
   of a robot using visual information to infer a desired state and act on it.
2. **Research problem.** Explain the gap between a plausible generated image
   and a geometrically consistent, reachable physical arrangement.
3. **Project objective.** Reproduce the main stages of DALL-E-Bot using TIAGo,
   an RGB-D camera, ROS Noetic, MoveIt and Gazebo.
4. **Contributions.** Present the implemented image-to-pose interface, the
   adaptation of manipulation to a parallel gripper, and the monitored
   sequence of movements with recovery and final verification.

### 2. Related Work

1. **DALL-E-Bot and visual goal generation.** Explain the original pipeline,
   including object-level representations, image generation, matching,
   mask alignment and depth-based conversion. Discuss its dining-scene
   experiment and the difference in robotic hardware.
2. **Developments in visual rearrangement.** Use the team's literature review
   to introduce relevant alternatives such as Dream2Real, SG-Bot and PACA.
   Organize the comparison around representations of goal states, spatial
   reasoning and pose estimation. Verify the primary publications when
   drafting the bibliography.
3. **Modern perception and robotic execution.** Discuss the role of
   open-vocabulary segmentation, vision-language models, pose estimation
   and motion planning, drawing on the team's modernization report.
4. **Positioning of our study.** Identify the specific components implemented
   for this reproduction and the alternative methods explored during project
   planning. Relate the choice of methods to available hardware and resources.

Suggested table — original DALL-E-Bot components, their role, the chosen VA50
implementation, and validation status.

### 3. Materials and Methods

#### 3.1 Experimental setup

- TIAGo, parallel gripper, RGB-D camera, table and utensil models.
- Gazebo, ROS Noetic, MoveIt and the corresponding reference frames.
- Initial robot posture, fixed base in simulation, object dimensions and the
  scene initialization protocol.

#### 3.2 Overall system architecture

- Show the data flow from RGB-D acquisition through image generation, object
  detection, pose conversion and manipulation.
- Describe the roles of the four ROS packages and the
  `ObjectMove3DArray` interface.
- Describe the recorded-target experiment and the integrated perception
  pathway as separate execution modes with their respective inputs.

#### 3.3 Visual imagination and target image generation

- Describe the input scene, the generation prompt and the manually prepared
  target image used in the experiments.
- Explain the need for a matching viewpoint, consistent table geometry,
  object identity, and comparable dimensions.
- Explain which image-generation constraints were applied and describe any
  automatic generation or filtering methods only if supported by project
  evidence.

#### 3.4 Object detection, correspondence and 2D poses

- Describe YOLOE segmentation, bounding-box centres and mask-axis estimation
  for the three object classes.
- Explain correspondence by class under the one-instance-per-class assumption.
- Discuss orientation ambiguity, the red-handle heuristic for the fork,
  and rotational symmetry of the plate.
- Compare this approach with the mask-registration and matching methods used
  in the original article.

#### 3.5 Conversion from image coordinates to robot poses

- Describe camera intrinsics, registered depth, pixel back-projection and
  camera-to-`base_footprint` transformation.
- Include the pinhole camera equations and explain the units, depth source,
  pose orientation conventions and assumptions about the tabletop.
- Explain how the target pixel from the generated image is mapped to the
  observed depth/table geometry. Discuss differences in apparent object size
  and the correction of requested targets.

#### 3.6 Collision-aware manipulation and recovery

- Describe MoveIt planning, collision geometry, inverse kinematics and
  trajectory feasibility.
- Explain the selected manipulation strategies and why they suit the geometry
  of the objects.
  - Fork — a central grasp and supported sliding.
  - Plate — incremental pushes with a limit computed before a collision.
  - Knife — clearance through a lateral passage, measured pushes, rotation
    and final supported placement.
- Explain how the system monitors object poses, checks finger clearance,
  rejects unsafe trajectories and resumes from a measured scene.
- Describe the sequence orchestration, final pose validation and the use of
  simulated ground truth during manipulation.

#### 3.7 Experimental protocol and evaluation metrics

- Establish initial configurations, goal poses, the robot posture,
  software configuration and the conditions for a successful sequence.
- Record perception errors where available, including detection completeness,
  position and orientation with respect to the reference.
- Measure manipulation errors relative to both requested and corrected
  targets, net displacement, orientation error, collision clearance,
  sequence completion and recovery attempts.
- Define the repeat-trial protocol and report the number of trials actually
  performed. Aggregate statistics can be added when repeat trials are
  available.

### 4. Results

#### 4.1 Image generation and perception

Show the initial observation, target image and detection/matching output.
Report pose-estimation results supported by available data, and identify
which perception and generation operations have been evaluated.

#### 4.2 Manipulation of individual objects

Present the initial experiments with lifting, grasping and pushing. For each
object, explain the observed failure modes, the corrective method and the
resulting measured performance.

#### 4.3 Complete rearrangement sequence

Show the successive fork, plate and knife movements and the final scene.
The documented successful run on 20 December 2026 used recorded targets and
the full automatic manipulation sequence from the simulation's initial state.

| Object | Net displacement (mm) | Error relative to accepted target (mm) |
|---|---:|---:|
| Fork | 114.8 | 14.8 |
| Plate | 93.5 | 1.7 |
| Knife | 292.0 | 13.7 |

These are measurements from one successful execution. Include the
requested-target error and orientation error where recoverable from the logs,
along with the earlier unsuccessful frozen-code trials and automatic
recoveries. The accepted-target error measures execution performance,
whereas the requested-target error also reflects the adjustment made to
the intended arrangement.

#### 4.4 Robustness and reproducibility

Report interruptions and recoveries, collisions or safety stops, and the
outcome of repeated executions with unchanged code when such data are
available. Describe the effect of constraints such as the plate blocking
the knife, grasp instability and insufficient finger clearance.

### 5. Discussion

- Interpret how far the vision-to-action approach has been reproduced and
  what the successful simulations demonstrate.
- Compare the original architecture and our implementation at the level
  of methods and hardware, taking account of the different experimental
  protocols and metrics.
- Discuss the trade-off between accurate goal reproduction, physical
  feasibility and safe manipulation.
- Discuss the limitations of image correspondence, depth interpretation,
  geometric approximations, fixed-base simulation, measured Gazebo poses,
  and the number of repeat trials.
- Discuss the requirements for using actual perception feedback and executing
  the same task on TIAGo hardware.

### 6. Conclusion

Answer the research question in light of the observed evidence, summarize the
main engineering contributions, and outline future work on automatic target
generation, improved pose estimation, repeated evaluation and physical
execution.

### End matter

- Acknowledgments and author contributions, to be supplied by the team.
- References, using a BibTeX file containing verified primary publications.
- Code and data availability, including the repository version, scene
  configuration, target images and experimental logs available to readers.
- Appendices for detailed ROS commands, robot geometry, pose conventions,
  additional experiments and failure logs.

## Planned figures and tables

| Item | Purpose |
|---|---|
| Figure 1 | Research concept — initial image, generated target and achieved arrangement |
| Figure 2 | Architecture and data flow from perception to ROS manipulation |
| Figure 3 | Image segmentation, object centres, axes and correspondence |
| Figure 4 | Coordinate frames and geometric projection from 2D to 3D |
| Figure 5 | Manipulation strategies for fork, plate and knife |
| Figure 6 | Sequence snapshots from the initial state to final arrangement |
| Table 1 | Comparison of original DALL-E-Bot and VA50 methods |
| Table 2 | Simulation configuration and evaluation conditions |
| Table 3 | Requested and accepted target errors, final poses and execution outcomes |

### Figure production and simulation evidence

Prepare illustrations alongside the relevant sections of the manuscript.
For each figure, establish the scientific information it should convey,
the required source material and a suitable format.

- Use open-source tools such as TikZ, Inkscape or Graphviz for architecture
  and coordinate-frame diagrams, and Matplotlib for plots of measured data.
  Prefer editable vector sources and PDF or SVG exports for diagrams, with
  consistent typography, labels, units and numbering.
- Use actual initial and target images, segmentation overlays and Gazebo or
  RViz screenshots for experimental illustrations. Preserve the correspondence
  between images, trial conditions and reported measurements.
- Propose or request specific simulation views when drafting a section that
  needs them. In particular, consider a top-down sequence showing the initial
  arrangement, fork displacement, plate limit, knife detour and final
  arrangement, plus a side view of the gripper where it clarifies contact
  geometry. Capture additional images from a documented simulation run when
  the existing material is insufficient.
- Search for suitable open-source diagram tools, publication guidance or
  primary references when the available tools and local sources are
  insufficient for the figure or claim being prepared.

## Sources already available

- [DALL-E-Bot original paper](<19_dall_e_bot_introducing_web_sca(article).pdf>)
  — research question, original approach and evaluation.
- [Analysis of the DALL-E-Bot experiment](Experience.md)
  — detailed methodological decomposition and reproduction protocol.
- [Visual imagination literature review](Rapport_Prise_de_decision_imagination_visuelle.pdf)
  — candidate related work, models and subsequent developments.
- [Modernized VA50 pipeline proposal](VA50_Pipeline_Modernise_Gratuit.pdf)
  — alternative architecture choices and directions for the discussion.
- [Robotics development history](robotique/historique_developpement_robotique.md)
  — experiments, failure modes, corrections and measured results.
- [Implementation and reproduction instructions](../noetic-tiago/README.md)
  — current system, launch commands and validation status.

## Proposed writing order

Start with the Introduction and research question. Then develop Related Work
and the Materials and Methods sections using the available sources and
implementation. Assemble the actual experimental evidence and figures before
writing Results, followed by Discussion and Conclusion. Write the abstract
after the results and scope have been settled.

After every manuscript revision, compile `main.tex` and update
[`output/pdf/main.pdf`](output/pdf/main.pdf) for reading and review. Check
the compilation log, citations and figure layout before sharing the PDF.
