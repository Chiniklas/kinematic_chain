# Origin of the finger linkage and Mechanism 2

Recovered from repository history on 2026-12-09. These files are historical
design evidence, not current commands or agent instructions.

## Recorded original concept

The first commit, `5cfa699` ("first push"), describes a biomimetic finger with
three serial moving links and one motor at R01. Two constant-length passive
rods couple the finger joints:

- P0–B2 connects the base to link 2 and closes the first loop.
- A1–C3 connects link 1 to link 3 and closes the second loop. It passes behind
  link 2 without a joint to that link.

Its six bodies including ground and seven revolute joints give planar mobility
`3 × (6 − 1) − 2 × 7 = 1`. The original synthesis targeted monotonic finger
closure with PIP flexion tracking the input and DIP flexion tracking 0.70 of PIP.
These are historical targets, not the current V8 optimization objective.

Preserved verbatim from that commit:

- [Original project README](mechanism1/original_README.md)
- [Original topology specification](mechanism1/rule.md)
- [Front CAD view](mechanism1/front.png)
- [Back CAD view](mechanism1/back.png)
- [Annotated explanation](mechanism1/explanation.png)

## Transition to Mechanism 2

Commit `9c93d4d` ("refactor repo to suit new mechanism optimization and analysis")
changes the active target to Mechanism 2, reconstructed from an assembly photograph.
It also records six bodies, seven equivalent revolute pairs and two closed loops.
Its early point labels differ from the current A–H convention; use the current
definition for joint incidence and dimensions.

The current mechanism has loops A–B–C–D–A and D–G–F–E–D, with ADE fixed,
CDG and FGH rigid ternary bodies, and one input at A. The FGH output body drives
the finger through H–R4. Its source images remain in
`designs/mechanism_2/nominal/sources/`.

On 2026-12-09 the designer recalled the progression as inspiration from a
joint-mimicking finger design to this two-closed-loop mechanism. The two commits
support that sequence. No contemporaneous decision record explicitly explaining
why Mechanism 2 was selected over the original concept has been found.
This recollection is distinguished from the surviving historical evidence.

## Reference literature retained in the repository

- `docs/07318895.pdf`: *Design and Analysis of an Underactuated Anthropomorphic
  Finger for Upper Limb Prosthetics*. Its abstract describes two crossed
  four-bar linkages coupling a three-phalanx finger.
- `docs/s41467-021-27261-0.pdf`: *Integrated linkage-driven dexterous
  anthropomorphic robotic hand*.
- `docs/sylink/2606.14250v1.pdf`: *SyLink Hand: A Synergy-Inspired Linkage-Driven
  Anthropomorphic Hand for Human-Like Dexterity*. The original README explicitly
  discusses its finger and thumb coupling diagrams.

These are plausible technical context, not proof that any one paper caused the
choice of Mechanism 2.
