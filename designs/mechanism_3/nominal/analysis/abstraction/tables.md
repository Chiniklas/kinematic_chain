# Mechanism 3 — palmar R4 and normal HI

Source of truth: `mechanism.yaml` (schema version 1).

## Validation summary

- mechanism: mechanism_3
- nodes: 8 (7 revolute + 1 reference)
- bodies including ground: 6
- equivalent lower pairs: 7
- independent loops: 2
- planar Gruebler mobility: 1
- warning: mechanism status is interface_definition_unoptimized_seed

## Photo calibration

| Field | Value |
|---|---|

## Nodes

| Node | Source | Kind | Role | Fixed | Confidence |
|---|---|---|---|---|---|
| a | — | revolute | actuated base pivot | yes | — |
| b | — | revolute | input crank endpoint | no | — |
| c | — | revolute | loop 1 / loop 2 junction | no | — |
| d | — | revolute | ADE-to-CDG revolute connection | yes | — |
| e | — | revolute | lower coupler ground pivot | yes | — |
| f | — | revolute | lower coupler / distal-body joint | no | — |
| g | — | revolute | CDG-to-FGH revolute connection | no | — |
| h | — | reference | mechanism output TCP | no | — |

## Bodies and members

| Body | Kind | Nodes | Role | Confidence |
|---|---|---|---|---|
| ground | ground | a, d, e | fixed ADE frame | — |
| input_crank | binary_link | a, b | actuated crank | — |
| loop_1_coupler | binary_link | b, c | first-stage coupler | — |
| central_body | rigid_body | c, d, g | rigid CDG body | — |
| link_ef | binary_link | e, f | lower distal coupler | — |
| distal_body | rigid_body | f, g, h | rigid FGH distal output body | — |

## Joint incidence

| Node | Joint type | Incident bodies | Equivalent lower pairs |
|---|---|---|---|
| a | revolute | ground, input_crank | 1 |
| b | revolute | input_crank, loop_1_coupler | 1 |
| c | revolute | loop_1_coupler, central_body | 1 |
| d | revolute | ground, central_body | 1 |
| e | revolute | ground, link_ef | 1 |
| f | revolute | link_ef, distal_body | 1 |
| g | revolute | central_body, distal_body | 1 |

## Dimensions

| Dimension | Body | Nodes | Value | Units | Source | Uncertainty |
|---|---|---|---|---|---|---|
| L_ab | input_crank | a, b | 34.531 | mm | — | — |
| L_bc | loop_1_coupler | b, c | 54.193 | mm | — | — |
| L_cd | central_body | c, d | 26.287 | mm | — | — |
| L_ad | ground | a, d | 68.049 | mm | — | — |
| L_ae | ground | a, e | 84.148 | mm | — | — |
| L_de | ground | d, e | 16.821 | mm | — | — |
| L_cg | central_body | c, g | 55.415 | mm | — | — |
| L_dg | central_body | d, g | 65.532 | mm | — | — |
| L_ef | link_ef | e, f | 36.549 | mm | — | — |
| L_fg | distal_body | f, g | 26.983 | mm | — | — |
| L_gh | distal_body | g, h | 58.493 | mm | — | — |
| L_fh | distal_body | f, h | 44.523 | mm | — | — |

## Loops

| Loop | Node cycle | Body cycle |
|---|---|---|
| loop_1 | a, b, c, d | input_crank, loop_1_coupler, central_body, ground |
| loop_2 | d, g, f, e | central_body, distal_body, link_ef, ground |

## Model readiness

| Analysis | Status |
|---|---|

## Workspace analysis settings

| Setting | Value |
|---|---|
| q_min_deg | 0.0 |
| q_max_deg | 90.0 |
| steps | 181 |
| solver_tolerance_mm | 1e-05 |
| max_iterations | 100 |

## Nominal body mass model

| Body | Mass [g] | Centre node weights |
|---|---|---|

## Nominal point masses

| Mass | Node | Mass [g] |
|---|---|---|

Mass-model status: `not provided`.
