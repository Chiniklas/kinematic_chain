# Mechanism 1 — fixed AB, driven ADE

Source of truth: `mechanism.yaml` (schema version 1).

## Validation summary

- mechanism: mechanism_1
- nodes: 8 (7 revolute + 1 reference)
- bodies including ground: 6
- equivalent lower pairs: 7
- independent loops: 2
- planar Gruebler mobility: 1
- warning: mechanism status is original_nominal_geometry

## Photo calibration

| Field | Value |
|---|---|

## Nodes

| Node | Source | Kind | Role | Fixed | Confidence |
|---|---|---|---|---|---|
| a | — | revolute | — | yes | — |
| b | — | revolute | — | yes | — |
| c | — | revolute | — | no | — |
| d | — | revolute | — | no | — |
| e | — | revolute | — | no | — |
| f | — | revolute | — | no | — |
| g | — | revolute | — | no | — |
| h | — | reference | — | no | — |

## Bodies and members

| Body | Kind | Nodes | Role | Confidence |
|---|---|---|---|---|
| ground | ground | a, b | — | — |
| input_body | rigid_body | a, d, e | — | — |
| central_body | rigid_body | c, d, g | — | — |
| distal_body | rigid_body | f, g, h | — | — |
| loop_1_coupler | binary_link | b, c | — | — |
| link_ef | binary_link | e, f | — | — |

## Joint incidence

| Node | Joint type | Incident bodies | Equivalent lower pairs |
|---|---|---|---|
| a | revolute | ground, input_body | 1 |
| b | revolute | ground, loop_1_coupler | 1 |
| c | revolute | central_body, loop_1_coupler | 1 |
| d | revolute | input_body, central_body | 1 |
| e | revolute | input_body, link_ef | 1 |
| f | revolute | distal_body, link_ef | 1 |
| g | revolute | central_body, distal_body | 1 |

## Dimensions

| Dimension | Body | Nodes | Value | Units | Source | Uncertainty |
|---|---|---|---|---|---|---|
| L_ab | ground | a, b | 19.901725176476535 | mm | original_nominal_parameters | — |
| L_ad | input_body | a, d | 40.0 | mm | original_nominal_parameters | — |
| L_ae | input_body | a, e | 35.872554481107144 | mm | original_nominal_parameters | — |
| L_de | input_body | d, e | 10.207848206159806 | mm | original_nominal_parameters | — |
| L_bc | loop_1_coupler | b, c | 58.24308079255945 | mm | original_nominal_parameters | — |
| L_cd | central_body | c, d | 11.00840156425991 | mm | original_nominal_parameters | — |
| L_cg | central_body | c, g | 22.270359337020135 | mm | original_nominal_parameters | — |
| L_dg | central_body | d, g | 24.0 | mm | original_nominal_parameters | — |
| L_ef | link_ef | e, f | 37.697086300977986 | mm | original_nominal_parameters | — |
| L_fg | distal_body | f, g | 10.528642695048589 | mm | original_nominal_parameters | — |
| L_gh | distal_body | g, h | 20.0 | mm | original_nominal_parameters | — |
| L_fh | distal_body | f, h | 18.97082805256534 | mm | original_nominal_parameters | — |

## Loops

| Loop | Node cycle | Body cycle |
|---|---|---|
| loop_1 | a, b, c, d | ground, loop_1_coupler, central_body, input_body |
| loop_2 | d, g, f, e | central_body, distal_body, link_ef, input_body |

## Model readiness

| Analysis | Status |
|---|---|

## Workspace analysis settings

| Setting | Value |
|---|---|
| q_min_deg | 0.0 |
| q_max_deg | 90.0 |
| steps | 181 |
| solver_tolerance_mm | 1e-09 |
| max_iterations | 200 |

## Nominal body mass model

| Body | Mass [g] | Centre node weights |
|---|---|---|

## Nominal point masses

| Mass | Node | Mass [g] |
|---|---|---|

Mass-model status: `not provided`.
