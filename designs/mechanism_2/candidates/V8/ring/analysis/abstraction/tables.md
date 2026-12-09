# V8 mechanism2 — ring

Source of truth: `mechanism.yaml` (schema version 1).

## Validation summary

- mechanism: mechanism2_ring_V8
- nodes: 8 (7 revolute + 1 reference)
- bodies including ground: 6
- equivalent lower pairs: 7
- independent loops: 2
- planar Gruebler mobility: 1
- warning: mechanism status is accepted_sampled_planar_candidate

## Photo calibration

| Field | Value |
|---|---|
| image | sources/real_thing.jpg |
| image_orientation | exif_autorotated_landscape |
| image_size_pixels | 4032, 3024 |
| pixels_per_mm | 24.3 |
| relative_uncertainty | 0.08 |
| method | XL330 case and mounting geometry visible in the photograph |
| reference_component | DYNAMIXEL XL330-M288-T |
| reference_dimensions_mm | 20.0, 34.0, 26.0 |
| reference_url | https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/ |

## Nodes

| Node | Source | Kind | Role | Fixed | Confidence |
|---|---|---|---|---|---|
| a | A | revolute | actuated base pivot | yes | high |
| b | B | revolute | input crank endpoint | no | high |
| c | C | revolute | loop 1 / loop 2 junction | no | high |
| d | D | revolute | ADE-to-CDG revolute connection | yes | high |
| e | E | revolute | lower coupler ground pivot | yes | high |
| f | F | revolute | lower coupler / distal-body joint | no | high |
| g | G | revolute | CDG-to-FGH revolute connection | no | high |
| h | H | reference | mechanism output TCP | no | high |

## Bodies and members

| Body | Kind | Nodes | Role | Confidence |
|---|---|---|---|---|
| ground | ground | a, d, e | fixed ADE frame | high |
| input_crank | binary_link | a, b | actuated crank | high |
| loop_1_coupler | binary_link | b, c | first-stage coupler | high |
| central_body | rigid_body | c, d, g | rigid CDG body | high |
| link_ef | binary_link | e, f | lower distal coupler | high |
| distal_body | rigid_body | f, g, h | rigid FGH distal output body | high |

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
| L_ab | input_crank | a, b | 21.19429272871259 | mm | constrained_optimization | — |
| L_bc | loop_1_coupler | b, c | 28.215089568994127 | mm | constrained_optimization | — |
| L_cd | central_body | c, d | 16.7313564614471 | mm | constrained_optimization | — |
| L_ad | ground | a, d | 22.74009206068819 | mm | fixed_mount | — |
| L_ae | ground | a, e | 41.05665741740755 | mm | constrained_optimization | — |
| L_de | ground | d, e | 19.189668049238435 | mm | constrained_optimization | — |
| L_cg | central_body | c, g | 59.23887410379202 | mm | constrained_optimization | — |
| L_dg | central_body | d, g | 71.45266243257143 | mm | constrained_optimization | — |
| L_ef | link_ef | e, f | 60.0 | mm | constrained_optimization | — |
| L_fg | distal_body | f, g | 59.999999999998956 | mm | constrained_optimization | — |
| L_gh | distal_body | g, h | 89.22714340617634 | mm | constrained_optimization | — |
| L_fh | distal_body | f, h | 30.84883790946611 | mm | constrained_optimization | — |

## Loops

| Loop | Node cycle | Body cycle |
|---|---|---|
| loop_1 | a, b, c, d | input_crank, loop_1_coupler, central_body, ground |
| loop_2 | d, g, f, e | central_body, distal_body, link_ef, ground |

## Nominal human hand model

Reference: `ring`; pose: `horizontal_extension`.

| Node | Index | Kind | Position [mm] |
|---|---|---|---|
| hand_wrist_dorsal | — | palm_reference | -90.0, 0.0 |
| hand_mcp | 1 | anatomical_revolute | 0.0, 0.0 |
| hand_pip | 2 | anatomical_revolute | 44.0, 0.0 |
| hand_dip | 3 | anatomical_revolute | 70.0, 0.0 |
| hand_distal_contact | R4 | attachment_revolute | 83.0, 0.0 |
| hand_tip | — | terminal_reference | 96.0, 0.0 |

| Segment | Joints | Length [mm] | Width [mm] | Shape |
|---|---|---|---|---|
| palm | hand_wrist_dorsal, hand_mcp | 90.0 | 25.0 | rounded_rectangle |
| proximal_phalanx | hand_mcp, hand_pip | 44.0 | 20.0 | rounded_rectangle |
| middle_phalanx | hand_pip, hand_dip | 26.0 | 15.0 | rounded_rectangle |
| distal_phalanx | hand_dip, hand_tip | 26.0 | 10.0 | rounded_rectangle |

## Exoskeleton attachments

| Attachment | Mechanism | Hand reference | Hand interface | Connector | Dorsal clearance [mm] |
|---|---|---|---|---|---|
| dorsal_input_mount | d | hand_mcp | fixed_dorsal_mount | upper_surface_of_first_joint | 7.0 |
| distal_output_rod | h | hand_distal_contact | revolute | binary_rod | — |

## Model readiness

| Analysis | Status |
|---|---|
| topology_plot | ready |
| combined_hand_abstraction | ready_assumed_nominal_index_attachment |
| numeric_link_table | ready_remeasured_dimensions |
| kinematic_sweep | ready_remeasured_geometry |
| optimization | adam_crank_driven_passive_hand_synergy_skeleton |
| input_torque | ready_nominal_placeholder_mass_model |

## Workspace analysis settings

| Setting | Value |
|---|---|
| q_min_deg | 0.0 |
| q_max_deg | 43.71309529960024 |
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
