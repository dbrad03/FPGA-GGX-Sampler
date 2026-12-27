# Floorplan constraints for the in-context block design (design_1_wrapper).
#
# See vivado/FLOORPLAN_GUIDE.md for the workflow. In short:
#   Open Implemented Design -> Layout: Floorplanning -> Draw Pblock -> drag the
#   instance from the Netlist pane -> File > Constraints > Save.
#
# Instance paths are rooted at the BD wrapper, e.g.
#   design_1_i/ggx_0/u_axis_ggx_control/u_reproject_normalize
#
# Anything Vivado writes here is a MEASUREMENT, not a decision: record the WNS it
# produced in docs/archive/handoff.md next to the constraint, or the next reader cannot
# tell a good Pblock from a bad one. WNS is the bar (docs/archive/handoff.md standing
# requirements) -- endpoint or TNS gains do not substitute for it.

# -----------------------------------------------------------------------------
# pb_sampler -- issue #42, experiment 1 of FLOORPLAN_GUIDE.md.
#
# u_sampler (3,586 cells) was split X0Y0=3,246 / X1Y0=304 / X0Y1=2, and the
# datapath's worst path at 208ea8e was hash1/cmul_pp7 -> cmul_pp8 inside this
# block: -0.596, six logic levels, route 2.962 ns of 4.813 ns (~62%). This
# constrains the whole block into X0Y0 to measure how much of that route is
# distance across the column boundary.
#
# FIT (measured on design_1_wrapper_routed.dcp before implementing, not after):
#   LUT   992 / 10,000   9.9%
#   FF  1,979 / 20,000   9.9%
#   DSP    48 /     60  80.0%   <-- the real packing pressure, see below
# The ticket's "roughly a third fill with no packing pressure at all" counted
# LUT/FF only. u_sampler holds 48 of the 60 DSP sites in X0Y0, so this Pblock
# also evicts the 15 unconstrained DSPs currently sharing the region. DSP
# columns are fixed sites, so the placer has little freedom left on that
# resource -- this is above the ~70% the guide warns about.
#
# MEASURED (vivado -mode batch -source vivado/run_bd_impl.tcl). Full write-up in
# docs/archive/handoff.md, "pb_sampler".
#
#                      208ea8e, no Pblocks     with pb_sampler
#   design WNS         -0.650                  -0.671   <-- REGRESSION
#   design TNS         -39.053                 -20.164
#   failing endpoints  241                     185
#   ggx_0              -0.596                  -0.478   <-- the target, +0.118
#   axi_dma_0          -0.650                  -0.671   <-- holds design WNS
#
# WNS is the bar (docs/archive/handoff.md standing requirements), so the TNS and
# endpoint gains do NOT offset the -0.021: as a design-level change this is a
# regression. It is kept here because it is the measurement issue #42 asked for
# and because ggx_0's own +0.118 is the answer to "does the floorplan lever work
# on the datapath" -- yes, and by less than the path needs. The DMA holds design
# WNS and no Pblock can help it. Delete this Pblock if you want the -0.650 back.
# -----------------------------------------------------------------------------
create_pblock pb_sampler
add_cells_to_pblock [get_pblocks pb_sampler] \
  [get_cells [list design_1_i/ggx_0/inst/u_axis_ggx_control/u_sampler]]
resize_pblock [get_pblocks pb_sampler] -add {CLOCKREGION_X0Y0:CLOCKREGION_X0Y0}
