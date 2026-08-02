# Floorplan constraints for the in-context block design (design_1_wrapper).
#
# EMPTY BY DESIGN. This file exists so that Pblocks drawn in the Vivado GUI have
# a tracked home -- before it, build_bd_project.tcl added no constraints file at
# all, so every floorplan experiment died with the project.
#
# See vivado/FLOORPLAN_GUIDE.md for the workflow. In short:
#   Open Implemented Design -> Layout: Floorplanning -> Draw Pblock -> drag the
#   instance from the Netlist pane -> File > Constraints > Save.
#
# Instance paths are rooted at the BD wrapper, e.g.
#   design_1_i/ggx_0/u_axis_ggx_control/u_reproject_normalize
#
# Anything Vivado writes here is a MEASUREMENT, not a decision: record the WNS it
# produced in docs/handoff.md next to the constraint, or the next reader cannot
# tell a good Pblock from a bad one. WNS is the bar (docs/handoff.md standing
# requirements) -- endpoint or TNS gains do not substitute for it.
