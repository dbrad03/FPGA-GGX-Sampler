# Issue #32 structural verification, over a routed checkpoint.
#
# The recorded row says whether the design got better. This says whether it got
# better FOR THE REASON #32 claims: the fold/sign/bias chain that ran six CARRY4
# in the output register's cycle is now two cones, one per side of the new fold
# register, each with one carry chain per component.
#
# Run with:  vivado -mode batch -source sim/verify_32.tcl -tclargs <routed.dcp>

set dcp [lindex $argv 0]
open_checkpoint $dcp

set OCT u_reproject_normalize/u_oct32

# ---------------------------------------------------------------------------
# 1. The whole design's failing population, and who holds WNS now.
# ---------------------------------------------------------------------------
set paths [get_timing_paths -setup -max_paths 200000 -slack_lesser_than 0.0 \
             -nworst 1 -unique_pins]
puts "V32 total_failing [llength $paths]"

set oct_n 0
# Deliberately not a number. A block with no failing path has no worst slack,
# and printing 0.000 for that would read as a measurement.
set oct_worst none
foreach p $paths {
  set ep [get_property NAME [get_property ENDPOINT_PIN $p]]
  if {[string match "$OCT*" $ep]} {
    incr oct_n
    set s [get_property SLACK $p]
    if {$oct_worst eq "none" || $s < $oct_worst} { set oct_worst $s }
    puts [format "V32 oct32_endpoint slack=%.3f start=%s end=%s" $s \
          [get_property NAME [get_property STARTPOINT_PIN $p]] $ep]
  }
}
puts "V32 oct32_failing $oct_n worst=$oct_worst"

if {[llength $paths] > 0} {
  set w [lindex $paths 0]
  puts [format "V32 wns_holder slack=%.3f levels=%d start=%s end=%s" \
        [get_property SLACK $w] [get_property LOGIC_LEVELS $w] \
        [get_property NAME [get_property STARTPOINT_PIN $w]] \
        [get_property NAME [get_property ENDPOINT_PIN $w]]]
  # STARTPOINT_PIN's NAME prints a garbage bus index for some bit-blasted
  # registers in 2025.1 (t2a_x_reg[-1111111087]). The report text is the name
  # of record.
  set fh [open verify_32_wns.rpt w]
  puts $fh [report_timing -of_objects $w -input_pins -return_string]
  close $fh
}

# Every failing endpoint, so the family table in docs/archive/handoff.md is derived
# rather than guessed.
set fh [open verify_32_endpoints.rpt w]
foreach p $paths {
  puts $fh [format "%.3f %s -> %s" [get_property SLACK $p] \
            [get_property NAME [get_property STARTPOINT_PIN $p]] \
            [get_property NAME [get_property ENDPOINT_PIN $p]]]
}
close $fh

# ---------------------------------------------------------------------------
# 2. The two halves of the split cone, failing or not.
# ---------------------------------------------------------------------------
# Named by their endpoint register, so this reports the shape even when the
# path passes -- which is the point: the ticket's claim is about CARRY4 per
# cycle, and a passing path still has a shape.
proc shape {label pins} {
  if {[llength $pins] == 0} {
    puts "V32 MISSING $label -- no such pins in this netlist"
    return
  }
  set p [lindex [get_timing_paths -quiet -setup -to $pins -max_paths 1 -nworst 1] 0]
  if {$p eq ""} {
    puts "V32 MISSING $label -- no path to those pins"
    return
  }
  set cells [get_cells -quiet -of_objects $p]
  set n_carry 0
  set n_lut 0
  foreach c $cells {
    set ref [get_property REF_NAME $c]
    if {[string match CARRY4* $ref]} { incr n_carry }
    if {[string match LUT? $ref]}    { incr n_lut }
  }
  # survey_body.tcl makes the same point: the logic/route split is only in the
  # report TEXT, and there is no DATAPATH_ROUTE_DELAY property to ask for. Fail
  # loudly if the line changes shape rather than dying on an unset variable
  # further down -- section 3 below is the strongest claim this script makes and
  # must still run.
  set txt [report_timing -of_objects $p -input_pins -return_string]
  if {![regexp {Data Path Delay:\s+([\d.]+)ns\s+\(logic\s+([\d.]+)ns\s+\(([\d.]+)%\)\s+route\s+([\d.]+)ns\s+\(([\d.]+)%\)\)} \
        $txt -> tot ld lpct rd rpct]} {
    puts "V32 UNPARSED $label -- report_timing's 'Data Path Delay' line changed shape"
    set lpct "?"
  }
  puts [format "V32 cone=%s slack=%.3f levels=%d carry4=%d lut=%d logic_pct=%s%% start=%s end=%s" \
        $label [get_property SLACK $p] [get_property LOGIC_LEVELS $p] \
        $n_carry $n_lut $lpct \
        [get_property NAME [get_property STARTPOINT_PIN $p]] \
        [get_property NAME [get_property ENDPOINT_PIN $p]]]
}

# Divider output registers -> the new fold register.
shape fold [get_pins -quiet "$OCT/f_abs_*_reg*/D"]
# The fold register -> the output register (the old six-CARRY4 cycle's tail).
shape field_map [get_pins -quiet "$OCT/m00_axis_tdata_reg*/D"]

# ---------------------------------------------------------------------------
# 3. The fold register actually exists in fabric.
# ---------------------------------------------------------------------------
# #24's lesson: a stage written in the RTL is not a stage in the netlist until
# the netlist says so.
set f_abs [get_cells -quiet -hier -filter [list IS_SEQUENTIAL && NAME =~ $OCT/f_abs_*]]
puts "V32 f_abs_flops [llength $f_abs]"
set oct_carry [get_cells -quiet -hier -filter [list REF_NAME =~ CARRY4* && NAME =~ $OCT/*]]
puts "V32 oct32_carry4 [llength $oct_carry]"

puts "V32_DONE"
