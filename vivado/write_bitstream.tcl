# Emit a .bit + .hwh + manifest from an ALREADY-ROUTED checkpoint.
#
#   vivado -mode batch -source vivado/write_bitstream.tcl \
#          -tclargs <project-dir> <strategy> [tag]
#
#   vivado -mode batch -source vivado/write_bitstream.tcl \
#          -tclargs ggx_bd_2clk Performance_Explore
#
# NO RE-IMPLEMENTATION, DELIBERATELY. run_bd_impl.tcl's `reset_run synth_1` would
# destroy the routed checkpoint that IS the measured result, and re-running it to
# get a bitstream would mean the .bit and the published WNS came from different
# P&R runs. So this opens the existing checkpoint and writes a bitstream from it.
# The .hwh is a block-design artifact produced at BD generation, not an
# implementation artifact, so it is simply copied.
#
# WHY THE MANIFEST. This repo's standing rule is that a number is meaningless
# without the configuration that produced it, and its recorded failure mode is
# figures spliced across builds. A bitstream on a board is the easiest place in
# the whole flow to lose track of which configuration is running. So every .bit
# ships with a JSON sidecar naming the git SHA, strategy, WNS/TNS/endpoints, DSP,
# clocks, c_sg_length_width and the file hashes -- and the host stamps that
# manifest into every result row. That is what makes "never splice" mechanical
# rather than aspirational.
#
# The tag encodes every axis a number could be spliced across, not just
# frequency: ggx_2clk_150_200_btt14. Never emit a bare ggx.bit.

set origin [file normalize [file join [file dirname [info script]] ..]]
if {$argc < 2} {
  error "usage: -tclargs <project-dir> <strategy> \[tag\]"
}
set projname [lindex $argv 0]
set strategy [lindex $argv 1]
set projdir  $origin/vivado/$projname
set runsdir  $projdir/ggx_bd.runs
set dcp      $runsdir/impl_1/design_1_wrapper_routed.dcp

if {![file exists $dcp]} {
  error "no routed checkpoint at $dcp -- run vivado/run_bd_impl.tcl first"
}

# --- Config read back from the block design, never assumed ------------------
# Parsed out of the .hwh rather than hardcoded, so a manifest can never claim a
# configuration the bitstream does not actually have.
set hwh [glob -nocomplain $projdir/ggx_bd.gen/sources_1/bd/design_1/hw_handoff/design_1.hwh]
if {[llength $hwh] != 1} {
  error "expected exactly one design_1.hwh under $projdir, found [llength $hwh]"
}
set hwh [lindex $hwh 0]
set fh [open $hwh r]; set hwh_text [read $fh]; close $fh

# Format in the .hwh is:  NAME="C_SG_LENGTH_WIDTH" VALUE="14"/>
proc hwh_param {text name} {
  if {[regexp "$name\"\\s+VALUE=\"(\[^\"\]+)\"" $text -> v]} { return $v }
  error "could not read $name out of the .hwh -- refusing to write a manifest\
         that guesses the configuration a bitstream was built with"
}
set btt_width [hwh_param $hwh_text "C_SG_LENGTH_WIDTH"]
set s2mm_w    [hwh_param $hwh_text "C_S_AXIS_S2MM_TDATA_WIDTH"]

if {$argc > 2} {
  set tag [lindex $argv 2]
} else {
  set tag "ggx_2clk_150_200_btt$btt_width"
}

# --- Open the checkpoint and RE-DERIVE timing -------------------------------
open_checkpoint $dcp
# report_timing_summary FIRST. On a freshly opened checkpoint get_timing_paths
# returns an empty list until timing has been analysed, and get_property on an
# empty object fails with a thoroughly unhelpful "Invalid option value ''".
# run_bd_impl.tcl gets away with querying directly only because it reports first.
set tmp_rpt $projdir/.write_bitstream_timing.rpt
report_timing_summary -quiet -file $tmp_rpt

set paths [get_timing_paths -quiet -max_paths 1 -delay_type max]
if {[llength $paths] == 0} {
  error "no timing paths found in $dcp -- the checkpoint is not a routed design,\
         or timing was not analysed. Refusing to emit an unlabelled bitstream."
}
set wns [get_property SLACK $paths]
set failing [llength [get_timing_paths -quiet -max_paths 100000 -slack_lesser_than 0 -delay_type max]]
# TNS from the summary report just written, not from get_runs -- there is no run
# object in a checkpoint-only session.
set tns "n/a"
set fh [open $tmp_rpt r]; set tmp_text [read $fh]; close $fh
if {[regexp {WNS\(ns\).*?\n[-\s]+\n\s+(-?\d+\.\d+)\s+(-?\d+\.\d+)\s+(\d+)} $tmp_text -> s_wns s_tns s_eps]} {
  set tns $s_tns
  if {abs($s_wns - $wns) > 0.0005} {
    error "internal disagreement: get_timing_paths says $wns, this run's own\
           summary says $s_wns"
  }
  if {$s_eps != $failing} {
    puts "WARNING: failing-endpoint count differs (path query $failing, summary $s_eps)"
  }
}
set dsp  [llength [get_cells -quiet -hier -filter {PRIMITIVE_TYPE =~ *DSP*}]]
set luts [llength [get_cells -quiet -hier -filter {PRIMITIVE_GROUP == LUT}]]
# A zero here means the filter missed, not that the design has none. DSP is
# under a standing requirement (must not exceed 79), so a wrong count in this
# field would be a false claim in the artifact the board trusts.
if {$dsp == 0 || $luts == 0} {
  error "resource query returned zero (DSP $dsp, LUT $luts) -- the primitive\
         filter is wrong for this device family; fix it rather than shipping a\
         manifest that understates what is on the die"
}

# Cross-check against the on-disk timing report for this variant+strategy. The
# checkpoint and the report are the two artifacts that must agree before a
# bitstream is allowed to carry their number.
set rpt $origin/vivado/${projname}_${strategy}_timing_summary.rpt
if {[file exists $rpt]} {
  set fh [open $rpt r]; set rpt_text [read $fh]; close $fh
  if {[regexp {\n\s+(-?\d+\.\d+)\s+(-?\d+\.\d+)\s+(\d+)\s+\d+\s+} $rpt_text -> r_wns r_tns r_eps]} {
    if {abs($r_wns - $wns) > 0.0005} {
      error "WNS disagreement: checkpoint says $wns, $rpt says $r_wns.\
             One of them is stale -- refusing to label a bitstream with either."
    }
    puts "BITSTREAM_WNS_CROSSCHECK ok checkpoint=$wns report=$r_wns"
  } else {
    puts "WARNING: could not parse a WNS out of $rpt; cross-check SKIPPED"
  }
} else {
  puts "WARNING: no timing report at $rpt; cross-check SKIPPED"
}

set timing_met [expr {$wns >= 0 && $failing == 0}]
if {!$timing_met} {
  puts "WARNING: TIMING NOT MET (WNS $wns, $failing failing endpoints)."
  puts "         Emitting anyway, manifest will carry timing_met=false."
  puts "         Every measurement from this bitstream must be labelled TIMING NOT MET."
}

# --- Emit --------------------------------------------------------------------
set deploy $origin/deploy
file mkdir $deploy
write_bitstream -force $deploy/$tag.bit
file copy -force $hwh $deploy/$tag.hwh

# --- Manifest ----------------------------------------------------------------
proc sha256 {path} {
  if {[catch {exec sha256sum $path} out]} { return "unavailable" }
  return [lindex [split $out] 0]
}
set git_sha [string trim [exec git -C $origin rev-parse HEAD]]
set git_dirty [expr {[string length [string trim [exec git -C $origin status --porcelain]]] > 0}]

set fh [open $deploy/$tag.json w]
puts $fh "{"
puts $fh "  \"tag\": \"$tag\","
puts $fh "  \"project\": \"$projname\","
puts $fh "  \"strategy\": \"$strategy\","
puts $fh "  \"git_sha\": \"$git_sha\","
puts $fh "  \"git_dirty\": [expr {$git_dirty ? "true" : "false"}],"
puts $fh "  \"timing_met\": [expr {$timing_met ? "true" : "false"}],"
puts $fh "  \"wns_ns\": $wns,"
puts $fh "  \"tns_ns\": \"$tns\","
puts $fh "  \"failing_endpoints\": $failing,"
puts $fh "  \"dsp\": $dsp,"
puts $fh "  \"lut\": $luts,"
puts $fh "  \"fclk0_mhz\": 150,"
puts $fh "  \"fclk1_mhz\": 200,"
puts $fh "  \"c_sg_length_width\": $btt_width,"
puts $fh "  \"max_transfer_bytes\": [expr {int(pow(2,$btt_width)) - 1}],"
puts $fh "  \"s2mm_stream_bits\": $s2mm_w,"
puts $fh "  \"bytes_per_sample\": 4,"
puts $fh "  \"bit_sha256\": \"[sha256 $deploy/$tag.bit]\","
puts $fh "  \"hwh_sha256\": \"[sha256 $deploy/$tag.hwh]\","
puts $fh "  \"checkpoint\": \"[file tail $dcp]\","
puts $fh "  \"checkpoint_mtime\": \"[clock format [file mtime $dcp] -format {%Y-%m-%dT%H:%M:%S}]\""
puts $fh "}"
close $fh

puts "=== BITSTREAM EMITTED ==="
puts "TAG $tag"
puts "WNS $wns  FAILING $failing  DSP $dsp  TIMING_MET $timing_met"
puts "SG_LENGTH_WIDTH $btt_width  MAX_TRANSFER_BYTES [expr {int(pow(2,$btt_width)) - 1}]"
puts "FILES $deploy/$tag.bit $deploy/$tag.hwh $deploy/$tag.json"
puts "=== END ==="
