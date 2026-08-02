# DSP register census: which operand ports reach the multiply array unregistered.
#
# Written to re-derive #40; kept because the question recurs. Point it at any
# routed checkpoint by editing the open_checkpoint line.
#
# Two questions, not one:
#   1. Which failing endpoints are a DSP operand port, and which port?
#   2. Is AREG=0 (or BREG=0) actually PREDICTIVE of failure? A census of the
#      whole DSP population answers that; the failing list alone cannot.
open_checkpoint /home/darchb/Projects/FPGA-GGX-Sampler/sim/harness_runs/20260802T040228Z-b994b8b/routed.dcp

proc blockof {name} {
  set parts [split $name /]
  if {[llength $parts] <= 1} { return "(top)" }
  return [lindex $parts 0]
}

# ---------------------------------------------------------------------------
# 1. Census of every DSP48 in the design.
# ---------------------------------------------------------------------------
set dsps [get_cells -hier -filter {REF_NAME =~ DSP48*}]
puts "R40 dsp_total [llength $dsps]"
array unset cfg
foreach c $dsps {
  set n [get_property NAME $c]
  set cfg($n) [list [get_property AREG $c] [get_property BREG $c] \
                    [get_property CREG $c] [get_property ADREG $c] \
                    [get_property DREG $c] [get_property MREG $c] \
                    [get_property PREG $c] [get_property USE_DPORT $c]]
}

# ---------------------------------------------------------------------------
# 2. Every failing endpoint, tagged with what it lands on.
# ---------------------------------------------------------------------------
set paths [get_timing_paths -setup -max_paths 200000 -slack_lesser_than 0.0 \
             -nworst 1 -unique_pins]
puts "R40 failing_total [llength $paths]"

array unset dsp_fail
set fh [open rederive40.rpt w]
foreach p $paths {
  set eppin [get_property ENDPOINT_PIN $p]
  set epn   [get_property NAME $eppin]
  set cell  [get_cells -of_objects $eppin]
  set ref   [get_property REF_NAME $cell]
  set cn    [get_property NAME $cell]
  set slack [get_property SLACK $p]
  set ll    [get_property LOGIC_LEVELS $p]
  set spn   [get_property NAME [get_property STARTPOINT_PIN $p]]

  # Port = the pin's bus name, e.g. .../t2a_z0_reg/A[0] -> A
  set port [lindex [split [file tail $epn] \[] 0]

  if {[string match DSP48* $ref]} {
    if {![info exists dsp_fail($cn,$port)]} { set dsp_fail($cn,$port) 0 }
    incr dsp_fail($cn,$port)
    lassign $cfg($cn) a b cc ad d m pr ud
    puts $fh [format "%.3f DSP %-52s port=%-3s levels=%d AREG=%s BREG=%s ADREG=%s MREG=%s PREG=%s DPORT=%s from=%s" \
              $slack $cn $port $ll $a $b $ad $m $pr $ud $spn]
  } else {
    puts $fh [format "%.3f %-8s %-52s levels=%d from=%s" $slack $ref $cn $ll $spn]
  }
}
close $fh

# ---------------------------------------------------------------------------
# 3. Per-DSP-port rollup, with that DSP's register config.
# ---------------------------------------------------------------------------
foreach k [lsort [array names dsp_fail]] {
  lassign [split $k ,] cn port
  lassign $cfg($cn) a b cc ad d m pr ud
  puts [format "R40 site block=%-22s cell=%-44s port=%s eps=%2d AREG=%s BREG=%s ADREG=%s MREG=%s PREG=%s DPORT=%s" \
        [blockof $cn] $cn $port $dsp_fail($cn,$port) $a $b $ad $m $pr $ud]
}

# ---------------------------------------------------------------------------
# 4. Is AREG=0 predictive? Cross-tabulate the whole population.
# ---------------------------------------------------------------------------
array unset tab
foreach c $dsps {
  set n [get_property NAME $c]
  lassign $cfg($n) a b cc ad d m pr ud
  set failing 0
  foreach k [array names dsp_fail] {
    if {[lindex [split $k ,] 0] eq $n} { set failing 1; break }
  }
  set key "AREG=$a,BREG=$b,MREG=$m,PREG=$pr,ADREG=$ad,DPORT=$ud"
  if {![info exists tab($key,f)]} { set tab($key,f) 0; set tab($key,n) 0 }
  incr tab($key,n)
  if {$failing} { incr tab($key,f) }
}
foreach k [lsort [array names tab *,n]] {
  set key [string range $k 0 end-2]
  puts [format "R40 config %-52s dsps=%2d with_a_failing_port=%2d" $key $tab($key,n) $tab($key,f)]
}
puts "R40_DONE"

# ---------------------------------------------------------------------------
# Note on reading the output (#40, re-derived at b994b8b).
#
# The predictive property is NOT AREG=0. 18 of 79 DSPs have AREG=0 and 11 of
# them have no failing path; one failing site has AREG=2. What matters is
# whether ANY register sits between a DRIVEN operand pin and the multiply
# array:
#   - USE_DPORT=1 -> ADREG catches it, pin setup ~1.756 ns
#   - USE_DPORT=0 and that port unregistered -> the whole 18x25 array is inside
#     the pin's setup, 3.7-3.9 ns of the 5 ns period
#   - a port tied to a constant has no timing path at all, which is why 38
#     DSPs sit at AREG=1 BREG=0 with nothing failing
# Read the `config` lines with that in mind; the raw AREG column will mislead.
