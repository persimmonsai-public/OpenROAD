# check_placement -marker_rule with empty sites open (uncovered): row 2 now
# passes; two empty sites between marked cells (row 3) fail, and in row 4
# the marked half of MKHALF4 between empty sites and its own uncovered half
# fails too.
source "helpers.tcl"
read_lef marker_rule.lef
read_def marker_rule_check.def
catch { check_placement -verbose -marker_rule {MK 0.25 0.25 open} } msg
puts $msg
