# check_placement -marker_rule, empty sites covered: a two-site unmarked
# cell between marked cells (row 0) and a two-site marked cell between
# unmarked cells (row 1) fail, so do two empty sites between unmarked cells
# (row 2, they count as marked) and the uncovered half of MKHALF4 between
# marked material (row 4). The unmarked cell at the start of row 0, two
# empty sites between marked cells (row 3), the flipped MKHALF4 and the
# wide runs pass.
source "helpers.tcl"
read_lef marker_rule.lef
read_def marker_rule_check.def
check_placement -verbose
catch { check_placement -verbose -marker_rule {MK 0.25 0.25} } msg
puts $msg
