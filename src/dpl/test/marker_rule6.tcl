# -incremental keeps cells that are already legal. The marker run rule
# depends on the neighbours, so it is judged once the cells that stay are in
# the grid: the narrow runs of the check layout (legal positions, no
# overlaps) are all repaired, including a marked cell between two unmarked
# ones, which looks legal on an empty grid.
source "helpers.tcl"
read_lef marker_rule.lef
read_def marker_rule_check.def
detailed_placement -incremental -use_diamond_legalizer -marker_rule {MK 0.25 0.25}
check_placement -verbose

set def_file [make_result_file marker_rule6.def]
write_def $def_file
diff_file marker_rule6.defok $def_file
