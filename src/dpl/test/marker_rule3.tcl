# Diamond legalizer with -marker_rule: overlapping marked and unmarked cells
# are spread so that no unmarked run between marked material, and no marked
# run between unmarked cells, is narrower than 0.25.
source "helpers.tcl"
read_lef marker_rule.lef
read_def marker_rule_place.def
detailed_placement -use_diamond_legalizer -marker_rule {MK 0.25 0.25}
check_placement -verbose

set def_file [make_result_file marker_rule3.def]
write_def $def_file
diff_file marker_rule3.defok $def_file
