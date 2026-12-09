# Default legalizer with -marker_rule, then improve_placement and
# optimize_mirroring: every step keeps the rule.
source "helpers.tcl"
read_lef marker_rule.lef
read_def marker_rule_place.def
detailed_placement -marker_rule {MK 0.25 0.25}
check_placement -verbose
improve_placement
optimize_mirroring
check_placement -verbose

set def_file [make_result_file marker_rule4.def]
write_def $def_file
diff_file marker_rule4.defok $def_file
