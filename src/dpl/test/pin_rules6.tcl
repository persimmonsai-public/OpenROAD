# Diamond legalizer with both pin rules over M2 power straps.
source "helpers.tcl"
read_lef pin_rules.lef
read_def pin_rules_straps_place.def
detailed_placement -use_diamond_legalizer -precise_pg -track_align -pin_access
check_placement -verbose

set def_file [make_result_file pin_rules6.def]
write_def $def_file
diff_file pin_rules6.defok $def_file
