# The same designs with the rules off: nothing is reported or moved for
# them (the default behaviour).
source "helpers.tcl"
read_lef pin_rules.lef
read_def pin_rules_place.def
detailed_placement
check_placement -verbose

set def_file [make_result_file pin_rules8.def]
write_def $def_file
diff_file pin_rules8.defok $def_file
