# Same design, negotiation legalizer, track alignment from DPL_TRACK_ALIGN.
source "helpers.tcl"
set ::env(DPL_TRACK_ALIGN) 1
read_lef pin_rules.lef
read_def pin_rules_place.def
detailed_placement
check_placement -verbose

set def_file [make_result_file pin_rules3.def]
write_def $def_file
diff_file pin_rules3.defok $def_file
