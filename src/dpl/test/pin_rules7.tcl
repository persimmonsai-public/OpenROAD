# Negotiation legalizer with the via column rule only, in its strict form
# (DPL_PIN_ACCESS=strict), over M2 power straps: the rule alone keeps
# PRSHORT2 on the sites where its pin has a via column.
source "helpers.tcl"
set ::env(DPL_PIN_ACCESS) strict
read_lef pin_rules.lef
read_def pin_rules_straps_place.def
detailed_placement -precise_pg
check_placement -verbose

set def_file [make_result_file pin_rules7.def]
write_def $def_file
diff_file pin_rules7.defok $def_file
