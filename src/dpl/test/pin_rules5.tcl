# check_placement -pin_access with M2 power straps: a cell fails when one of
# its M1-only pins has every via column under a strap. The straps need
# -precise_pg for the cells to be legal over them in the first place.
# short_dead has no column at its site at all (pin too short for the pad at
# that track phase): only DPL_PIN_ACCESS=strict reports it.
source "helpers.tcl"
read_lef pin_rules.lef
read_def pin_rules_straps.def
check_placement -verbose -precise_pg
catch { check_placement -verbose -pin_access } msg
puts $msg
set ::env(DPL_PIN_ACCESS) strict
catch { check_placement -verbose } msg
puts $msg
