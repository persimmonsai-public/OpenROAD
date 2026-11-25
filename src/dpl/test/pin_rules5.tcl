# check_placement -pin_access with M2 power straps: a cell fails when one of
# its M1-only pins has every via column under a strap (or has no column at
# that site at all). The straps need -precise_pg for the cells to be legal
# over them in the first place.
source "helpers.tcl"
read_lef pin_rules.lef
read_def pin_rules_straps.def
check_placement -verbose -precise_pg
catch { check_placement -verbose -pin_access } msg
puts $msg
catch { check_placement -verbose -track_align } msg
puts $msg
