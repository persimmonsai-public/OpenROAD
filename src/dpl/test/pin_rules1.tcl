# check_placement -track_align: cells with an M2 pin column or a narrow M2
# obstruction strip off the M2 tracks fail. PRCONF2 cannot have both on the
# tracks and keeps its pin column.
source "helpers.tcl"
read_lef pin_rules.lef
read_def pin_rules_check.def
check_placement -verbose
catch { check_placement -verbose -track_align } msg
puts $msg
