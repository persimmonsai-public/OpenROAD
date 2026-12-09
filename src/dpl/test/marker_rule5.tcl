# Without -marker_rule the diamond legalizer leaves narrow runs, which
# check_placement -marker_rule then reports.
source "helpers.tcl"
read_lef marker_rule.lef
read_def marker_rule_place.def
detailed_placement -use_diamond_legalizer
check_placement -verbose
catch { check_placement -marker_rule {MK 0.25 0.25} } msg
puts $msg
