# Mirroring under -track_align. A three-site cell on an even site leaves the
# tracks when mirrored, so optimize_mirroring and improve_placement must
# keep it as it is; without the rule the cells are mirrored.
source "helpers.tcl"
read_lef pin_rules.lef
read_def pin_rules_mirror.def
check_placement -verbose -track_align
optimize_mirroring
improve_placement
check_placement -verbose

set def_file [make_result_file pin_rules4.def]
write_def $def_file
diff_file pin_rules4.defok $def_file
