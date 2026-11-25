# Diamond legalizer with -track_align: every cell lands on a site that puts
# its columns on the M2 tracks. A cell keeps its mirror state where that is
# on the tracks (o4), and is flipped in place where only the other mirror
# state is (o0, o5), instead of being moved.
source "helpers.tcl"
read_lef pin_rules.lef
read_def pin_rules_place.def
detailed_placement -use_diamond_legalizer -track_align
check_placement -verbose

set def_file [make_result_file pin_rules2.def]
write_def $def_file
diff_file pin_rules2.defok $def_file
