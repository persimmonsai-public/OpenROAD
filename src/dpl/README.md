# Detailed Placement

The detailed placement module in OpenROAD (`dpl`) legalizes the result of
global placement: it moves instances to legal sites on rows while
minimizing displacement. It is also used to re-legalize the design after
incremental changes such as resizing and buffer insertion. It originated from OpenDP (Open-Source Detailed
Placement Engine) and now uses a negotiation-based legalizer (NBLG) by
default, with the original OpenDP diamond search available as a legacy
engine. It supports:

-   Mixed-cell-height (1x–4x) designs
-   Fence regions
-   Fragmented rows
-   Placement padding and filler insertion

## Placement Engines

DPL provides two options for legalization. Negotiation legalizer is the default and is slightly slower, but can handle dense designs. Diamond search is faster (linear runtime), although it is not able to handle dense designs. Diamond search is also used at the end of Negotiation for handling potential failed corner cases.

#### NegotiationLegalizer

The default two-pass legalizer based on the NBLG paper. Used on
the `detailed_placement` command. The legacy diamond search engine can be
selected with `-use_diamond_legalizer`.

#### Diamond Search

Former engine performs a BFS-style diamond search from each cell's
global placement position, expanding outward in Manhattan order until a
legal site is found.

# Commands

```{note}
- Parameters in square brackets `[-param param]` are optional.
- Parameters without square brackets `-param2 param2` are required.
```

### Detailed Placement

The `detailed_placement` command performs detailed placement of instances
to legal locations after global placement.

```tcl
detailed_placement
    [-max_displacement disp|{disp_x disp_y}]
    [-disallow_one_site_gaps]
    [-report_file_name filename]
    [-use_diamond_legalizer]
    [-pdn_aware]
    [-site_search_window sites]
    [-row_search_window rows]
    [-drc_penalty penalty]
    [-disable_window_extension]
    [-quiet]
    [-precise_pg]
    [-track_align]
    [-pin_access]
    [-marker_rule {layer space min_width [covered|open]}]
    [-extended_recovery]
    [-match_sites_by_geometry]
```

#### Options

| Switch Name | Description |
| ----- | ----- |
| `-max_displacement` | Max distance that an instance can be moved (in microns) when finding a site where it can be placed. Either set one value for both directions or set `{disp_x disp_y}` for individual directions. The default values are `{0, 0}`, and the allowed values within are integers `[0, MAX_INT]`. |
| `-disallow_one_site_gaps` | Option is deprecated. |
| `-report_file_name` | File name for saving the report to (e.g. `report.json`.) |
| `-incremental` | By default DPL initiates with all instances unplaced. With this flag DPL will check for already legalized instances and set them as placed. |
| `-report_file_name` | File name for saving the report to (e.g. `report.json`.) |
| `-use_diamond_legalizer` | Use the legacy diamond search engine instead of the default NegotiationLegalizer. |
| `-pdn_aware` | Check cell pins and obstructions against fixed vias on special power and ground nets. This check is disabled by default and works with both legalization engines. Supply pins must be connected to their special nets for same-net exemptions. The mode remains active for subsequent `optimize_mirroring` and `check_placement` commands until the next `detailed_placement` call. |
| `-site_search_window` | NegotiationLegalizer: base number of sites a cell may be moved left or right of its initial position, capped by `-max_displacement`. Default `20`, `0` allowed (no horizontal movement). |
| `-row_search_window` | NegotiationLegalizer: base number of rows a cell may be moved up or down from its initial position, capped by `-max_displacement`. Default `5`, `0` allowed (no row changes). |
| `-disable_window_extension` | NegotiationLegalizer: disables all search-window extensions, so the window is fixed to the base `-site_search_window`/`-row_search_window` size regardless of cell size or nearby walls. By default, the effective search window can instead grow past base sizing in two ways: (1) it's extended to at least the cell's own width/height, and (2) extended if cut short by a macro or core boundary. |
| `-drc_penalty` | NegotiationLegalizer: priority to DRC violations, ramped up each iteration to push DRC cleanup later in the run. Lower values tolerate DRC violations early on while overlaps are resolved. Default `5`, `0` allowed (disables the escalating per-candidate penalty, DRC-violating cells still accrue history cost separately). |
| `-quiet` | Less verbose, shows: number of instances moves, displacement, HPWL, and runtime at logs and json. Use it when dpl is called by other stages (e.g. after clock tree synthesis or antenna repair). |
| `-precise_pg` | Precise power-grid-aware blocked-layer check. By default a vertical special-net wire on the second or third routing layer blocks every site it covers for any instance that has pins on that layer or the one below. With this flag that pixel mask is only a pre-filter: legality is decided from the instance's pin and obstruction rectangles on the wire's layer (in the orientation it will be placed in) against the wire rectangles bloated by the layer's minimum `SPACING`. The setting stays on for later `detailed_placement`, `check_placement` and `improve_placement` calls in the session. Setting the environment variable `DPL_PRECISE_PG=1` has the same effect. |
| `-track_align` | Track alignment rule. The track layer is the lowest routing layer with vertical tracks. For each master the centres of its signal pin shapes on that layer and on the cut layer below it (pin columns) and of its obstructions on that layer narrower than the track pitch (strips) are collected; a site is legal for an instance only if, in the orientation it will be placed in, all of them lie on the layer's tracks (first track pattern of the block). A master whose strips cannot be on the tracks together with its pin columns at any site keeps its pin columns only, and a master that cannot be aligned at all is not checked; both are reported (`DPL-1312`). Only movable standard cells are checked. The legalizers normally give every cell its row's orientation; with a pin rule on, a cell of a master that has columns keeps its present mirror about the y axis where the rules pass with it and takes the other mirror state (if the master has `SYMMETRY Y`) where only that one passes, so a cell that a flip puts on the tracks is flipped in place instead of moved; moves made by `improve_placement` keep the mirror state. The rule applies to both legalizers, `improve_placement`, `optimize_mirroring` and `check_placement`, and stays on for later calls in the session. Setting the environment variable `DPL_TRACK_ALIGN=1` has the same effect. Off by default; results are then unchanged. |
| `-pin_access` | Via column rule. For each signal pin that has shapes on the routing layer below the track layer only, the via columns are the tracks where the lower pad of the plain via (the single-cut via between the two layers with the least pad metal) lies inside a pin shape and its upper pad keeps the track layer's minimum `SPACING` from the master's own shapes on the track layer. A site is legal for an instance only if every such pin keeps at least one column whose upper pad also keeps that spacing from every special-net shape on the track layer (power straps and the pads of their vias). Pins that have no column at any site the master can take are not checked, and a pin that has none at the site in question (too short for the pad at that track phase) is not judged there; `DPL_PIN_ACCESS=strict` makes such a site illegal as well. The columns are tabulated per master, orientation and track phase when the grid is built. Only the instance's own geometry is looked at: a neighbour that closes a pin's ends is not, use `set_placement_padding` or a cell edge spacing table for that. With straps on the track layer this normally goes together with `-precise_pg`. Applies to the same commands as `-track_align` and stays on for later calls in the session. Setting `DPL_PIN_ACCESS=1` has the same effect. Off by default; results are then unchanged. |
| `-marker_rule` | Marker-layer run rule, for libraries that mark one family of cells with a shape on a masterslice layer and constrain the stretches the marked and unmarked cells form along a row. Along each row an instance covers the x extent (in the orientation it is placed in) of its master's obstruction rectangles on `layer`; empty sites count as covered by default (fillers that carry the layer will fill them) or as uncovered with `open`. A maximal uncovered run narrower than `space` with covered material on both sides, and a maximal covered run narrower than `min_width` with uncovered cells on both sides, are violations; runs that reach a row end, a stretch without sites or a block are exempt. Fixed instances count but are not moved. `space` and `min_width` are in microns. A pairwise cell edge spacing table cannot express this (a narrow unmarked cell is legal next to one marked cell and illegal between two). The rule applies to both legalizers, `improve_placement`, `optimize_mirroring` and `check_placement` (which also logs the number of violating runs, `DPL-1321`), and stays on for later calls in the session; an empty list clears it. Setting the environment variable `DPL_MARKER_RULE="layer space min_width [covered\|open]"` has the same effect. Off by default; results are then unchanged. |
| `-extended_recovery` | NegotiationLegalizer: opt-in extra recovery for dense designs on technologies whose track pitch is not an integer multiple of the site width. Before negotiation, cells are shifted out of rows whose total cell width exceeds the row's site capacity; stalled cells are recovered with a cluster-aware rip-up, a widened diamond search and equal-footprint swaps; cells still illegal at the end are placed at the nearest overlap-free site, accepting DRC violations over physical overlaps; and a cell is accepted in a row only if every column of its footprint offers the cell's site. The setting stays on for later calls in the session. Setting the environment variable `DPL_EXTENDED_RECOVERY=1` has the same effect. Off by default; results are then unchanged. |
| `-match_sites_by_geometry` | If the exact site object is not found on a row, also match sites by name and then by width and height. Useful when several LEF files define the same site, or when variants of a site (for example power-gated ones) share its dimensions. The setting stays on for later calls in the session. Setting `DPL_MATCH_SITES_BY_GEOMETRY=1` has the same effect. Off by default. |

The PDN-aware check covers overlap, conservative width/parallel-run-length
routing spacing, and default cut spacing, with same-net pin exemptions.
It does not check end-of-line rules, conditional cut-spacing rules, or
geometry added during pin access.
The existing pin-blockage check also exempts same-net pin geometry,
with or without `-pdn_aware`.
Run `global_connect` after buffer insertion or resizing and before
`detailed_placement -pdn_aware` when global connection rules define the
supply bindings.

### Set Placement Padding

The `set_placement_padding` command sets left and right padding in multiples
of the row site width. Use the `set_placement_padding` command before
legalizing placement to leave room for routing. Use the `-global` flag
for padding that applies to all instances. Use `-instances`
for instance-specific padding.  The instances `insts` can be a list of instance
names, or an instance object returned by the SDC `get_cells` command. To
specify padding for all instances of a common master, use the `-filter`
"ref_name == <name>" option to `get_cells`.

```tcl
set_placement_padding
    -global|-masters masters|-instances insts
    [-right site_count]
    [-left site_count]
```

#### Options

```{warning}
Either one of these flags must be set: `-global | -masters | -instances`.
The order of preference is `global > masters > instances`
```

| Switch Name | Description |
| ----- | ----- |
| `-global` | Set padding globally using `left` and `right` values. |
| `-masters` |  Set padding only for these masters using `left` and `right` values. | 
| `-instances` | For `-instances`, you will set padding only for these insts using `left` and `right` values. |
| `-left` | Left padding (in site count). |
| `-right` | Right padding (in site count). |
| `instances` | Set padding for these list of instances. Not to be confused with the `-instances` switch above. |

### Filler Placement

The `filler_placement` command fills gaps between detail-placed instances
to connect the power and ground rails in the rows. `filler_masters` is a
list of master/macro names to use for filling the gaps. Wildcard matching
is supported, so `FILL*` will match, e.g., `FILLCELL_X1 FILLCELL_X16 FILLCELL_X2
FILLCELL_X32 FILLCELL_X4 FILLCELL_X8`.  To specify a different naming prefix
from `FILLER_` use `-prefix <new prefix>`.

```tcl
filler_placement
    [-prefix prefix]
    [-verbose]
    filler_masters
```

#### Options

| Switch Name | Description |
| ----- | ----- |
| `-prefix` | Prefix to name the filler cells. The default value is `FILLER_`. |
| `-verbose` | Print the filler cell usage. |
| `filler_masters` | Filler master cells. |

### Remove Fillers

This command removes all filler cells.

```tcl
remove_fillers
```

### Check Placement

The `check_placement` command checks the placement legality. It returns
`0` if the placement is legal.

With `-fixed`, only fixed instances (e.g., tapcells and endcaps) and macros
are checked, which validates the floorplan before the standard cells are
placed. With `-placeable`, only the movable cells are checked. Without either
option, both are checked.

```tcl
check_placement
    [-verbose]
    [-disallow_one_site_gaps]
    [-fixed]
    [-placeable]
    [-report_file_name filename]
    [-precise_pg]
    [-track_align]
    [-pin_access]
    [-marker_rule {layer space min_width [covered|open]}]
```

#### Options

| Switch Name | Description |
| ----- | ----- |
| `-verbose` | Enable verbose logging. |
| `-disallow_one_site_gaps` | Option is deprecated. |
| `-fixed` | Check fixed instances and macros. |
| `-placeable` | Check movable cells. |
| `-report_file_name` | File name for saving the report to (e.g. `report.json`.) |
| `-precise_pg` | Check blocked layers with the precise power-grid rule (see `detailed_placement -precise_pg`). |
| `-track_align` | Also check the track alignment rule (see `detailed_placement -track_align`); failures are reported as `Track alignment`. |
| `-pin_access` | Also check the via column rule (see `detailed_placement -pin_access`); failures are reported as `Pin access`. |
| `-marker_rule` | Also check the marker-layer run rule (see `detailed_placement -marker_rule`); instances inside or next to a violating run are reported as `Marker run rule`, and the number of violating runs is logged. |

### Optimize Mirroring

The `optimize_mirroring` command mirrors instances about the Y axis in
a weak attempt to reduce the total half-perimeter wirelength (HPWL).

```tcl
optimize_mirroring
```

### Improve Placement

The `improve_placement` command optimizes a given placed design.

```tcl
improve_placement
    [-random_seed seed]
    [-max_displacement disp|{disp_x disp_y}]
    [-disallow_one_site_gaps]
    [-track_align]
    [-pin_access]
    [-marker_rule {layer space min_width [covered|open]}]
```

`-track_align` and `-pin_access` switch on the pin rules of
`detailed_placement`, `-marker_rule` its marker-layer run rule: a move or a
flip that breaks one of them is rejected.

## Useful Developer Commands

If you are a developer, you might find these useful. More details can be found in the [source file](./src/Opendp.cpp) or the [swig file](./src/Opendp.i).

| Command Name | Description |
| ----- | ----- |
| `detailed_placement_debug` | Debug detailed placement. |
| `get_masters_arg` | Get masters from a design. |
| `get_inst_bbox` | Get bounding box of an instance. |
| `get_inst_grid_bbox` | Get grid bounding box of an instance. |
| `format_grid` | Format grid (takes in length `x` and site width `w` as inputs). |
| `get_row_site` | Get row site name. |

## Example scripts

Examples scripts demonstrating how to run `dpl` on a sample design of `aes` as follows:

```shell
./test/aes.tcl
```

## Regression tests

There are a set of regression tests in `./test`. Refer to this [section](../../README.md#regression-tests) for more information.

Simply run the following command:

```shell
bazelisk test //src/dpl/...
```

## Limitations

The following limitations apply when using the NegotiationLegalizer (default):

1. **Multithreading**: The negotiation pass is single-threaded.
   Extend with the inter-region parallelism from NBLG (Algorithm 2, dynamic
   region adjustment) using OpenMP or std::thread.

2. **Fence region R-tree**: Replace linear scan in `FenceRegion::nearestRect()`
   with a spatial index (Boost.Geometry rtree or OpenROAD's existing RTree)
   for large designs with many fence sub-rectangles.

3. **Row rail inference**: Currently uses row-index parity as a proxy for
   VDD/VSS. Replace with actual LEF pg_pin parsing once available in the
   build context.

## Authors

-   SangGi Do and Mingyu Woo (respective Ph. D. advisors: Seokhyeong Kang,
    Andrew B. Kahng).
-   Rewrite and port to OpenDB/OpenROAD by James Cherry, Parallax Software

## References

1. Do, S., Woo, M., & Kang, S. (2019, May). Fence-region-aware mixed-height standard cell legalization. In Proceedings of the 2019 on Great Lakes Symposium on VLSI (pp. 259-262). [(.pdf)](https://dl.acm.org/doi/10.1145/3299874.3318012)
2. J. Chen et al., "NBLG: A Robust Legalizer for Mixed-Cell-Height Modern Design," IEEE TCAD, vol. 41, no. 11, 2022.
3. L. McMurchie and C. Ebeling, "PathFinder: A negotiation-based performance-driven router for FPGAs," 1995.

## License

BSD 3-Clause License. See [LICENSE](../../LICENSE) file.
