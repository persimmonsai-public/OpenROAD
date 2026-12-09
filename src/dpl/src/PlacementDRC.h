#pragma once
#include <array>
#include <cstdint>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "dpl/Opendp.h"
#include "infrastructure/Coordinates.h"
#include "odb/geom.h"
#include "utl/Logger.h"

namespace odb {
class dbBlock;
class dbMaster;
class dbTech;
class dbOrientType;
}  // namespace odb

namespace dpl {
class Grid;
class Node;
class Padding;

struct EdgeSpacingEntry
{
  EdgeSpacingEntry(const int spc_in,
                   const bool is_exact_in,
                   const bool except_abutted_in)
      : spc(spc_in), is_exact(is_exact_in), except_abutted(except_abutted_in)
  {
  }
  bool operator<(const EdgeSpacingEntry& rhs) const { return spc < rhs.spc; }
  int spc;
  bool is_exact;
  bool except_abutted;
};

class PlacementDRC
{
 public:
  // Constructor
  PlacementDRC(utl::Logger* logger,
               Grid* grid,
               odb::dbTech* tech,
               Padding* padding,
               bool disallow_one_site_gap);
  ~PlacementDRC();
  void initFixedSupplyVias(odb::dbBlock* block);
  void clearFixedSupplyVias();
  bool checkEdgeSpacing(const Node* cell) const;
  // Check edge spacing for a cell at a given location and orientation
  bool checkEdgeSpacing(const Node* cell,
                        GridX x,
                        GridY y,
                        const odb::dbOrientType& orient) const;
  bool checkBlockedLayers(const Node* cell) const;
  bool checkBlockedLayers(const Node* cell,
                          GridX x,
                          GridY y,
                          const odb::dbOrientType& orient) const;
  bool checkFixedSupplyVias(const Node* cell) const;
  bool checkFixedSupplyVias(const Node* cell,
                            GridX x,
                            GridY y,
                            const odb::dbOrientType& orient) const;


  // Precise power-grid mode (opt-in, detailed_placement -precise_pg or
  // DPL_PRECISE_PG=1). The pixel mask stays as a conservative pre-filter;
  // when it reports a possible conflict, legality is decided from the
  // instance's pin and obstruction rectangles on each blocked layer against
  // the special-wire rectangles on that layer bloated by the layer's minimum
  // spacing. initPrecisePg() must be called after the grid is built.
  void initPrecisePg(odb::dbBlock* block);
  void clearPrecisePg();
  bool isPrecisePg() const { return precise_pg_; }

  // Pin rules (opt-in): track alignment (detailed_placement -track_align or
  // DPL_TRACK_ALIGN=1) and via column avoidance (-pin_access or
  // DPL_PIN_ACCESS=1). Both are tables per master, orientation and track
  // phase built by initPinRules(), which must be called after the grid is
  // built. Only movable standard cells are checked.
  void initPinRules(odb::dbBlock* block,
                    bool track_align,
                    bool pin_access,
                    bool pin_access_strict = false);
  void clearPinRules();
  bool hasPinRules() const { return pin_rules_ != nullptr; }
  // Set while a legalizer runs: with pin rules the legalizer then chooses
  // the mirror about the y axis of each cell (see placedOrient).
  void setAutoMirror(bool enable) { auto_mirror_ = enable; }
  odb::dbOrientType placedOrient(const Node* cell,
                                 GridX x,
                                 GridY y,
                                 const odb::dbOrientType& row_orient) const;
  bool checkTrackAlign(const Node* cell) const;
  bool checkTrackAlign(const Node* cell,
                       GridX x,
                       GridY y,
                       const odb::dbOrientType& orient) const;
  bool checkPinAccess(const Node* cell) const;
  bool checkPinAccess(const Node* cell,
                      GridX x,
                      GridY y,
                      const odb::dbOrientType& orient) const;
  // Marker-layer run rule (opt-in, detailed_placement / check_placement
  // -marker_rule {layer space min_width [covered|open]} or DPL_MARKER_RULE).
  // Along each row a cell covers the x extent of its master's obstruction
  // rectangles on the marker layer (a masterslice layer); empty sites count
  // as covered ("covered", for filler cells that carry the layer) or not
  // ("open"). A maximal uncovered run narrower than `space` with covered
  // runs on both sides, and a maximal covered run narrower than `min_width`
  // with uncovered runs on both sides, are violations. Runs that reach a row
  // end, a site-less stretch or a block are exempt. space and min_width are
  // in DBU. initMarkerRule() must be called after the grid is built.
  void initMarkerRule(odb::dbBlock* block,
                      const std::string& layer,
                      int space,
                      int min_width,
                      bool empty_covered);
  void clearMarkerRule();
  bool hasMarkerRule() const { return marker_rule_ != nullptr; }
  bool checkMarkerRule(const Node* cell) const;
  bool checkMarkerRule(const Node* cell,
                       GridX x,
                       GridY y,
                       const odb::dbOrientType& orient) const;
  // Violating runs of the whole placement: {narrow uncovered, narrow covered}.
  std::pair<int, int> countMarkerRuns() const;

  // Check shared padding spacing conflicts
  bool checkPadding(const Node* cell) const;
  bool checkPadding(const Node* cell, GridX x, GridY y) const;

  // Check one site gap
  bool checkOneSiteGap(const Node* cell) const;
  bool checkOneSiteGap(const Node* cell, GridX x, GridY y) const;

  // aggregate function to check against all DRC types
  bool checkDRC(const Node* cell) const;
  bool checkDRC(const Node* cell,
                GridX x,
                GridY y,
                const odb::dbOrientType& given_orient) const;

  // Count the number of DRC check categories that fail (0-7)
  int countDRCViolations(const Node* cell) const;
  int countDRCViolations(const Node* cell,
                         GridX x,
                         GridY y,
                         const odb::dbOrientType& given_orient,
                         bool include_fixed_supply_vias = true) const;

  int getEdgeTypeIdx(const std::string& edge_type) const;
  bool hasCellEdgeSpacingTable() const;
  int getMaxSpacing(int edge_type_idx) const;

 private:
  class FixedSupplyVias;
  class PinRules;
  class MarkerRule;

  // Member variables
  utl::Logger* logger_{nullptr};
  Grid* grid_{nullptr};        // Pointer to the grid for placement
  Padding* padding_{nullptr};  // Pointer to the padding
  std::unordered_map<std::string, int> edge_types_indices_;
  std::vector<std::vector<EdgeSpacingEntry>>
      edge_spacing_table_;  // LEF58_CELLEDGESPACINGTABLE between edge type
                            // pairs [from_idx][to_idx]
  bool disallow_one_site_gap_{false};
  std::unique_ptr<FixedSupplyVias> fixed_supply_vias_;
  std::unique_ptr<PinRules> pin_rules_;
  std::unique_ptr<MarkerRule> marker_rule_;
  std::string pin_rules_last_logged_;
  std::string marker_rule_last_logged_;
  bool auto_mirror_{false};

  // Precise power-grid mode state.
  static constexpr int kMaxPgLevel = 8;  // routing levels kept in a uint8_t
  struct PgLayer
  {
    std::string name;
    int spacing = 0;  // LEF minimum spacing (DBU)
    int max_dx = 0;   // widest bloated rect, for the x range query
    std::vector<odb::Rect> rects;  // bloated by spacing, sorted by xMin
  };
  struct MasterPgShapes
  {
    odb::Rect boundary;  // placement boundary in master coordinates
    uint8_t mask = 0;    // levels with shapes
    std::array<std::vector<odb::Rect>, kMaxPgLevel> rects;  // pins + OBS
  };
  bool precise_pg_{false};
  uint8_t pg_mask_{0};  // levels that carry blocking special wires
  int pg_margin_sites_{0};
  std::array<PgLayer, kMaxPgLevel> pg_layers_;
  std::unordered_map<const odb::dbMaster*, MasterPgShapes> pg_masters_;
  size_t pg_last_logged_count_{0};

  bool checkBlockedLayersPixels(const Node* cell,
                                GridX x,
                                GridY y,
                                const odb::dbOrientType& orient,
                                bool check_wire_mask) const;
  bool checkBlockedLayersPrecise(const Node* cell,
                                 GridX x,
                                 GridY y,
                                 const odb::dbOrientType& orient) const;
  void addMasterPgShapes(odb::dbMaster* master);

  // Helper functions
  DbuX gridToDbu(GridX grid_x, DbuX site_width) const;
  void makeCellEdgeSpacingTable(odb::dbTech* tech);
  bool hasPaddingConflict(const Node* cell, const Node* padding_cell) const;
};

}  // namespace dpl
