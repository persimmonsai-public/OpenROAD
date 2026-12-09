#include "PlacementDRC.h"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "boost/functional/hash.hpp"
#include "boost/geometry/index/predicates.hpp"
#include "boost/geometry/index/rtree.hpp"
#include "dpl/Opendp.h"
#include "infrastructure/Grid.h"
#include "infrastructure/Objects.h"
#include "infrastructure/Padding.h"
#include "odb/db.h"
#include "odb/dbShape.h"
#include "odb/dbTransform.h"
#include "odb/dbTypes.h"
#include "odb/geom.h"
#include "odb/geom_boost.h"
#include "odb/isotropy.h"
#include "utl/Logger.h"

namespace dpl {

using utl::DPL;

namespace cell_edges {
odb::Rect transformEdgeRect(const odb::Rect& edge_rect,
                            const Node* cell,
                            const DbuX x,
                            const DbuY y,
                            const odb::dbOrientType& orient)
{
  odb::Rect bbox;
  cell->getDbInst()->getMaster()->getPlacementBoundary(bbox);
  odb::dbTransform transform(orient);
  transform.apply(bbox);
  odb::Point offset(x.v - bbox.xMin(), y.v - bbox.yMin());
  transform.setOffset(offset);
  odb::Rect result(edge_rect);
  transform.apply(result);
  return result;
}
odb::Rect getQueryRect(const odb::Rect& edge_box, const int spc)
{
  odb::Rect query_rect(edge_box);
  bool is_vertical_edge = edge_box.getDir() == odb::vertical;
  if (is_vertical_edge) {
    // vertical edge
    query_rect = query_rect.bloat(spc, odb::Orientation2D::Horizontal);
  } else {
    // horizontal edge
    query_rect = query_rect.bloat(spc, odb::Orientation2D::Vertical);
  }
  return query_rect;
}
};  // namespace cell_edges

class PlacementDRC::FixedSupplyVias
{
 public:
  FixedSupplyVias(utl::Logger* logger, Grid* grid, odb::dbBlock* block)
      : logger_(logger), grid_(grid)
  {
    for (odb::dbNet* net : block->getNets()) {
      if (!net->isSpecial() || !net->getSigType().isSupply()) {
        continue;
      }
      for (odb::dbSWire* swire : net->getSWires()) {
        for (odb::dbSBox* sbox : swire->getWires()) {
          if (sbox->isVia()) {
            std::vector<odb::dbShape> shapes;
            sbox->getViaBoxes(shapes);
            for (const odb::dbShape& shape : shapes) {
              addFixedShape(shape.getTechLayer(), shape.getBox(), net);
            }
          }
        }
      }
    }

    // Only fixed supply via layers can contribute placement conflicts.
    if (layers_.empty()) {
      return;
    }

    std::unordered_set<odb::dbMaster*> masters;
    for (odb::dbInst* inst : block->getInsts()) {
      odb::dbMaster* master = inst->getMaster();
      if (master != nullptr && master->isCoreAutoPlaceable()
          && !master->isBlock()) {
        masters.insert(master);
      }
    }
    for (odb::dbMaster* master : masters) {
      collectMasterShapes(master);
    }

    // Layers unused by instantiated masters cannot contribute conflicts.
    for (auto layer_it = layers_.begin(); layer_it != layers_.end();) {
      if (!master_dimensions_.contains(layer_it->first)) {
        layer_it = layers_.erase(layer_it);
      } else {
        ++layer_it;
      }
    }
    if (layers_.empty()) {
      return;
    }

    const bool has_right_angle_row
        = std::ranges::any_of(block->getRows(), [](odb::dbRow* row) {
            return row->getOrient().isRightAngleRotation();
          });
    // Legal row origins bound vertical conflicts without right-angle rotations.
    const LayerVerticalRanges cell_ranges
        = has_right_angle_row ? LayerVerticalRanges{}
                              : cellVerticalRanges(masters, block);
    size_t vertically_safe_shape_count = 0;
    int max_query_halo = 0;
    for (auto& [layer, data] : layers_) {
      const int max_spacing = maximumSpacing(layer, data);
      data.fixed_dimensions.clear();
      data.query_halo = std::max(0, max_spacing - 1);
      max_query_halo = std::max(max_query_halo, data.query_halo);
      if (!has_right_angle_row
          && !hasPotentialVerticalConflict(data, cell_ranges.at(layer))) {
        vertically_safe_shape_count += data.shapes.size();
      }
    }
    master_dimensions_.clear();
    if (vertically_safe_shape_count == fixedShapeCount()) {
      legal_sites_safe_ = true;
      debugPrint(logger_,
                 DPL,
                 "fixed_supply_via",
                 1,
                 "skipped fixed supply via checks at legal sites for {} "
                 "shapes that cannot violate spacing",
                 vertically_safe_shape_count);
      return;
    }

    buildIndexes();
    debugPrint(
        logger_,
        DPL,
        "fixed_supply_via",
        1,
        "indexed {} fixed supply via shapes on {} master-used layers from {} "
        "instantiated masters; maximum query halo={}",
        fixedShapeCount(),
        layers_.size(),
        masters.size(),
        max_query_halo);
  }

  bool check(const Node* cell,
             const GridX x,
             const GridY y,
             const odb::dbOrientType& orient)
  {
    const int site_count = grid_->getRowSiteCount().v;
    const int row_count = grid_->getRowCount().v;
    if (layers_.empty() || cell->getDbInst() == nullptr || x.v < 0
        || x.v >= site_count || y.v < 0 || y.v >= row_count) {
      return true;
    }
    odb::dbMaster* master = cell->getMaster()->getDbMaster();
    if (legal_sites_safe_) {
      const std::optional<odb::dbOrientType> site_orientation
          = grid_->getSiteOrientation(x, y, master->getSite());
      const int64_t origin_y = static_cast<int64_t>(grid_->getCore().yMin())
                               + grid_->gridYToDbu(y).v;
      if (site_orientation.has_value() && site_orientation.value() == orient
          && origin_y + master->getHeight() <= grid_->getCore().yMax()) {
        return true;
      }
      buildIndexes();
    }
    const int page = x.v / page_size_;
    const PhysicalPageKey page_key{master, orient.getValue(), y.v, page};
    auto page_it = physical_pages_.find(page_key);
    if (page_it == physical_pages_.end()) {
      page_it = physical_pages_
                    .emplace(page_key, generatePage(master, orient, y.v, page))
                    .first;
    }

    const PageRecipe& recipe = page_it->second;
    const uint64_t query_mask = uint64_t{1} << (x.v % page_size_);
    if (recipe.unconditional_mask & query_mask) {
      return false;
    }
    // Skip terminal scans when no terminal shape conflicts at this site.
    if ((recipe.conditional_mask & query_mask) == 0) {
      return true;
    }

    for (const RecipeEntry& entry : recipe.entries) {
      if ((entry.mask & query_mask) == 0) {
        continue;
      }
      odb::dbNet* pin_net = cell->getDbInst()->getITerm(entry.term)->getNet();
      if (pin_net != entry.net) {
        if (pin_net == nullptr && entry.term->getSigType().isSupply()
            && !warned_unconnected_supply_) {
          logger_->warn(DPL,
                        502,
                        "Unconnected supply pin {}/{} prevents same-net PDN "
                        "exemptions. Connect supply pins before PDN-aware "
                        "legalization.",
                        cell->getDbInst()->getName(),
                        entry.term->getName());
          warned_unconnected_supply_ = true;
        }
        return false;
      }
    }
    return true;
  }

  bool empty() const { return layers_.empty(); }

 private:
  struct Shape
  {
    odb::Rect rect;
    odb::dbNet* net;
  };

  struct MasterShape
  {
    odb::Rect rect;
    odb::dbTechLayer* layer;
    odb::dbMTerm* term;
  };

  struct RecipeEntry
  {
    odb::dbMTerm* term;
    odb::dbNet* net;
    uint64_t mask;
  };

  struct PageRecipe
  {
    uint64_t unconditional_mask{0};
    uint64_t conditional_mask{0};
    std::vector<RecipeEntry> entries;
  };

  struct VerticalRange
  {
    int y_min{std::numeric_limits<int>::max()};
    int y_max{std::numeric_limits<int>::min()};

    bool empty() const { return y_min > y_max; }

    void merge(const int low, const int high)
    {
      if (low > high) {
        return;
      }
      y_min = std::min(y_min, low);
      y_max = std::max(y_max, high);
    }
  };

  struct RecipeEntryKey
  {
    odb::dbMTerm* term;
    odb::dbNet* net;
  };

  struct RecipeEntryKeyLess
  {
    bool operator()(const RecipeEntryKey& lhs, const RecipeEntryKey& rhs) const
    {
      return std::pair(lhs.term->getId(), lhs.net->getId())
             < std::pair(rhs.term->getId(), rhs.net->getId());
    }
  };

  using DimensionClass = std::pair<int, int>;
  using IndexValue = std::pair<odb::Rect, size_t>;
  using ShapeIndex
      = boost::geometry::index::rtree<IndexValue,
                                      boost::geometry::index::quadratic<16>>;

  struct LayerData
  {
    std::vector<Shape> shapes;
    std::set<DimensionClass> fixed_dimensions;
    std::unique_ptr<ShapeIndex> index;
    int query_halo{0};
  };

  using GeometryKey = std::pair<odb::dbMaster*, int>;
  using PhysicalPageKey = std::tuple<odb::dbMaster*, int, int, int>;
  using LayerVerticalRanges
      = std::unordered_map<odb::dbTechLayer*, std::vector<VerticalRange>>;
  using RowOrientations = std::vector<std::vector<odb::dbOrientType>>;
  static constexpr int page_size_ = 64;

  size_t fixedShapeCount() const
  {
    size_t count = 0;
    for (const auto& [layer, data] : layers_) {
      count += data.shapes.size();
    }
    return count;
  }

  void buildIndexes()
  {
    for (auto& [layer, data] : layers_) {
      if (data.index != nullptr) {
        continue;
      }
      std::vector<IndexValue> values;
      values.reserve(data.shapes.size());
      for (size_t i = 0; i < data.shapes.size(); ++i) {
        values.emplace_back(data.shapes[i].rect, i);
      }
      data.index = std::make_unique<ShapeIndex>(values.begin(), values.end());
    }
  }

  static bool isUsedShapeLayer(odb::dbTechLayer* layer)
  {
    return layer != nullptr
           && (layer->getType() == odb::dbTechLayerType::ROUTING
               || layer->getType() == odb::dbTechLayerType::CUT);
  }

  static int clipToInt(const int64_t value)
  {
    return static_cast<int>(
        std::clamp<int64_t>(value,
                            std::numeric_limits<int>::min(),
                            std::numeric_limits<int>::max()));
  }

  static odb::Rect bloatClipped(const odb::Rect& rect, const int amount)
  {
    return {clipToInt(static_cast<int64_t>(rect.xMin()) - amount),
            clipToInt(static_cast<int64_t>(rect.yMin()) - amount),
            clipToInt(static_cast<int64_t>(rect.xMax()) + amount),
            clipToInt(static_cast<int64_t>(rect.yMax()) + amount)};
  }

  static int64_t floorSqrt(const int64_t value)
  {
    if (value <= 0) {
      return 0;
    }
    int64_t low = 0;
    int64_t high = std::min<int64_t>(value, std::numeric_limits<int>::max());
    while (low <= high) {
      const int64_t mid = low + (high - low) / 2;
      if (mid * mid <= value) {
        low = mid + 1;
      } else {
        high = mid - 1;
      }
    }
    return high;
  }

  static int64_t verticalDistance(const odb::Rect& fixed,
                                  const odb::Rect& cell,
                                  const int64_t origin_y)
  {
    const int64_t cell_y_min = origin_y + cell.yMin();
    const int64_t cell_y_max = origin_y + cell.yMax();
    if (cell_y_max < fixed.yMin()) {
      return static_cast<int64_t>(fixed.yMin()) - cell_y_max;
    }
    if (cell_y_min > fixed.yMax()) {
      return cell_y_min - static_cast<int64_t>(fixed.yMax());
    }
    return 0;
  }

  static int64_t horizontalKeepout(const int space, const int64_t vertical_gap)
  {
    if (space <= 0 || vertical_gap >= space) {
      return -1;
    }
    const int64_t space_squared = static_cast<int64_t>(space) * space;
    const int64_t gap_squared = vertical_gap * vertical_gap;
    // Subtract one to preserve strict integer spacing at the square-root bound.
    return floorSqrt(space_squared - gap_squared - 1);
  }

  static uint64_t bitRange(const int first, const int last)
  {
    return (~uint64_t{0} << first) & (~uint64_t{0} >> (page_size_ - 1 - last));
  }

  void collectMasterShapes(odb::dbMaster* master)
  {
    std::vector<MasterShape> shapes;
    auto add_rect = [&](odb::dbTechLayer* layer,
                        const odb::Rect& rect,
                        odb::dbMTerm* term) {
      if (!isUsedShapeLayer(layer) || !layers_.contains(layer)) {
        return;
      }
      master_dimensions_[layer].insert({rect.dx(), rect.dy()});
      shapes.push_back({rect, layer, term});
    };
    auto add_box = [&](odb::dbBox* box, odb::dbMTerm* term) {
      if (!box->isVia()) {
        add_rect(box->getTechLayer(), box->getBox(), term);
        return;
      }
      std::vector<odb::dbShape> via_shapes;
      box->getViaBoxes(via_shapes);
      for (const odb::dbShape& shape : via_shapes) {
        add_rect(shape.getTechLayer(), shape.getBox(), term);
      }
    };
    for (odb::dbBox* obs : master->getObstructions()) {
      add_box(obs, nullptr);
    }
    for (odb::dbMTerm* term : master->getMTerms()) {
      for (odb::dbMPin* pin : term->getMPins()) {
        for (odb::dbBox* box : pin->getGeometry()) {
          add_box(box, term);
        }
      }
    }
    if (!shapes.empty()) {
      source_master_shapes_.emplace(master, std::move(shapes));
    }
  }

  void addFixedShape(odb::dbTechLayer* layer,
                     const odb::Rect& rect,
                     odb::dbNet* net)
  {
    if (!isUsedShapeLayer(layer)) {
      return;
    }
    LayerData& data = layers_[layer];
    data.shapes.push_back({rect, net});
    data.fixed_dimensions.insert({rect.dx(), rect.dy()});
  }

  int maximumSpacing(odb::dbTechLayer* layer, const LayerData& data) const
  {
    int max_spacing = 0;
    const auto dimensions_it = master_dimensions_.find(layer);
    if (dimensions_it == master_dimensions_.end()) {
      return max_spacing;
    }
    for (const DimensionClass& fixed : data.fixed_dimensions) {
      const odb::Rect fixed_rect(0, 0, fixed.first, fixed.second);
      for (const DimensionClass& cell : dimensions_it->second) {
        const odb::Rect cell_rect(0, 0, cell.first, cell.second);
        max_spacing
            = std::max(max_spacing, spacing(layer, fixed_rect, cell_rect));
      }
    }
    return max_spacing;
  }

  RowOrientations rowOrientations(odb::dbBlock* block,
                                  odb::dbSite* master_site) const
  {
    const odb::Rect core = grid_->getCore();
    RowOrientations orientations(grid_->getRowCount().v);
    auto add_orientation = [](std::vector<odb::dbOrientType>& row_orientations,
                              const odb::dbOrientType orient) {
      if (std::ranges::none_of(row_orientations, [&](const auto& existing) {
            return existing == orient;
          })) {
        row_orientations.push_back(orient);
      }
    };
    bool matching_row_found = false;
    for (odb::dbRow* row : block->getRows()) {
      if (row->getSite() != master_site) {
        continue;
      }
      matching_row_found = true;
      const int grid_row = std::clamp(
          grid_->gridSnapDownY(DbuY{row->getOrigin().y() - core.yMin()}).v,
          0,
          grid_->getRowCount().v - 1);
      const odb::dbOrientType orient = row->getOrient();
      if (orient == odb::dbOrientType::R0 || orient == odb::dbOrientType::MY) {
        add_orientation(orientations[grid_row], odb::dbOrientType::R0);
      } else if (orient == odb::dbOrientType::MX
                 || orient == odb::dbOrientType::R180) {
        add_orientation(orientations[grid_row], odb::dbOrientType::MX);
      } else {
        add_orientation(orientations[grid_row], odb::dbOrientType::R0);
        add_orientation(orientations[grid_row], odb::dbOrientType::MX);
      }
    }
    if (!matching_row_found || master_site == nullptr
        || master_site->hasRowPattern()) {
      for (std::vector<odb::dbOrientType>& row_orientations : orientations) {
        add_orientation(row_orientations, odb::dbOrientType::R0);
        add_orientation(row_orientations, odb::dbOrientType::MX);
      }
    }
    return orientations;
  }

  LayerVerticalRanges cellVerticalRanges(
      const std::unordered_set<odb::dbMaster*>& masters,
      odb::dbBlock* block)
  {
    const int row_count = grid_->getRowCount().v;
    LayerVerticalRanges ranges;
    for (const auto& [layer, data] : layers_) {
      ranges.emplace(layer, std::vector<VerticalRange>(row_count));
    }

    const odb::Rect core = grid_->getCore();
    std::unordered_map<odb::dbSite*, RowOrientations> site_orientations;
    for (odb::dbMaster* master : masters) {
      auto [orientations_it, inserted]
          = site_orientations.try_emplace(master->getSite());
      if (inserted) {
        orientations_it->second = rowOrientations(block, master->getSite());
      }
      const RowOrientations& row_orientations = orientations_it->second;
      for (int start_row = 0; start_row < row_count; ++start_row) {
        for (const odb::dbOrientType& orient : row_orientations[start_row]) {
          const std::vector<MasterShape>& shapes = masterShapes(master, orient);
          const int origin_y
              = core.yMin() + grid_->gridYToDbu(GridY{start_row}).v;
          if (static_cast<int64_t>(origin_y) + master->getHeight()
              > core.yMax()) {
            continue;
          }
          for (const MasterShape& shape : shapes) {
            const int shape_y_min
                = clipToInt(static_cast<int64_t>(origin_y) + shape.rect.yMin());
            const int shape_y_max
                = clipToInt(static_cast<int64_t>(origin_y) + shape.rect.yMax());
            const int first_row = std::clamp(
                grid_->gridSnapDownY(DbuY{shape_y_min - core.yMin()}).v,
                0,
                row_count - 1);
            const int last_row
                = std::clamp(grid_->gridEndY(DbuY{shape_y_max - core.yMin()}).v,
                             0,
                             row_count - 1);
            std::vector<VerticalRange>& layer_ranges = ranges.at(shape.layer);
            for (int row = first_row; row <= last_row; ++row) {
              const int row_y_min
                  = core.yMin() + grid_->gridYToDbu(GridY{row}).v;
              const int row_y_max
                  = core.yMin() + grid_->gridYToDbu(GridY{row + 1}).v;
              const int clipped_y_min
                  = row == 0 ? shape_y_min : std::max(shape_y_min, row_y_min);
              const int clipped_y_max = row == row_count - 1
                                            ? shape_y_max
                                            : std::min(shape_y_max, row_y_max);
              layer_ranges[row].merge(clipped_y_min, clipped_y_max);
            }
          }
        }
      }
    }
    return ranges;
  }

  bool hasPotentialVerticalConflict(
      const LayerData& data,
      const std::vector<VerticalRange>& cell_ranges) const
  {
    const odb::Rect core = grid_->getCore();
    const int row_count = grid_->getRowCount().v;
    for (const Shape& fixed : data.shapes) {
      const int y_min = clipToInt(static_cast<int64_t>(fixed.rect.yMin())
                                  - data.query_halo - core.yMin());
      const int y_max = clipToInt(static_cast<int64_t>(fixed.rect.yMax())
                                  + data.query_halo - core.yMin());
      const int first_row
          = std::clamp(grid_->gridSnapDownY(DbuY{y_min}).v, 0, row_count - 1);
      const int last_row
          = std::clamp(grid_->gridEndY(DbuY{y_max}).v, 0, row_count - 1);
      for (int row = first_row; row <= last_row; ++row) {
        const VerticalRange& cell = cell_ranges[row];
        if (cell.empty()) {
          continue;
        }
        if (static_cast<int64_t>(fixed.rect.yMax()) + data.query_halo
                >= cell.y_min
            && static_cast<int64_t>(cell.y_max) + data.query_halo
                   >= fixed.rect.yMin()) {
          return true;
        }
      }
    }
    return false;
  }

  odb::Rect pageQueryRect(const MasterShape& cell_shape,
                          const int first_site,
                          const int last_site,
                          const int row,
                          const int halo) const
  {
    const odb::Rect core = grid_->getCore();
    const int site_width = grid_->getSiteWidth().v;
    const int first_x
        = clipToInt(static_cast<int64_t>(core.xMin())
                    + static_cast<int64_t>(first_site) * site_width);
    const int last_x
        = clipToInt(static_cast<int64_t>(core.xMin())
                    + static_cast<int64_t>(last_site) * site_width);
    const int origin_y = clipToInt(static_cast<int64_t>(core.yMin())
                                   + grid_->gridYToDbu(GridY{row}).v);
    const odb::Rect swept(
        clipToInt(static_cast<int64_t>(first_x) + cell_shape.rect.xMin()),
        clipToInt(static_cast<int64_t>(origin_y) + cell_shape.rect.yMin()),
        clipToInt(static_cast<int64_t>(last_x) + cell_shape.rect.xMax()),
        clipToInt(static_cast<int64_t>(origin_y) + cell_shape.rect.yMax()));
    return bloatClipped(swept, halo);
  }

  bool addConflict(const MasterShape& cell_shape,
                   const Shape& fixed,
                   const int row,
                   const int first_site,
                   const int last_site,
                   uint64_t& mask) const
  {
    const odb::Rect core = grid_->getCore();
    const int site_width = grid_->getSiteWidth().v;
    const int space = spacing(cell_shape.layer, fixed.rect, cell_shape.rect);
    if (cell_shape.layer->getType() == odb::dbTechLayerType::CUT) {
      const int row_count = grid_->getRowCount().v;
      const odb::Rect keepout
          = bloatClipped(fixed.rect, std::max(0, space - 1));
      const int origin_y_min
          = clipToInt(static_cast<int64_t>(keepout.yMin())
                      - cell_shape.rect.yMax() - core.yMin());
      const int origin_y_max
          = clipToInt(static_cast<int64_t>(keepout.yMax())
                      - cell_shape.rect.yMin() - core.yMin());
      const int first_origin = grid_->gridYToDbu(GridY{0}).v;
      const int last_origin = grid_->gridYToDbu(GridY{row_count - 1}).v;
      if (origin_y_max < first_origin || origin_y_min > last_origin) {
        return false;
      }
      const int row_begin
          = std::clamp(grid_->gridEndY(DbuY{origin_y_min}).v, 0, row_count - 1);
      const int row_end = std::clamp(
          grid_->gridSnapDownY(DbuY{origin_y_max}).v, 0, row_count - 1);
      if (row < row_begin || row > row_end) {
        return false;
      }
    }

    const int64_t origin_y
        = static_cast<int64_t>(core.yMin()) + grid_->gridYToDbu(GridY{row}).v;
    int low;
    int high;
    if (space == 0) {
      // Zero spacing permits boundary contact, but not positive-area overlap.
      if (origin_y + cell_shape.rect.yMax() <= fixed.rect.yMin()
          || origin_y + cell_shape.rect.yMin() >= fixed.rect.yMax()) {
        return false;
      }
      low = clipToInt(static_cast<int64_t>(fixed.rect.xMin())
                      - cell_shape.rect.xMax() + 1);
      high = clipToInt(static_cast<int64_t>(fixed.rect.xMax())
                       - cell_shape.rect.xMin() - 1);
    } else {
      // Routing and cut spacing use strict Euclidean distance in integer DBU.
      const int64_t vertical_gap
          = verticalDistance(fixed.rect, cell_shape.rect, origin_y);
      const int64_t x_keepout = horizontalKeepout(space, vertical_gap);
      if (x_keepout < 0) {
        return false;
      }
      low = clipToInt(static_cast<int64_t>(fixed.rect.xMin()) - x_keepout
                      - cell_shape.rect.xMax());
      high = clipToInt(static_cast<int64_t>(fixed.rect.xMax()) + x_keepout
                       - cell_shape.rect.xMin());
    }
    if (high < core.xMin()) {
      return false;
    }
    const int begin = divCeil(
        clipToInt(static_cast<int64_t>(low) - core.xMin()), site_width);
    const int end = divFloor(
        clipToInt(static_cast<int64_t>(high) - core.xMin()), site_width);
    const int clipped_begin = std::max(begin, first_site);
    const int clipped_end = std::min(end, last_site);
    if (clipped_begin > clipped_end) {
      return false;
    }
    mask |= bitRange(clipped_begin - first_site, clipped_end - first_site);
    return true;
  }

  PageRecipe generatePage(odb::dbMaster* master,
                          const odb::dbOrientType& orient,
                          const int row,
                          const int page)
  {
    const int site_count = grid_->getRowSiteCount().v;
    const int first_site = page * page_size_;
    const int last_site = static_cast<int>(
        std::min<int64_t>(static_cast<int64_t>(first_site) + page_size_ - 1,
                          static_cast<int64_t>(site_count) - 1));
    std::map<RecipeEntryKey, uint64_t, RecipeEntryKeyLess> entries;
    PageRecipe recipe;
    for (const MasterShape& cell_shape : masterShapes(master, orient)) {
      const auto layer_it = layers_.find(cell_shape.layer);
      if (layer_it == layers_.end()) {
        continue;
      }
      const LayerData& data = layer_it->second;
      const odb::Rect query = pageQueryRect(
          cell_shape, first_site, last_site, row, data.query_halo);
      for (auto it
           = data.index->qbegin(boost::geometry::index::intersects(query));
           it != data.index->qend();
           ++it) {
        const Shape& fixed = data.shapes[it->second];
        uint64_t fixed_mask = 0;
        if (!addConflict(
                cell_shape, fixed, row, first_site, last_site, fixed_mask)) {
          continue;
        }
        if (cell_shape.term == nullptr) {
          recipe.unconditional_mask |= fixed_mask;
        } else {
          entries[{cell_shape.term, fixed.net}] |= fixed_mask;
        }
      }
    }

    recipe.entries.reserve(entries.size());
    for (const auto& [key, mask] : entries) {
      recipe.entries.push_back({key.term, key.net, mask});
      recipe.conditional_mask |= mask;
    }

    return recipe;
  }

  static int spacing(odb::dbTechLayer* layer,
                     const odb::Rect& fixed,
                     const odb::Rect& cell)
  {
    // Scalar rules cover width/PRL routing spacing and default cut spacing.
    if (layer->getType() == odb::dbTechLayerType::CUT) {
      return layer->getSpacing();
    }
    const int fixed_width = std::min(fixed.dx(), fixed.dy());
    const int cell_width = std::min(cell.dx(), cell.dy());
    const int length = std::max({fixed.dx(), fixed.dy(), cell.dx(), cell.dy()});
    return std::max({layer->getSpacing(fixed_width, length),
                     layer->getSpacing(cell_width, length),
                     layer->findTwSpacing(fixed_width, cell_width, length)});
  }

  const std::vector<MasterShape>& masterShapes(odb::dbMaster* master,
                                               const odb::dbOrientType& orient)
  {
    const GeometryKey key{master, orient.getValue()};
    auto [it, inserted] = master_shapes_.try_emplace(key);
    if (!inserted) {
      return it->second;
    }
    std::vector<MasterShape>& shapes = it->second;
    odb::Rect boundary;
    master->getPlacementBoundary(boundary);
    odb::dbTransform transform(orient);
    transform.apply(boundary);
    transform.setOffset({-boundary.xMin(), -boundary.yMin()});
    const auto source_it = source_master_shapes_.find(master);
    if (source_it == source_master_shapes_.end()) {
      return it->second;
    }
    for (const MasterShape& source : source_it->second) {
      if (layers_.contains(source.layer)) {
        odb::Rect rect(source.rect);
        transform.apply(rect);
        shapes.push_back({rect, source.layer, source.term});
      }
    }
    return it->second;
  }

  utl::Logger* logger_;
  Grid* grid_;
  std::unordered_map<odb::dbTechLayer*, std::set<DimensionClass>>
      master_dimensions_;
  std::unordered_map<odb::dbMaster*, std::vector<MasterShape>>
      source_master_shapes_;
  std::unordered_map<odb::dbTechLayer*, LayerData> layers_;
  std::map<GeometryKey, std::vector<MasterShape>> master_shapes_;
  // Lazy caches rely on placement DRC's single-threaded check() contract.
  bool legal_sites_safe_{false};
  bool warned_unconnected_supply_{false};
  std::unordered_map<PhysicalPageKey, PageRecipe, boost::hash<PhysicalPageKey>>
      physical_pages_;
};

////////////////////////////////////////////////////////////////
// Pin rules: track alignment and via column avoidance

namespace {
odb::dbOrientType candidateOrient(const odb::dbOrientType& given,
                                  const std::optional<odb::dbOrientType>& row);

// Orientations a standard cell can take in a row without a right-angle
// rotation, as table indices.
constexpr int kPinRuleOrients = 4;
constexpr std::array<odb::dbOrientType::Value, kPinRuleOrients> kPinRuleOrient
    = {odb::dbOrientType::R0,
       odb::dbOrientType::MX,
       odb::dbOrientType::MY,
       odb::dbOrientType::R180};

int pinRuleOrientIndex(const odb::dbOrientType& orient)
{
  switch (orient.getValue()) {
    case odb::dbOrientType::R0:
      return 0;
    case odb::dbOrientType::MX:
      return 1;
    case odb::dbOrientType::MY:
      return 2;
    case odb::dbOrientType::R180:
      return 3;
    default:
      return -1;
  }
}

// Mirrored about the y axis: the cell's left and right are exchanged.
bool pinRuleMirrored(const int orient_index)
{
  return orient_index >= 2;
}

int positiveMod(const int64_t value, const int64_t modulus)
{
  const int64_t r = value % modulus;
  return static_cast<int>(r < 0 ? r + modulus : r);
}

bool strictOverlap(const odb::Rect& a, const odb::Rect& b)
{
  return a.xMin() < b.xMax() && a.xMax() > b.xMin() && a.yMin() < b.yMax()
         && a.yMax() > b.yMin();
}
}  // namespace

class PlacementDRC::PinRules
{
 public:
  PinRules(Grid* grid,
           odb::dbBlock* block,
           bool track_align,
           bool pin_access,
           bool pin_access_strict);
  bool hasTrackAlign() const { return track_align_; }
  bool hasPinAccess() const { return pin_access_; }
  const std::string& summary() const { return summary_; }
  const std::vector<std::string>& warnings() const { return warnings_; }
  bool checkTrackAlign(const Node* cell,
                       GridX x,
                       GridY y,
                       const odb::dbOrientType& orient) const;
  bool checkPinAccess(const Node* cell,
                      GridX x,
                      GridY y,
                      const odb::dbOrientType& orient) const;
  // The orientation a legalizer gives the cell at this site: the row's
  // orientation in the instance's present mirror state if the rules pass
  // with it, else in the other mirror state if they pass with that.
  odb::dbOrientType resolveOrient(const Node* cell,
                                  GridX x,
                                  GridY y,
                                  const odb::dbOrientType& row_orient) const;
  bool isConstrained(const Node* cell) const;

 private:
  using StrapTree
      = boost::geometry::index::rtree<odb::Rect,
                                      boost::geometry::index::quadratic<16>>;
  // Via columns of one master in one orientation at one track phase.
  struct AccessEntry
  {
    // A checked pin has no column at this orientation and phase.
    bool dead = false;
    // Bounding box of all pads, relative to the placed lower left corner.
    odb::Rect bbox;
    // Per checked pin: the upper-layer pad of each column, relative to the
    // placed lower left corner.
    std::vector<std::vector<odb::Rect>> pins;
  };
  struct MasterRules
  {
    odb::Rect boundary;
    // Track alignment, per mirror state: doubled x offsets from the placed
    // left edge that must lie on a track (one per residue class).
    std::array<std::vector<int>, 2> columns2;
    // Via columns, [orientation][phase].
    std::array<std::vector<AccessEntry>, kPinRuleOrients> access;
    bool has_access = false;
    bool constrained = false;
  };
  struct Placed
  {
    const MasterRules* rules = nullptr;
    int orient_index = -1;
    int left = 0;    // DBU, block coordinates
    int bottom = 0;  // DBU, block coordinates
  };

  bool findLayers(odb::dbBlock* block);
  bool findVia(odb::dbTech* tech);
  void collectStraps(odb::dbBlock* block);
  void addMaster(odb::dbMaster* master);
  void addTrackColumns(odb::dbMaster* master, MasterRules& rules);
  void addAccessColumns(odb::dbMaster* master, MasterRules& rules);
  bool columnsOnTrack(const std::vector<int>& columns2, int left) const;
  bool locate(const Node* cell,
              GridX x,
              GridY y,
              const odb::dbOrientType& orient,
              Placed& placed) const;
  bool trackOk(const Placed& placed) const;
  bool accessOk(const Placed& placed) const;

  Grid* grid_;
  bool track_align_;
  bool pin_access_;
  // Also reject a site where a checked pin has no via column at all.
  bool pin_access_strict_;
  odb::dbTechLayer* track_layer_ = nullptr;  // lowest vertical routing layer
  odb::dbTechLayer* lower_layer_ = nullptr;  // routing layer below it
  odb::dbTechLayer* cut_layer_ = nullptr;    // cut layer between the two
  int track_origin_ = 0;
  int track_step_ = 0;
  int site_width_ = 0;
  int core_x_ = 0;
  int core_y_ = 0;
  std::vector<int> phases_;  // (site x - track origin) mod step, per phase
  // Plain via between the two layers, relative to its origin.
  odb::Rect lower_pad_;
  odb::Rect upper_pad_;
  std::string via_name_;
  int spacing_ = 0;
  StrapTree straps_;  // bloated by the track layer's minimum spacing
  size_t strap_count_ = 0;
  std::unordered_map<const odb::dbMaster*, MasterRules> masters_;
  // Counters for the summary.
  int align_masters_ = 0;
  int strip_masters_ = 0;
  int strip_conflict_masters_ = 0;
  int pin_conflict_masters_ = 0;
  int access_masters_ = 0;
  int access_pins_ = 0;
  int access_exempt_pins_ = 0;
  std::string summary_;
  std::vector<std::string> warnings_;
};

PlacementDRC::PinRules::PinRules(Grid* grid,
                                 odb::dbBlock* block,
                                 const bool track_align,
                                 const bool pin_access,
                                 const bool pin_access_strict)
    : grid_(grid),
      track_align_(track_align),
      pin_access_(pin_access),
      pin_access_strict_(pin_access_strict)
{
  const odb::Rect core = grid_->getCore();
  core_x_ = core.xMin();
  core_y_ = core.yMin();
  site_width_ = grid_->getSiteWidth().v;
  if (!findLayers(block)) {
    track_align_ = false;
    pin_access_ = false;
    summary_ = " off";
    return;
  }
  if (pin_access_ && !findVia(block->getTech())) {
    pin_access_ = false;
  }
  if (pin_access_) {
    collectStraps(block);
  }
  // Masters in name order, so that the messages do not depend on pointers.
  std::vector<odb::dbMaster*> masters;
  std::unordered_set<odb::dbMaster*> seen;
  for (odb::dbInst* inst : block->getInsts()) {
    odb::dbMaster* master = inst->getMaster();
    if (master != nullptr && master->isCoreAutoPlaceable()
        && !master->isBlock() && seen.insert(master).second) {
      masters.push_back(master);
    }
  }
  std::ranges::sort(masters, [](odb::dbMaster* a, odb::dbMaster* b) {
    return a->getName() < b->getName();
  });
  for (odb::dbMaster* master : masters) {
    addMaster(master);
  }
  if (track_align_) {
    summary_ += fmt::format(
        " Track alignment on {}: {} masters with columns ({} with narrow "
        "obstruction strips), {} keep their pin columns only, {} not "
        "alignable.",
        track_layer_->getName(),
        align_masters_,
        strip_masters_,
        strip_conflict_masters_,
        pin_conflict_masters_);
  }
  if (pin_access_) {
    summary_ += fmt::format(
        " Pin access{} through {}: {} masters, {} pins checked, {} pins "
        "without a column at any site not checked, {} special-wire shapes "
        "on {} (spacing {}).",
        pin_access_strict_ ? " (strict)" : "",
        via_name_,
        access_masters_,
        access_pins_,
        access_exempt_pins_,
        strap_count_,
        track_layer_->getName(),
        spacing_);
  }
  if (summary_.empty()) {
    summary_ = " off";
  }
}

// The track layer is the lowest routing layer with vertical tracks; the pins
// it reaches are on the routing layer below it.
bool PlacementDRC::PinRules::findLayers(odb::dbBlock* block)
{
  odb::dbTech* tech = block->getTech();
  odb::dbTechLayer* prev_routing = nullptr;
  odb::dbTechLayer* prev_cut = nullptr;
  for (odb::dbTechLayer* layer : tech->getLayers()) {
    const auto type = layer->getType().getValue();
    if (type == odb::dbTechLayerType::Value::CUT) {
      prev_cut = layer;
      continue;
    }
    if (type != odb::dbTechLayerType::Value::ROUTING) {
      continue;
    }
    if (layer->getDirection() == odb::dbTechLayerDir::VERTICAL) {
      track_layer_ = layer;
      lower_layer_ = prev_routing;
      cut_layer_ = prev_routing != nullptr ? prev_cut : nullptr;
      break;
    }
    prev_routing = layer;
    prev_cut = nullptr;
  }
  if (track_layer_ == nullptr) {
    warnings_.emplace_back("no vertical routing layer");
    return false;
  }
  odb::dbTrackGrid* track_grid = block->findTrackGrid(track_layer_);
  if (track_grid == nullptr || track_grid->getNumGridPatternsX() == 0) {
    warnings_.push_back(
        fmt::format("layer {} has no vertical tracks",
                    track_layer_->getName()));
    return false;
  }
  int count = 0;
  track_grid->getGridPatternX(0, track_origin_, count, track_step_);
  if (track_step_ <= 0 || site_width_ <= 0) {
    warnings_.push_back(
        fmt::format("layer {} has no track pitch", track_layer_->getName()));
    return false;
  }
  if (track_grid->getNumGridPatternsX() > 1) {
    warnings_.push_back(fmt::format(
        "layer {} has {} vertical track patterns, only the first is used",
        track_layer_->getName(),
        track_grid->getNumGridPatternsX()));
  }
  // Track phases of the site grid.
  for (int k = 0; k < track_step_; k++) {
    const int phase = positiveMod(
        static_cast<int64_t>(core_x_) - track_origin_
            + static_cast<int64_t>(k) * site_width_,
        track_step_);
    if (std::ranges::find(phases_, phase) != phases_.end()) {
      break;
    }
    phases_.push_back(phase);
  }
  spacing_ = std::max(0, track_layer_->getSpacing());
  return true;
}

// The plain via: the single-cut via between the two layers with the least
// pad metal.
bool PlacementDRC::PinRules::findVia(odb::dbTech* tech)
{
  if (lower_layer_ == nullptr || cut_layer_ == nullptr) {
    warnings_.emplace_back("no routing layer below the track layer");
    return false;
  }
  int64_t best_area = std::numeric_limits<int64_t>::max();
  for (odb::dbTechVia* via : tech->getVias()) {
    if (via->getNonDefaultRule() != nullptr
        || via->getBottomLayer() != lower_layer_
        || via->getTopLayer() != track_layer_) {
      continue;
    }
    odb::Rect lower;
    odb::Rect upper;
    lower.mergeInit();
    upper.mergeInit();
    int cuts = 0;
    for (odb::dbBox* box : via->getBoxes()) {
      odb::dbTechLayer* layer = box->getTechLayer();
      if (layer == lower_layer_) {
        lower.merge(box->getBox());
      } else if (layer == track_layer_) {
        upper.merge(box->getBox());
      } else if (layer == cut_layer_) {
        cuts++;
      }
    }
    if (cuts != 1 || lower.isInverted() || upper.isInverted()) {
      continue;
    }
    const int64_t area = lower.area() + upper.area();
    if (area < best_area) {
      best_area = area;
      lower_pad_ = lower;
      upper_pad_ = upper;
      via_name_ = via->getName();
    }
  }
  if (via_name_.empty()) {
    warnings_.push_back(fmt::format("no single-cut via between {} and {}",
                                    lower_layer_->getName(),
                                    track_layer_->getName()));
    return false;
  }
  return true;
}

// Every special-net shape on the track layer, bloated by the minimum
// spacing. Via pads that lie inside a wire of the layer are dropped.
void PlacementDRC::PinRules::collectStraps(odb::dbBlock* block)
{
  std::vector<odb::Rect> wires;
  std::vector<odb::Rect> pads;
  std::vector<odb::dbShape> via_shapes;
  for (odb::dbNet* net : block->getNets()) {
    if (!net->isSpecial()) {
      continue;
    }
    for (odb::dbSWire* swire : net->getSWires()) {
      for (odb::dbSBox* sbox : swire->getWires()) {
        if (sbox->isVia()) {
          via_shapes.clear();
          sbox->getViaBoxes(via_shapes);
          for (const odb::dbShape& shape : via_shapes) {
            if (shape.getTechLayer() == track_layer_) {
              pads.push_back(shape.getBox());
            }
          }
        } else if (sbox->getTechLayer() == track_layer_) {
          wires.push_back(sbox->getBox());
        }
      }
    }
  }
  const StrapTree wire_tree(wires);
  std::vector<odb::Rect> shapes = wires;
  for (const odb::Rect& pad : pads) {
    const bool covered
        = wire_tree.qbegin(boost::geometry::index::covers(pad))
          != wire_tree.qend();
    if (!covered) {
      shapes.push_back(pad);
    }
  }
  std::ranges::sort(shapes);
  const auto last = std::ranges::unique(shapes);
  shapes.erase(last.begin(), last.end());
  strap_count_ = shapes.size();
  for (odb::Rect& shape : shapes) {
    shape = odb::Rect(shape.xMin() - spacing_,
                      shape.yMin() - spacing_,
                      shape.xMax() + spacing_,
                      shape.yMax() + spacing_);
  }
  straps_ = StrapTree(shapes);
}

bool PlacementDRC::PinRules::columnsOnTrack(const std::vector<int>& columns2,
                                            const int left) const
{
  const int64_t base = 2 * (static_cast<int64_t>(left) - track_origin_);
  return std::ranges::all_of(columns2, [&](const int column2) {
    return positiveMod(base + column2, 2 * static_cast<int64_t>(track_step_))
           == 0;
  });
}

void PlacementDRC::PinRules::addMaster(odb::dbMaster* master)
{
  MasterRules& rules = masters_[master];
  master->getPlacementBoundary(rules.boundary);
  if (track_align_) {
    addTrackColumns(master, rules);
  }
  if (pin_access_) {
    addAccessColumns(master, rules);
  }
  rules.constrained = !rules.columns2[0].empty() || !rules.columns2[1].empty()
                      || rules.has_access;
}

// Track alignment: the centres of the signal pin shapes on the track layer
// and on the cut layer below it (pin columns), and of the obstructions on
// the track layer narrower than the track pitch (strips).
void PlacementDRC::PinRules::addTrackColumns(odb::dbMaster* master,
                                             MasterRules& rules)
{
  // Doubled centre x from the left boundary, unmirrored.
  std::set<int> pins2;
  std::set<int> strips2;
  const int left2 = 2 * rules.boundary.xMin();
  for (odb::dbMTerm* mterm : master->getMTerms()) {
    if (mterm->getSigType().isSupply()) {
      continue;
    }
    for (odb::dbMPin* mpin : mterm->getMPins()) {
      for (odb::dbBox* box : mpin->getGeometry()) {
        if (box->isVia()) {
          continue;
        }
        odb::dbTechLayer* layer = box->getTechLayer();
        if (layer == track_layer_
            || (cut_layer_ != nullptr && layer == cut_layer_)) {
          pins2.insert(box->xMin() + box->xMax() - left2);
        }
      }
    }
  }
  for (odb::dbBox* box : master->getObstructions()) {
    if (!box->isVia() && box->getTechLayer() == track_layer_
        && box->xMax() - box->xMin() < track_step_) {
      strips2.insert(box->xMin() + box->xMax() - left2);
    }
  }
  if (pins2.empty() && strips2.empty()) {
    return;
  }
  const int width2 = 2 * rules.boundary.dx();
  const int period2 = 2 * track_step_;
  auto residues = [&](const std::set<int>& columns2, const bool mirrored) {
    std::set<int> seen;
    std::vector<int> result;
    for (const int column2 : columns2) {
      const int placed2 = mirrored ? width2 - column2 : column2;
      if (seen.insert(positiveMod(placed2, period2)).second) {
        result.push_back(placed2);
      }
    }
    return result;
  };
  // A set of columns is usable when some site puts all of them on the
  // tracks, in the row orientation or (if the master allows) mirrored.
  const bool can_mirror = master->getSymmetryY();
  auto feasible = [&](const std::set<int>& columns2) {
    for (const bool mirrored : {false, true}) {
      if (mirrored && !can_mirror) {
        continue;
      }
      const std::vector<int> placed2 = residues(columns2, mirrored);
      for (size_t k = 0; k < phases_.size(); k++) {
        const int left = core_x_ + static_cast<int>(k) * site_width_;
        if (columnsOnTrack(placed2, left)) {
          return true;
        }
      }
    }
    return false;
  };
  std::set<int> all2 = pins2;
  all2.insert(strips2.begin(), strips2.end());
  const std::set<int>* chosen = nullptr;
  if (feasible(all2)) {
    chosen = &all2;
    if (!strips2.empty()) {
      strip_masters_++;
    }
  } else if (!pins2.empty() && feasible(pins2)) {
    chosen = &pins2;
    strip_conflict_masters_++;
    warnings_.push_back(fmt::format(
        "master {} cannot have its obstruction strips on the {} tracks "
        "together with its pin columns; only the pin columns are checked",
        master->getName(),
        track_layer_->getName()));
  } else {
    pin_conflict_masters_++;
    warnings_.push_back(fmt::format(
        "master {} cannot have its {} on the {} tracks at any site; it is "
        "not checked",
        master->getName(),
        pins2.empty() ? "obstruction strips" : "pin columns",
        track_layer_->getName()));
    return;
  }
  align_masters_++;
  rules.columns2[0] = residues(*chosen, false);
  rules.columns2[1] = residues(*chosen, true);
}

// Via columns: for every signal pin that has shapes on the lower layer only,
// the track positions where the plain via's lower pad lies inside a pin
// shape and its upper pad keeps the spacing from the master's own
// track-layer shapes.
void PlacementDRC::PinRules::addAccessColumns(odb::dbMaster* master,
                                              MasterRules& rules)
{
  struct PinShapes
  {
    std::vector<odb::Rect> lower;
  };
  std::vector<PinShapes> pins;
  std::vector<odb::Rect> own_upper;  // master coordinates, bloated
  auto add_upper = [&](const odb::Rect& rect) {
    own_upper.emplace_back(rect.xMin() - spacing_,
                           rect.yMin() - spacing_,
                           rect.xMax() + spacing_,
                           rect.yMax() + spacing_);
  };
  for (odb::dbMTerm* mterm : master->getMTerms()) {
    PinShapes shapes;
    bool lower_only = !mterm->getSigType().isSupply();
    for (odb::dbMPin* mpin : mterm->getMPins()) {
      for (odb::dbBox* box : mpin->getGeometry()) {
        if (box->isVia()) {
          lower_only = false;
          std::vector<odb::dbShape> via_shapes;
          box->getViaBoxes(via_shapes);
          for (const odb::dbShape& shape : via_shapes) {
            if (shape.getTechLayer() == track_layer_) {
              add_upper(shape.getBox());
            }
          }
          continue;
        }
        odb::dbTechLayer* layer = box->getTechLayer();
        if (layer == lower_layer_) {
          shapes.lower.push_back(box->getBox());
        } else {
          if (layer == track_layer_) {
            add_upper(box->getBox());
          }
          if (layer != nullptr
              && (layer->getType() == odb::dbTechLayerType::Value::ROUTING
                  || layer->getType() == odb::dbTechLayerType::Value::CUT)) {
            lower_only = false;
          }
        }
      }
    }
    if (lower_only && !shapes.lower.empty()) {
      pins.push_back(std::move(shapes));
    }
  }
  if (pins.empty()) {
    return;
  }
  for (odb::dbBox* box : master->getObstructions()) {
    if (!box->isVia() && box->getTechLayer() == track_layer_) {
      add_upper(box->getBox());
    }
  }

  // columns[orientation][phase][pin]
  using PinColumns = std::vector<std::vector<odb::Rect>>;
  std::array<std::vector<PinColumns>, kPinRuleOrients> columns;
  std::vector<odb::Rect> placed_upper;
  for (int o = 0; o < kPinRuleOrients; o++) {
    odb::dbTransform transform{odb::dbOrientType(kPinRuleOrient[o])};
    odb::Rect bbox = rules.boundary;
    transform.apply(bbox);
    transform.setOffset(odb::Point(-bbox.xMin(), -bbox.yMin()));
    placed_upper.clear();
    for (odb::Rect rect : own_upper) {
      transform.apply(rect);
      placed_upper.push_back(rect);
    }
    columns[o].resize(phases_.size());
    for (size_t k = 0; k < phases_.size(); k++) {
      PinColumns& pin_columns = columns[o][k];
      pin_columns.resize(pins.size());
      for (size_t p = 0; p < pins.size(); p++) {
        for (odb::Rect rect : pins[p].lower) {
          transform.apply(rect);
          const int yc = (rect.yMin() + rect.yMax()) / 2;
          if (yc + lower_pad_.yMin() < rect.yMin()
              || yc + lower_pad_.yMax() > rect.yMax()) {
            continue;
          }
          // Tracks are at x = n * step - phase from the placed left edge.
          const int64_t first = static_cast<int64_t>(rect.xMin())
                                - lower_pad_.xMin() + phases_[k];
          int64_t n = first / track_step_;
          if (n * track_step_ < first) {
            n++;
          }
          for (;; n++) {
            const int x = static_cast<int>(n * track_step_ - phases_[k]);
            if (x + lower_pad_.xMax() > rect.xMax()) {
              break;
            }
            const odb::Rect pad(x + upper_pad_.xMin(),
                                yc + upper_pad_.yMin(),
                                x + upper_pad_.xMax(),
                                yc + upper_pad_.yMax());
            const bool blocked
                = std::ranges::any_of(placed_upper, [&](const odb::Rect& r) {
                    return strictOverlap(pad, r);
                  });
            if (!blocked
                && std::ranges::find(pin_columns[p], pad)
                       == pin_columns[p].end()) {
              pin_columns[p].push_back(pad);
            }
          }
        }
      }
    }
  }

  // A pin is checked when it has a column at some site the master can take:
  // in a row orientation, or mirrored if the master allows, and on the
  // tracks if track alignment is on. Other pins can never be reached this
  // way, wherever the cell is, and are left to the router.
  const bool can_mirror = master->getSymmetryY();
  auto usable = [&](const int o, const size_t k) {
    if (pinRuleMirrored(o) && !can_mirror) {
      return false;
    }
    if (track_align_) {
      const int left = core_x_ + static_cast<int>(k) * site_width_;
      return columnsOnTrack(rules.columns2[pinRuleMirrored(o) ? 1 : 0], left);
    }
    return true;
  };
  std::vector<bool> checked(pins.size(), false);
  for (size_t p = 0; p < pins.size(); p++) {
    for (int o = 0; o < kPinRuleOrients && !checked[p]; o++) {
      for (size_t k = 0; k < phases_.size(); k++) {
        if (usable(o, k) && !columns[o][k][p].empty()) {
          checked[p] = true;
          break;
        }
      }
    }
    if (checked[p]) {
      access_pins_++;
      rules.has_access = true;
    } else {
      access_exempt_pins_++;
    }
  }
  if (!rules.has_access) {
    return;
  }
  access_masters_++;
  for (int o = 0; o < kPinRuleOrients; o++) {
    rules.access[o].resize(phases_.size());
    for (size_t k = 0; k < phases_.size(); k++) {
      AccessEntry& entry = rules.access[o][k];
      entry.bbox.mergeInit();
      for (size_t p = 0; p < pins.size(); p++) {
        if (!checked[p]) {
          continue;
        }
        if (columns[o][k][p].empty()) {
          // No column at this orientation and phase: nothing a strap could
          // take away. Only the strict mode calls the site illegal.
          entry.dead = entry.dead || pin_access_strict_;
          continue;
        }
        for (const odb::Rect& pad : columns[o][k][p]) {
          entry.bbox.merge(pad);
        }
        entry.pins.push_back(std::move(columns[o][k][p]));
      }
    }
  }
}

bool PlacementDRC::PinRules::locate(const Node* cell,
                                    const GridX x,
                                    const GridY y,
                                    const odb::dbOrientType& orient,
                                    Placed& placed) const
{
  if (cell->isFixed() || !cell->isStdCell()) {
    return false;
  }
  odb::dbInst* inst = cell->getDbInst();
  if (inst == nullptr) {
    return false;
  }
  odb::dbMaster* master = inst->getMaster();
  auto it = masters_.find(master);
  if (it == masters_.end()) {
    return false;
  }
  odb::dbSite* site = master->getSite();
  std::optional<odb::dbOrientType> row_orient;
  if (site != nullptr && y.v >= 0 && y.v < grid_->getRowCount().v) {
    row_orient = grid_->getSiteOrientation(x, y, site);
  }
  placed.orient_index
      = pinRuleOrientIndex(candidateOrient(orient, row_orient));
  if (placed.orient_index < 0) {
    return false;
  }
  placed.rules = &it->second;
  placed.left = core_x_ + x.v * site_width_;
  placed.bottom = core_y_ + grid_->gridYToDbu(y).v;
  return true;
}

bool PlacementDRC::PinRules::trackOk(const Placed& placed) const
{
  return !track_align_
         || columnsOnTrack(
             placed.rules
                 ->columns2[pinRuleMirrored(placed.orient_index) ? 1 : 0],
             placed.left);
}

bool PlacementDRC::PinRules::accessOk(const Placed& placed) const
{
  if (!pin_access_ || !placed.rules->has_access) {
    return true;
  }
  const int phase = positiveMod(
      static_cast<int64_t>(placed.left) - track_origin_, track_step_);
  const auto phase_it = std::ranges::find(phases_, phase);
  if (phase_it == phases_.end()) {
    return true;  // off the site grid; reported by other checks
  }
  const AccessEntry& entry
      = placed.rules->access[placed.orient_index][phase_it - phases_.begin()];
  if (entry.dead) {
    return false;
  }
  if (entry.pins.empty()) {
    return true;
  }
  odb::Rect window = entry.bbox;
  window.moveDelta(placed.left, placed.bottom);
  std::vector<odb::Rect> near;
  straps_.query(boost::geometry::index::intersects(window),
                std::back_inserter(near));
  if (near.empty()) {
    return true;
  }
  for (const std::vector<odb::Rect>& columns : entry.pins) {
    const bool reachable
        = std::ranges::any_of(columns, [&](const odb::Rect& column) {
            odb::Rect pad = column;
            pad.moveDelta(placed.left, placed.bottom);
            // Touching the bloated shape is exactly the minimum spacing.
            return std::ranges::none_of(near, [&](const odb::Rect& strap) {
              return strictOverlap(pad, strap);
            });
          });
    if (!reachable) {
      return false;
    }
  }
  return true;
}

bool PlacementDRC::PinRules::checkTrackAlign(
    const Node* cell,
    const GridX x,
    const GridY y,
    const odb::dbOrientType& orient) const
{
  Placed placed;
  return !track_align_ || !locate(cell, x, y, orient, placed)
         || trackOk(placed);
}

bool PlacementDRC::PinRules::checkPinAccess(
    const Node* cell,
    const GridX x,
    const GridY y,
    const odb::dbOrientType& orient) const
{
  Placed placed;
  return !pin_access_ || !locate(cell, x, y, orient, placed)
         || accessOk(placed);
}

bool PlacementDRC::PinRules::isConstrained(const Node* cell) const
{
  odb::dbInst* inst = cell->getDbInst();
  if (inst == nullptr || cell->isFixed()) {
    return false;
  }
  auto it = masters_.find(inst->getMaster());
  return it != masters_.end() && it->second.constrained;
}

odb::dbOrientType PlacementDRC::PinRules::resolveOrient(
    const Node* cell,
    const GridX x,
    const GridY y,
    const odb::dbOrientType& row_orient) const
{
  Placed placed;
  if (!locate(cell, x, y, row_orient, placed) || !placed.rules->constrained) {
    return row_orient;
  }
  odb::dbInst* inst = cell->getDbInst();
  const int row_index = placed.orient_index & 1;  // R0 or MX
  const bool current = pinRuleMirrored(pinRuleOrientIndex(inst->getOrient()));
  const bool can_mirror = inst->getMaster()->getSymmetryY();
  for (const bool mirrored : {current, !current}) {
    if (mirrored && !current && !can_mirror) {
      continue;
    }
    placed.orient_index = row_index + (mirrored ? 2 : 0);
    if (trackOk(placed) && accessOk(placed)) {
      return {kPinRuleOrient[placed.orient_index]};
    }
  }
  // No mirror state passes here: the site is illegal, keep the present one.
  return {kPinRuleOrient[row_index + (current ? 2 : 0)]};
}

void PlacementDRC::initPinRules(odb::dbBlock* block,
                                const bool track_align,
                                const bool pin_access,
                                const bool pin_access_strict)
{
  pin_rules_ = std::make_unique<PinRules>(
      grid_, block, track_align, pin_access, pin_access_strict);
  const std::string& summary = pin_rules_->summary();
  if (summary != pin_rules_last_logged_) {
    for (const std::string& warning : pin_rules_->warnings()) {
      logger_->warn(DPL, 1312, "Pin rules: {}.", warning);
    }
    logger_->info(DPL, 1311, "Pin rules:{}", summary);
    pin_rules_last_logged_ = summary;
  }
  grid_->setOrientResolver([this](const Node* cell,
                                  const GridX x,
                                  const GridY y,
                                  const odb::dbOrientType& row_orient) {
    return placedOrient(cell, x, y, row_orient);
  });
}

void PlacementDRC::clearPinRules()
{
  pin_rules_.reset();
  grid_->setOrientResolver(nullptr);
}

// With pin rules the mirror about the y axis decides which sites are legal.
// A legalizer (auto mirror) takes the mirror state the rules pass with; any
// other move keeps the cell's mirror state. Masters without columns get the
// row orientation, as without the rules.
odb::dbOrientType PlacementDRC::placedOrient(
    const Node* cell,
    const GridX x,
    const GridY y,
    const odb::dbOrientType& row_orient) const
{
  if (pin_rules_ == nullptr) {
    return row_orient;
  }
  if (auto_mirror_) {
    return pin_rules_->resolveOrient(cell, x, y, row_orient);
  }
  if (!pin_rules_->isConstrained(cell)) {
    return row_orient;
  }
  return candidateOrient(cell->getOrient(), row_orient);
}

bool PlacementDRC::checkTrackAlign(const Node* cell) const
{
  return checkTrackAlign(
      cell, grid_->gridX(cell), grid_->gridRoundY(cell), cell->getOrient());
}

bool PlacementDRC::checkTrackAlign(const Node* cell,
                                   const GridX x,
                                   const GridY y,
                                   const odb::dbOrientType& orient) const
{
  return pin_rules_ == nullptr
         || pin_rules_->checkTrackAlign(cell, x, y, orient);
}

bool PlacementDRC::checkPinAccess(const Node* cell) const
{
  return checkPinAccess(
      cell, grid_->gridX(cell), grid_->gridRoundY(cell), cell->getOrient());
}

bool PlacementDRC::checkPinAccess(const Node* cell,
                                  const GridX x,
                                  const GridY y,
                                  const odb::dbOrientType& orient) const
{
  return pin_rules_ == nullptr
         || pin_rules_->checkPinAccess(cell, x, y, orient);
}

// Constructor
////////////////////////////////////////////////////////////////////////////////
// Marker-layer run rule (opt-in).
//
// Some technologies mark one family of cells with a full-cell shape on a
// masterslice layer and constrain the runs that the marked and unmarked cells
// form along a row: a stretch of unmarked cells must not be narrower than the
// layer's spacing when marked material lies on both sides, and a stretch of
// marked material must not be narrower than the layer's minimum width when
// unmarked cells lie on both sides.  A pairwise edge-spacing table cannot say
// this (a narrow unmarked cell is legal next to one marked cell and illegal
// between two), so the rule looks at the maximal runs around a cell.

class PlacementDRC::MarkerRule
{
 public:
  // A run state along a row.  kBound: no site, a block, or a row end (the
  // runs next to it are exempt); kUnknown: outside the examined window.
  enum State : uint8_t
  {
    kCovered = 1,
    kUncovered = 2,
    kBound = 3,
    kUnknown = 4
  };
  struct Run
  {
    int x0;
    int x1;
    State state;
  };

  MarkerRule(Grid* grid,
             odb::dbTechLayer* layer,
             int space,
             int min_width,
             bool empty_covered)
      : grid_(grid),
        layer_(layer),
        space_(space),
        min_width_(min_width),
        empty_covered_(empty_covered)
  {
  }

  odb::dbTechLayer* layer() const { return layer_; }
  int space() const { return space_; }
  int minWidth() const { return min_width_; }
  bool emptyCovered() const { return empty_covered_; }

  // The covered x intervals (relative to the cell's left edge) of a cell of
  // `master` in orientation `orient` whose bottom is `bottom`, within the row
  // band [y0, y1) (absolute DBU).
  void coveredIntervals(odb::dbMaster* master,
                        const odb::dbOrientType& orient,
                        int bottom,
                        int y0,
                        int y1,
                        std::vector<std::pair<int, int>>& out) const;

  // Runs of grid row `row` over sites [xs, xe) with the candidate `cell`
  // placed at (cx, row band) in `orient` (cell may be null: the placement as
  // it is).  Pixels of `cell` elsewhere count as empty.
  void runs(GridY row,
            GridX xs,
            GridX xe,
            const Node* cell,
            GridX cx,
            GridY cy,
            const odb::dbOrientType& orient,
            std::vector<Run>& out) const;

  // True if the run at index i of `runs` breaks the rule.
  bool violates(const std::vector<Run>& runs, size_t i) const;

 private:
  struct MasterShapes
  {
    int width = 0;
    int height = 0;
    std::vector<odb::Rect> rects;  // master coordinates, origin at 0,0
  };
  const MasterShapes& shapes(odb::dbMaster* master) const;

  Grid* grid_;
  odb::dbTechLayer* layer_;
  int space_;
  int min_width_;
  bool empty_covered_;
  mutable std::unordered_map<const odb::dbMaster*, MasterShapes> masters_;
};

const PlacementDRC::MarkerRule::MasterShapes& PlacementDRC::MarkerRule::shapes(
    odb::dbMaster* master) const
{
  auto it = masters_.find(master);
  if (it != masters_.end()) {
    return it->second;
  }
  MasterShapes m;
  m.width = master->getWidth();
  m.height = master->getHeight();
  const odb::Point origin = master->getOrigin();
  for (odb::dbBox* box : master->getObstructions()) {
    if (box->getTechLayer() != layer_) {
      continue;
    }
    odb::Rect r = box->getBox();
    r.moveDelta(origin.x(), origin.y());
    m.rects.push_back(r);
  }
  return masters_.emplace(master, std::move(m)).first->second;
}

void PlacementDRC::MarkerRule::coveredIntervals(
    odb::dbMaster* master,
    const odb::dbOrientType& orient,
    const int bottom,
    const int y0,
    const int y1,
    std::vector<std::pair<int, int>>& out) const
{
  out.clear();
  const MasterShapes& m = shapes(master);
  const bool flip_x
      = orient == odb::dbOrientType::MY || orient == odb::dbOrientType::R180;
  const bool flip_y
      = orient == odb::dbOrientType::MX || orient == odb::dbOrientType::R180;
  for (const odb::Rect& r : m.rects) {
    const int ry0 = flip_y ? m.height - r.yMax() : r.yMin();
    const int ry1 = flip_y ? m.height - r.yMin() : r.yMax();
    if (bottom + ry1 <= y0 || bottom + ry0 >= y1) {
      continue;  // not in this row band
    }
    const int rx0 = flip_x ? m.width - r.xMax() : r.xMin();
    const int rx1 = flip_x ? m.width - r.xMin() : r.xMax();
    if (rx1 > rx0) {
      out.emplace_back(std::max(rx0, 0), std::min(rx1, m.width));
    }
  }
}

void PlacementDRC::MarkerRule::runs(const GridY row,
                                    const GridX xs,
                                    const GridX xe,
                                    const Node* cell,
                                    const GridX cx,
                                    const GridY cy,
                                    const odb::dbOrientType& orient,
                                    std::vector<Run>& out) const
{
  out.clear();
  const int site_w = grid_->getSiteWidth().v;
  const int band0 = grid_->gridYToDbu(row).v;
  const int band1 = grid_->gridYToDbu(row + 1).v;
  // Elementary segments with a priority state; overlapping segments (an
  // illegal intermediate placement) resolve to the higher state.
  struct Seg
  {
    int x0;
    int x1;
    State state;
  };
  std::vector<Seg> segs;
  std::vector<std::pair<int, int>> cov;
  auto add_cell = [&](odb::dbMaster* master,
                      const odb::dbOrientType& o,
                      const int left,
                      const int bottom,
                      const int width) {
    // Disjoint covered and uncovered pieces of the cell (the priority
    // below only arbitrates between different, overlapping cells).
    coveredIntervals(master, o, bottom, band0, band1, cov);
    std::sort(cov.begin(), cov.end());
    int at = 0;
    for (const auto& [a, b] : cov) {
      if (b <= at) {
        continue;
      }
      if (a > at) {
        segs.push_back({left + at, left + a, kUncovered});
      }
      segs.push_back({left + std::max(a, at), left + b, kCovered});
      at = b;
    }
    if (at < width) {
      segs.push_back({left + at, left + width, kUncovered});
    }
  };
  const bool place_candidate
      = cell != nullptr && row >= cy && row < cy + grid_->gridHeight(cell);
  const GridX cand_x1 = cell != nullptr ? cx + grid_->gridWidth(cell) : cx;
  // A cell's pixels are contiguous in a row: comparing with the previous
  // cell is enough (a repeat from an illegal overlap adds the same state).
  const Node* last = nullptr;
  for (GridX x = xs; x < xe; ++x) {
    const int sx0 = x.v * site_w;
    if (place_candidate && x >= cx && x < cand_x1) {
      if (x == cx) {
        odb::dbMaster* master = cell->getMaster() != nullptr
                                    ? cell->getMaster()->getDbMaster()
                                    : nullptr;
        if (master == nullptr) {
          segs.push_back({sx0,
                          cand_x1.v * site_w,
                          empty_covered_ ? kCovered : kUncovered});
        } else {
          add_cell(
              master, orient, sx0, grid_->gridYToDbu(cy).v, cell->getWidth().v);
        }
      }
      continue;
    }
    const Pixel* pixel = grid_->gridPixel(x, row);
    if (pixel == nullptr || !pixel->is_valid) {
      segs.push_back({sx0, sx0 + site_w, kBound});
      continue;
    }
    const Node* other = pixel->cell;
    if (other == nullptr || other == cell) {
      segs.push_back(
          {sx0, sx0 + site_w, empty_covered_ ? kCovered : kUncovered});
      continue;
    }
    if (other == last) {
      continue;
    }
    last = other;
    if (!other->isStdCell() || other->getMaster() == nullptr) {
      const int left = other->getLeft().v;
      segs.push_back({left, left + other->getWidth().v, kBound});
      continue;
    }
    add_cell(other->getMaster()->getDbMaster(),
             other->getOrient(),
             other->getLeft().v,
             other->getBottom().v,
             other->getWidth().v);
  }
  if (segs.empty()) {
    return;
  }
  // Sweep the segment ends, keeping a count of the segments of each state
  // that cover the current stretch; a stretch no segment covers is unknown.
  std::vector<std::pair<int, int>> events;  // x, +state (start) / -state
  events.reserve(segs.size() * 2);
  for (const Seg& s : segs) {
    if (s.x1 > s.x0) {
      events.emplace_back(s.x0, static_cast<int>(s.state));
      events.emplace_back(s.x1, -static_cast<int>(s.state));
    }
  }
  if (events.empty()) {
    return;
  }
  std::sort(events.begin(), events.end());
  std::array<int, 5> active{};
  out.push_back(
      {std::numeric_limits<int>::min(), events.front().first, kUnknown});
  size_t e = 0;
  while (e < events.size()) {
    const int a = events[e].first;
    for (; e < events.size() && events[e].first == a; ++e) {
      const int st = events[e].second;
      active[std::abs(st)] += st > 0 ? 1 : -1;
    }
    if (e == events.size()) {
      out.push_back({a, std::numeric_limits<int>::max(), kUnknown});
      break;
    }
    const int b = events[e].first;
    State state = kUnknown;
    for (int st = kBound; st >= kCovered; --st) {
      if (active[st] > 0) {
        state = static_cast<State>(st);
        break;
      }
    }
    if (out.back().state == state && out.back().x1 == a) {
      out.back().x1 = b;
    } else {
      out.push_back({a, b, state});
    }
  }
}

bool PlacementDRC::MarkerRule::violates(const std::vector<Run>& runs,
                                        const size_t i) const
{
  if (i == 0 || i + 1 >= runs.size()) {
    return false;
  }
  const Run& r = runs[i];
  const State left = runs[i - 1].state;
  const State right = runs[i + 1].state;
  const int width = r.x1 - r.x0;
  if (r.state == kUncovered) {
    return width > 0 && width < space_ && left == kCovered && right == kCovered;
  }
  if (r.state == kCovered) {
    return width > 0 && width < min_width_ && left == kUncovered
           && right == kUncovered;
  }
  return false;
}

void PlacementDRC::initMarkerRule(odb::dbBlock* block,
                                  const std::string& layer_name,
                                  const int space,
                                  const int min_width,
                                  const bool empty_covered)
{
  odb::dbTechLayer* layer
      = block->getDb()->getTech()->findLayer(layer_name.c_str());
  if (layer == nullptr) {
    logger_->error(DPL,
                   1317,
                   "Marker rule: layer {} is not in the technology.",
                   layer_name);
  }
  if (space < 0 || min_width < 0) {
    logger_->error(DPL, 1318, "Marker rule: negative space or minimum width.");
  }
  marker_rule_ = std::make_unique<MarkerRule>(
      grid_, layer, space, min_width, empty_covered);
  const std::string key = fmt::format("{} {} {} {}",
                                      layer_name,
                                      space,
                                      min_width,
                                      empty_covered ? "covered" : "open");
  if (key != marker_rule_last_logged_) {
    marker_rule_last_logged_ = key;
    logger_->info(DPL,
                  1315,
                  "Marker rule: layer {}, space {} DBU, minimum width {} DBU, "
                  "empty sites {}.",
                  layer_name,
                  space,
                  min_width,
                  empty_covered ? "covered" : "open");
  }
}

void PlacementDRC::clearMarkerRule()
{
  marker_rule_.reset();
}

bool PlacementDRC::checkMarkerRule(const Node* cell) const
{
  return checkMarkerRule(
      cell, grid_->gridX(cell), grid_->gridRoundY(cell), cell->getOrient());
}

bool PlacementDRC::checkMarkerRule(const Node* cell,
                                   const GridX x,
                                   const GridY y,
                                   const odb::dbOrientType& orient) const
{
  if (marker_rule_ == nullptr || cell == nullptr || !cell->isStdCell()) {
    return true;
  }
  const int site_w = grid_->getSiteWidth().v;
  if (site_w <= 0) {
    return true;
  }
  // Every run that overlaps or touches the cell can change when the cell is
  // placed; a run reaching the window edge is at least `margin` sites wide.
  const int rule = std::max(marker_rule_->space(), marker_rule_->minWidth());
  const GridX margin{rule / site_w + 2};
  const GridX x1 = x + grid_->gridWidth(cell);
  const int c0 = x.v * site_w;
  const int c1 = x1.v * site_w;
  std::vector<MarkerRule::Run> runs;
  const GridY y_end = y + grid_->gridHeight(cell);
  for (GridY row = y; row < y_end; ++row) {
    marker_rule_->runs(row, x - margin, x1 + margin, cell, x, y, orient, runs);
    for (size_t i = 1; i + 1 < runs.size(); ++i) {
      if (runs[i].x1 < c0 || runs[i].x0 > c1) {
        continue;  // neither overlaps nor touches the cell
      }
      if (marker_rule_->violates(runs, i)) {
        return false;
      }
    }
  }
  return true;
}

std::pair<int, int> PlacementDRC::countMarkerRuns() const
{
  std::pair<int, int> count{0, 0};
  if (marker_rule_ == nullptr) {
    return count;
  }
  std::vector<MarkerRule::Run> runs;
  for (GridY row{0}; row < grid_->getRowCount(); ++row) {
    marker_rule_->runs(row,
                       GridX{0},
                       grid_->getRowSiteCount(),
                       nullptr,
                       GridX{0},
                       GridY{0},
                       odb::dbOrientType::R0,
                       runs);
    for (size_t i = 1; i + 1 < runs.size(); ++i) {
      if (marker_rule_->violates(runs, i)) {
        ++(runs[i].state == MarkerRule::kUncovered ? count.first
                                                   : count.second);
      }
    }
  }
  return count;
}

PlacementDRC::PlacementDRC(utl::Logger* logger,
                           Grid* grid,
                           odb::dbTech* tech,
                           Padding* padding,
                           bool disallow_one_site_gap)
    : logger_(logger),
      grid_(grid),
      padding_(padding),
      disallow_one_site_gap_(disallow_one_site_gap)
{
  makeCellEdgeSpacingTable(tech);
}

PlacementDRC::~PlacementDRC() = default;

void PlacementDRC::initFixedSupplyVias(odb::dbBlock* block)
{
  fixed_supply_vias_.reset();
  auto fixed_supply_vias
      = std::make_unique<FixedSupplyVias>(logger_, grid_, block);
  if (!fixed_supply_vias->empty()) {
    fixed_supply_vias_ = std::move(fixed_supply_vias);
  }
}

void PlacementDRC::clearFixedSupplyVias()
{
  fixed_supply_vias_.reset();
}

bool PlacementDRC::checkEdgeSpacing(const Node* cell) const
{
  const GridX x = grid_->gridX(cell);
  const GridY y = grid_->gridRoundY(cell);
  return checkEdgeSpacing(cell, x, y, cell->getOrient());
}

// Check edge spacing for a cell at a given location and orientation
bool PlacementDRC::checkEdgeSpacing(const Node* cell,
                                    const GridX x,
                                    const GridY y,
                                    const odb::dbOrientType& orient) const
{
  if (!hasCellEdgeSpacingTable()) {
    return true;
  }
  auto master = cell->getMaster();
  if (master == nullptr) {
    // Filler Cell
    return true;
  }
  // Get the real grid coordinates from the grid indices.
  DbuX x_real = gridToDbu(x, grid_->getSiteWidth());
  DbuY y_real = grid_->gridYToDbu(y);
  for (const auto& edge1 : master->getEdges()) {
    int max_spc = getMaxSpacing(edge1.getEdgeType())
                  + 1;  // +1 to account for EXACT rules
    odb::Rect edge1_box = cell_edges::transformEdgeRect(
        edge1.getBBox(), cell, x_real, y_real, orient);
    bool is_vertical_edge = edge1_box.getDir() == odb::vertical;
    odb::Rect query_rect = cell_edges::getQueryRect(edge1_box, max_spc);
    GridX xMin = grid_->gridX(DbuX(query_rect.xMin()));
    GridX xMax = grid_->gridEndX(DbuX(query_rect.xMax()));
    GridY yMin = grid_->gridEndY(DbuY(query_rect.yMin())) - 1;
    GridY yMax = grid_->gridEndY(DbuY(query_rect.yMax()));
    std::set<Node*> checked_cells;
    // Loop over the area covered by queryRect to find neighboring edges and
    // check violations.
    for (GridY y1 = yMin; y1 <= yMax; y1++) {
      for (GridX x1 = xMin; x1 <= xMax; x1++) {
        const Pixel* pixel = grid_->gridPixel(x1, y1);
        if (pixel == nullptr || pixel->cell == nullptr || pixel->cell == cell) {
          // Skip if pixel is empty or occupied only by the current cell.
          continue;
        }
        auto cell2 = static_cast<Node*>(pixel->cell);
        if (checked_cells.find(cell2) != checked_cells.end()) {
          // Skip if cell was already checked
          continue;
        }
        checked_cells.insert(cell2);
        auto master2 = cell2->getMaster();
        if (master2 == nullptr) {
          continue;
        }
        for (const auto& edge2 : master2->getEdges()) {
          auto spc_entry
              = edge_spacing_table_[edge1.getEdgeType()][edge2.getEdgeType()];
          int spc = spc_entry.spc;
          odb::Rect edge2_box
              = cell_edges::transformEdgeRect(edge2.getBBox(),
                                              cell2,
                                              cell2->getLeft(),
                                              cell2->getBottom(),
                                              cell2->getOrient());
          if (edge1_box.getDir() != edge2_box.getDir()) {
            // Skip if edges are not parallel.
            continue;
          }
          if (!query_rect.overlaps(edge2_box)) {
            // Skip if there is no PRL between the edges.
            continue;
          }
          odb::Rect test_rect(edge1_box);
          // Generalized intersection between the two edges.
          test_rect.merge(edge2_box);
          int dist = is_vertical_edge ? test_rect.dx() : test_rect.dy();
          if (spc_entry.is_exact) {
            if (dist == spc) {
              // Violation only if the distance between the edges is exactly the
              // specified spacing.
              return false;
            }
          } else if (dist < spc) {
            return false;
          }
        }
      }
    }
  }
  return true;
}

bool PlacementDRC::checkBlockedLayers(const Node* cell) const
{
  return checkBlockedLayers(
      cell, grid_->gridX(cell), grid_->gridRoundY(cell), cell->getOrient());
}

bool PlacementDRC::checkBlockedLayers(const Node* cell,
                                      const GridX x,
                                      const GridY y,
                                      const odb::dbOrientType& orient) const
{
  if (precise_pg_) {
    // The pixel mask of vertical special wires is replaced by the exact
    // geometric check; the pin-layer via/patch metal check still applies.
    return checkBlockedLayersPixels(cell, x, y, orient, false)
           && checkBlockedLayersPrecise(cell, x, y, orient);
  }
  return checkBlockedLayersPixels(cell, x, y, orient, true);
}

bool PlacementDRC::checkBlockedLayersPixels(
    const Node* cell,
    const GridX x,
    const GridY y,
    const odb::dbOrientType& orient,
    const bool check_wire_mask) const
{
  const GridX x_begin = x;
  const GridY y_begin = y;
  const GridX x_end = x + grid_->gridWidth(cell);
  const GridY y_end = grid_->gridEndY(grid_->gridYToDbu(y) + cell->getHeight());
  // Pin layers whose power via/patch metal lies somewhere in the footprint
  uint8_t pin_layers = 0;
  for (GridY y1 = y_begin; y1 < y_end; y1++) {
    for (GridX x1 = x_begin; x1 < x_end; x1++) {
      const Pixel* pixel = grid_->gridPixel(x1, y1);
      if (pixel == nullptr) {
        continue;
      }
      if (check_wire_mask && (pixel->blocked_layers & cell->getUsedLayers())) {
        return false;
      }
      pin_layers |= pixel->blocked_pin_layers & cell->getPinLayers();
    }
  }
  if (pin_layers == 0) {
    return true;
  }

  // The via/patch metal is much smaller than a pixel, so check the pin
  // shapes on those layers against the actual metal.
  const Master* master = cell->getMaster();
  odb::dbInst* inst = cell->getDbInst();
  const DbuX x_real = gridToDbu(x, grid_->getSiteWidth());
  const DbuY y_real = grid_->gridYToDbu(y);
  for (int level = 1; level <= kMaxPinLevel; level++) {
    if ((pin_layers & (1 << level)) == 0) {
      continue;
    }
    for (const Master::PinShape& shape : master->getPinShapes(level)) {
      const odb::Rect pin_rect = cell_edges::transformEdgeRect(
          shape.rect, cell, x_real, y_real, orient);
      // A pin may touch power metal of the net it is connected to
      const odb::dbNet* pin_net
          = inst ? inst->getITerm(shape.mterm)->getNet() : nullptr;
      if (grid_->overlapsPinBlockage(level, pin_rect, pin_net)) {
        return false;
      }
    }
  }
  return true;
}

bool PlacementDRC::checkFixedSupplyVias(const Node* cell) const
{
  return checkFixedSupplyVias(
      cell, grid_->gridX(cell), grid_->gridRoundY(cell), cell->getOrient());
}

bool PlacementDRC::checkFixedSupplyVias(const Node* cell,
                                        const GridX x,
                                        const GridY y,
                                        const odb::dbOrientType& orient) const
{
  return fixed_supply_vias_ == nullptr
         || fixed_supply_vias_->check(cell, x, y, orient);
}

////////////////////////////////////////////////////////////////
// Precise power-grid mode

namespace {
// Same selection of special-wire shapes as Grid::markBlocked(): the shapes
// that mark pixels as blocked are exactly the shapes checked precisely.
bool isBlockingSpecialWire(odb::dbSBox* sbox, int& level)
{
  if (sbox->isVia()) {
    return false;
  }
  if (sbox->getWireShapeType() == odb::dbWireShapeType::DRCFILL) {
    return false;
  }
  odb::dbTechLayer* layer = sbox->getTechLayer();
  if (layer == nullptr
      || layer->getType() != odb::dbTechLayerType::Value::ROUTING) {
    return false;
  }
  level = layer->getRoutingLevel();
  if (level <= 1 || level > 3) {
    return false;
  }
  if (sbox->getBox().getDir() == odb::horizontal) {
    return false;
  }
  return true;
}

// Orientation the cell will have at a candidate location: the row's
// orientation (dpl assigns it in placeCell), keeping a mirror about the
// y axis (FN/S) that the caller's orientation carries.
odb::dbOrientType candidateOrient(const odb::dbOrientType& given,
                                  const std::optional<odb::dbOrientType>& row)
{
  if (!row.has_value()) {
    return given;
  }
  const bool mirror_y = given == odb::dbOrientType::MY
                        || given == odb::dbOrientType::R180;
  switch (row->getValue()) {
    case odb::dbOrientType::R0:
      return mirror_y ? odb::dbOrientType::MY : odb::dbOrientType::R0;
    case odb::dbOrientType::MX:
      return mirror_y ? odb::dbOrientType::R180 : odb::dbOrientType::MX;
    default:
      return row.value();
  }
}
}  // namespace

void PlacementDRC::clearPrecisePg()
{
  precise_pg_ = false;
  pg_mask_ = 0;
  pg_margin_sites_ = 0;
  for (auto& layer : pg_layers_) {
    layer = PgLayer();
  }
  pg_masters_.clear();
}

void PlacementDRC::addMasterPgShapes(odb::dbMaster* master)
{
  if (pg_masters_.contains(master)) {
    return;
  }
  MasterPgShapes& shapes = pg_masters_[master];
  master->getPlacementBoundary(shapes.boundary);
  auto add = [&](odb::dbTechLayer* layer, const odb::Rect& rect) {
    if (layer == nullptr
        || layer->getType() != odb::dbTechLayerType::Value::ROUTING) {
      return;
    }
    const int level = layer->getRoutingLevel();
    if (level < 0 || level >= kMaxPgLevel || !(pg_mask_ & (1 << level))) {
      return;
    }
    shapes.rects[level].push_back(rect);
    shapes.mask |= 1 << level;
  };
  auto add_box = [&](odb::dbBox* box) {
    if (box->isVia()) {
      std::vector<odb::dbShape> via_shapes;
      box->getViaBoxes(via_shapes);
      for (const odb::dbShape& shape : via_shapes) {
        add(shape.getTechLayer(), shape.getBox());
      }
      return;
    }
    add(box->getTechLayer(), box->getBox());
  };
  for (odb::dbMTerm* mterm : master->getMTerms()) {
    for (odb::dbMPin* mpin : mterm->getMPins()) {
      for (odb::dbBox* box : mpin->getGeometry()) {
        add_box(box);
      }
    }
  }
  for (odb::dbBox* box : master->getObstructions()) {
    add_box(box);
  }
}

void PlacementDRC::initPrecisePg(odb::dbBlock* block)
{
  clearPrecisePg();
  precise_pg_ = true;
  for (odb::dbNet* net : block->getNets()) {
    if (!net->isSpecial()) {
      continue;
    }
    for (odb::dbSWire* swire : net->getSWires()) {
      for (odb::dbSBox* sbox : swire->getWires()) {
        int level = 0;
        if (!isBlockingSpecialWire(sbox, level)) {
          continue;
        }
        PgLayer& layer = pg_layers_[level];
        if (!(pg_mask_ & (1 << level))) {
          odb::dbTechLayer* tech_layer = sbox->getTechLayer();
          pg_mask_ |= 1 << level;
          layer.name = tech_layer->getName();
          layer.spacing = std::max(0, tech_layer->getSpacing());
        }
        const odb::Rect box = sbox->getBox();
        layer.rects.emplace_back(box.xMin() - layer.spacing,
                                 box.yMin() - layer.spacing,
                                 box.xMax() + layer.spacing,
                                 box.yMax() + layer.spacing);
      }
    }
  }
  const int site_width = grid_->getSiteWidth().v;
  size_t count = 0;
  for (PgLayer& layer : pg_layers_) {
    std::ranges::sort(layer.rects, [](const odb::Rect& a, const odb::Rect& b) {
      return a.xMin() < b.xMin();
    });
    for (const odb::Rect& rect : layer.rects) {
      layer.max_dx = std::max(layer.max_dx, rect.dx());
    }
    count += layer.rects.size();
    if (site_width > 0) {
      pg_margin_sites_ = std::max(
          pg_margin_sites_, (layer.spacing + site_width - 1) / site_width + 1);
    }
  }
  if (pg_mask_ != 0) {
    for (odb::dbInst* inst : block->getInsts()) {
      addMasterPgShapes(inst->getMaster());
    }
  }
  if (count != pg_last_logged_count_) {
    std::string layers;
    for (const PgLayer& layer : pg_layers_) {
      if (!layer.rects.empty()) {
        layers += fmt::format(" {} ({} shapes, spacing {})",
                              layer.name,
                              layer.rects.size(),
                              layer.spacing);
      }
    }
    logger_->info(DPL,
                  1310,
                  "Precise power-grid check: {} special-wire shapes,"
                  " {} masters.{}",
                  count,
                  pg_masters_.size(),
                  layers);
    pg_last_logged_count_ = count;
  }
}

bool PlacementDRC::checkBlockedLayersPrecise(
    const Node* cell,
    const GridX x,
    const GridY y,
    const odb::dbOrientType& orient) const
{
  odb::dbInst* inst = cell->getDbInst();
  if (inst == nullptr) {
    return checkBlockedLayersPixels(cell, x, y, orient, true);
  }
  odb::dbMaster* master = inst->getMaster();
  auto it = pg_masters_.find(master);
  if (it == pg_masters_.end()) {
    // Not indexed (should not happen); stay conservative.
    return checkBlockedLayersPixels(cell, x, y, orient, true);
  }
  const MasterPgShapes& shapes = it->second;
  const uint8_t mask = shapes.mask & pg_mask_;
  if (mask == 0) {
    return true;
  }

  // Pixel pre-filter, widened by the spacing margin: no blocked pixel of a
  // layer the master has shapes on near the cell => legal.
  {
    const GridX x_begin{x.v - pg_margin_sites_};
    const GridX x_end{x.v + grid_->gridWidth(cell).v + pg_margin_sites_};
    const GridY y_end
        = grid_->gridEndY(grid_->gridYToDbu(y) + cell->getHeight());
    bool maybe_blocked = false;
    for (GridY y1 = y; y1 < y_end && !maybe_blocked; y1++) {
      for (GridX x1 = x_begin; x1 < x_end; x1++) {
        const Pixel* pixel = grid_->gridPixel(x1, y1);
        if (pixel != nullptr && (pixel->blocked_layers & mask)) {
          maybe_blocked = true;
          break;
        }
      }
    }
    if (!maybe_blocked) {
      return true;
    }
  }

  // Exact geometry.
  const odb::Rect core = grid_->getCore();
  const int cell_x = core.xMin() + gridToDbu(x, grid_->getSiteWidth()).v;
  const int cell_y = core.yMin() + grid_->gridYToDbu(y).v;
  odb::dbSite* site = master->getSite();
  std::optional<odb::dbOrientType> row_orient;
  if (site != nullptr && y.v >= 0 && y.v < grid_->getRowCount().v) {
    row_orient = grid_->getSiteOrientation(x, y, site);
  }
  const odb::dbOrientType cand_orient = candidateOrient(orient, row_orient);
  odb::dbTransform transform(cand_orient);
  odb::Rect bbox = shapes.boundary;
  transform.apply(bbox);
  transform.setOffset(
      odb::Point(cell_x - bbox.xMin(), cell_y - bbox.yMin()));
  odb::Rect cell_box = shapes.boundary;
  transform.apply(cell_box);

  std::vector<odb::Rect> placed;
  for (int level = 0; level < kMaxPgLevel; level++) {
    if (!(mask & (1 << level))) {
      continue;
    }
    const PgLayer& layer = pg_layers_[level];
    const auto& stripes = layer.rects;
    auto first = std::ranges::lower_bound(
        stripes, cell_box.xMin() - layer.max_dx, {}, [](const odb::Rect& r) {
          return r.xMin();
        });
    placed.clear();
    for (auto s = first; s != stripes.end() && s->xMin() < cell_box.xMax();
         ++s) {
      if (s->xMax() <= cell_box.xMin() || s->yMax() <= cell_box.yMin()
          || s->yMin() >= cell_box.yMax()) {
        continue;
      }
      if (placed.empty()) {
        for (const odb::Rect& r : shapes.rects[level]) {
          odb::Rect t = r;
          transform.apply(t);
          placed.push_back(t);
        }
      }
      for (const odb::Rect& r : placed) {
        // Strict overlap with the bloated wire: touching = exactly the
        // minimum spacing, which is legal.
        if (r.xMin() < s->xMax() && r.xMax() > s->xMin()
            && r.yMin() < s->yMax() && r.yMax() > s->yMin()) {
          return false;
        }
      }
    }
  }
  return true;
}

bool PlacementDRC::checkDRC(const Node* cell) const
{
  return checkDRC(
      cell, grid_->gridX(cell), grid_->gridRoundY(cell), cell->getOrient());
}

bool PlacementDRC::checkDRC(const Node* cell,
                            const GridX x,
                            const GridY y,
                            const odb::dbOrientType& given_orient) const
{
  // A legalizer with pin rules chooses the mirror state itself.
  const odb::dbOrientType orient
      = auto_mirror_ ? placedOrient(cell, x, y, given_orient) : given_orient;
  if (!logger_->debugCheck(DPL, "checkDRC", 1)) {
    // Fast path: bail on the first failing check, cheapest first.
    return checkBlockedLayers(cell, x, y, orient) && checkOneSiteGap(cell, x, y)
           && checkPadding(cell, x, y) && checkEdgeSpacing(cell, x, y, orient)
           && checkFixedSupplyVias(cell, x, y, orient)
           && checkTrackAlign(cell, x, y, orient)
           && checkPinAccess(cell, x, y, orient)
           && checkMarkerRule(cell, x, y, orient);
  }

  // Debug path: evaluate every check so the report shows each one.
  const bool edge_ok = checkEdgeSpacing(cell, x, y, orient);
  const bool padding_ok = checkPadding(cell, x, y);
  const bool blocked_ok = checkBlockedLayers(cell, x, y, orient);
  const bool supply_vias_ok = checkFixedSupplyVias(cell, x, y, orient);
  const bool gap_ok = checkOneSiteGap(cell, x, y);
  const bool pin_rules_ok = checkTrackAlign(cell, x, y, orient)
                            && checkPinAccess(cell, x, y, orient);
  const bool marker_ok = checkMarkerRule(cell, x, y, orient);

  const bool all_ok = edge_ok && padding_ok && blocked_ok && supply_vias_ok
                      && gap_ok && pin_rules_ok && marker_ok;

  if (!all_ok) {
    const std::string cell_name = cell->name();
    debugPrint(logger_,
               DPL,
               "checkDRC",
               1,
               "cell {} at ({}, {}): ok?={} edge={} padding={} blocked={} "
               "supply_vias={} gap={}",
               cell_name,
               x.v,
               y.v,
               all_ok ? 1 : 0,
               edge_ok ? 1 : 0,
               padding_ok ? 1 : 0,
               blocked_ok ? 1 : 0,
               supply_vias_ok ? 1 : 0,
               gap_ok ? 1 : 0);
  }

  return all_ok;
}

int PlacementDRC::countDRCViolations(const Node* cell) const
{
  return countDRCViolations(
      cell, grid_->gridX(cell), grid_->gridRoundY(cell), cell->getOrient());
}

int PlacementDRC::countDRCViolations(const Node* cell,
                                     const GridX x,
                                     const GridY y,
                                     const odb::dbOrientType& given_orient,
                                     const bool include_fixed_supply_vias) const
{
  const odb::dbOrientType orient
      = auto_mirror_ ? placedOrient(cell, x, y, given_orient) : given_orient;
  int count = 0;
  if (!checkEdgeSpacing(cell, x, y, orient)) {
    ++count;
  }
  if (!checkPadding(cell, x, y)) {
    ++count;
  }
  if (!checkBlockedLayers(cell, x, y, orient)) {
    ++count;
  }
  if (!checkOneSiteGap(cell, x, y)) {
    ++count;
  }
  if (include_fixed_supply_vias && !checkFixedSupplyVias(cell, x, y, orient)) {
    ++count;
  }
  if (pin_rules_ != nullptr) {
    if (!checkTrackAlign(cell, x, y, orient)) {
      ++count;
    }
    if (!checkPinAccess(cell, x, y, orient)) {
      ++count;
    }
  }
  if (!checkMarkerRule(cell, x, y, orient)) {
    ++count;
  }
  return count;
}

namespace {
bool isCrWtBlClass(const Node* cell)
{
  using odb::dbMasterType;

  dbMasterType type = cell->getDbInst()->getMaster()->getType();
  // Use switch so if new types are added we get a compiler warning.
  switch (type.getValue()) {
    case dbMasterType::CORE:
    case dbMasterType::CORE_ANTENNACELL:
    case dbMasterType::CORE_FEEDTHRU:
    case dbMasterType::CORE_TIEHIGH:
    case dbMasterType::CORE_TIELOW:
    case dbMasterType::CORE_WELLTAP:
    case dbMasterType::BLOCK:
    case dbMasterType::BLOCK_BLACKBOX:
    case dbMasterType::BLOCK_SOFT:
      return true;
    case dbMasterType::CORE_SPACER:
    case dbMasterType::ENDCAP:
    case dbMasterType::ENDCAP_PRE:
    case dbMasterType::ENDCAP_POST:
    case dbMasterType::ENDCAP_TOPLEFT:
    case dbMasterType::ENDCAP_TOPRIGHT:
    case dbMasterType::ENDCAP_BOTTOMLEFT:
    case dbMasterType::ENDCAP_BOTTOMRIGHT:
    case dbMasterType::ENDCAP_LEF58_BOTTOMEDGE:
    case dbMasterType::ENDCAP_LEF58_TOPEDGE:
    case dbMasterType::ENDCAP_LEF58_RIGHTEDGE:
    case dbMasterType::ENDCAP_LEF58_LEFTEDGE:
    case dbMasterType::ENDCAP_LEF58_RIGHTBOTTOMEDGE:
    case dbMasterType::ENDCAP_LEF58_LEFTBOTTOMEDGE:
    case dbMasterType::ENDCAP_LEF58_RIGHTTOPEDGE:
    case dbMasterType::ENDCAP_LEF58_LEFTTOPEDGE:
    case dbMasterType::ENDCAP_LEF58_RIGHTBOTTOMCORNER:
    case dbMasterType::ENDCAP_LEF58_LEFTBOTTOMCORNER:
    case dbMasterType::ENDCAP_LEF58_RIGHTTOPCORNER:
    case dbMasterType::ENDCAP_LEF58_LEFTTOPCORNER:
      // These classes are completely ignored by the placer.
    case dbMasterType::COVER:
    case dbMasterType::COVER_BUMP:
    case dbMasterType::RING:
    case dbMasterType::PAD:
    case dbMasterType::PAD_AREAIO:
    case dbMasterType::PAD_INPUT:
    case dbMasterType::PAD_OUTPUT:
    case dbMasterType::PAD_INOUT:
    case dbMasterType::PAD_POWER:
    case dbMasterType::PAD_SPACER:
      return false;
  }
  return false;
}

bool isWellTap(const Node* cell)
{
  odb::dbMasterType type = cell->getDbInst()->getMaster()->getType();
  return type == odb::dbMasterType::CORE_WELLTAP;
}

bool allowOverlap(const Node* cell1, const Node* cell2)
{
  return cell1->isBlock() && cell2->isBlock();
}

bool allowPaddingOverlap(const Node* cell1, const Node* cell2)
{
  return !isCrWtBlClass(cell1) || !isCrWtBlClass(cell2)
         || (isWellTap(cell1) && isWellTap(cell2));
}

}  // namespace

bool PlacementDRC::hasPaddingConflict(const Node* cell,
                                      const Node* padding_cell) const
{
  return cell != nullptr && padding_cell != nullptr && cell != padding_cell
         && !allowPaddingOverlap(cell, padding_cell)
         && !allowOverlap(cell, padding_cell);
}

bool PlacementDRC::checkPadding(const Node* cell) const
{
  return checkPadding(cell, grid_->gridX(cell), grid_->gridRoundY(cell));
}

// CLASSes are grouped as follows
// CR = {CORE, CORE FEEDTHRU, CORE TIEHIGH, CORE TIELOW, CORE ANTENNACELL}
// WT = CORE WELLTAP
// SP = CORE SPACER, ENDCAP *
// BL = BLOCK *

//    CR WT BL SP
// CR  P  P  P  O
// WT  P  O  P  O
// BL  P  P  -  O
// SP  O  O  O  O
//
// P = no padded overlap
// O = no overlap (padding ignored)
// - = no overlap check (overlap allowed)
// The rules apply to both FIXED or PLACED instances

bool PlacementDRC::checkPadding(const Node* cell,
                                const GridX x,
                                const GridY y) const
{
  const GridX cell_x_end = x + grid_->gridWidth(cell);
  const GridY cell_y_end
      = grid_->gridEndY(grid_->gridYToDbu(y) + cell->getHeight());

  // Get the cell's padding requirements
  const GridX left_pad = padding_->padLeft(cell);
  const GridX right_pad = padding_->padRight(cell);
  for (GridX grid_x{x - left_pad}; grid_x < cell_x_end + right_pad; grid_x++) {
    for (GridY grid_y{y}; grid_y < cell_y_end; grid_y++) {
      const Pixel* pixel = grid_->gridPixel(grid_x, grid_y);
      if (pixel == nullptr) {  // at the core edge
        continue;
      }
      if (hasPaddingConflict(cell, pixel->cell)) {
        return false;
      }
      if (hasPaddingConflict(cell, pixel->padding_reserved_by)) {
        return false;
      }
    }
  }
  return true;  // No padding conflicts found
}

bool PlacementDRC::checkOneSiteGap(const Node* cell) const
{
  return checkOneSiteGap(cell, grid_->gridX(cell), grid_->gridRoundY(cell));
}

bool PlacementDRC::checkOneSiteGap(const Node* cell,
                                   const GridX x,
                                   const GridY y) const
{
  if (!disallow_one_site_gap_) {
    return true;
  }
  const GridX x_begin = x - 1;
  const GridY y_begin = y;
  // inclusive search, so we don't add 1 to the end
  const GridX x_finish = x + grid_->gridWidth(cell);
  const GridY y_finish
      = grid_->gridEndY(grid_->gridYToDbu(y) + cell->getHeight());

  auto isAbutted = [this](const GridX x, const GridY y) {
    const Pixel* pixel = grid_->gridPixel(x, y);
    return (pixel == nullptr || pixel->cell);
  };

  auto cellAtSite = [this](const GridX x, const GridY y) {
    const Pixel* pixel = grid_->gridPixel(x, y);
    return (pixel == nullptr || pixel->cell);
  };
  for (GridY y = y_begin; y < y_finish; ++y) {
    // left side
    if (!isAbutted(x_begin, y) && cellAtSite(x_begin - 1, y)) {
      return false;
    }
    // right side
    if (!isAbutted(x_finish, y) && cellAtSite(x_finish + 1, y)) {
      return false;
    }
  }
  return true;
}

// Initialize the edge spacing table from the technology
void PlacementDRC::makeCellEdgeSpacingTable(odb::dbTech* tech)
{
  auto spacing_rules = tech->getCellEdgeSpacingTable();
  if (spacing_rules.empty()) {
    return;
  }
  for (auto rule : spacing_rules) {
    edge_types_indices_.try_emplace(rule->getFirstEdgeType(),
                                    edge_types_indices_.size());
    edge_types_indices_.try_emplace(rule->getSecondEdgeType(),
                                    edge_types_indices_.size());
  }
  // Resize
  const size_t size = edge_types_indices_.size();
  edge_spacing_table_.resize(size);
  for (size_t i = 0; i < size; i++) {
    edge_spacing_table_[i].resize(size, EdgeSpacingEntry(0, false, false));
  }
  // Fill Table
  for (auto rule : spacing_rules) {
    std::string first_edge = rule->getFirstEdgeType();
    std::string second_edge = rule->getSecondEdgeType();
    const int spc = rule->getSpacing();
    const bool exact = rule->isExact();
    const bool except_abutted = rule->isExceptAbutted();
    const EdgeSpacingEntry entry(spc, exact, except_abutted);
    const int idx1 = edge_types_indices_[first_edge];
    const int idx2 = edge_types_indices_[second_edge];
    edge_spacing_table_[idx1][idx2] = entry;
    edge_spacing_table_[idx2][idx1] = entry;
  }
}

// Check if the edge spacing table is populated
bool PlacementDRC::hasCellEdgeSpacingTable() const
{
  return !edge_spacing_table_.empty();
}

// Get the maximum spacing for a given edge type index
int PlacementDRC::getMaxSpacing(const int edge_type_idx) const
{
  return std::max_element(edge_spacing_table_[edge_type_idx].begin(),
                          edge_spacing_table_[edge_type_idx].end())
      ->spc;
}

// Get the index of an edge type from its name
int PlacementDRC::getEdgeTypeIdx(const std::string& edge_type) const
{
  auto it = edge_types_indices_.find(edge_type);
  if (it != edge_types_indices_.end()) {
    return it->second;
  }
  return -1;  // Edge type not found
}

// Convert grid coordinates to DBU coordinates
DbuX PlacementDRC::gridToDbu(const GridX grid_x, const DbuX site_width) const
{
  return DbuX(grid_x.v * site_width.v);
}

}  // namespace dpl
