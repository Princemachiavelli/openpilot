#include "tools/jotpluggler/app.h"
#include "tools/jotpluggler/common.h"

#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include "nlohmann/json.hpp"

namespace fs = std::filesystem;

namespace {

std::string curve_color_hex(const std::array<uint8_t, 3> &color) {
  std::ostringstream hex;
  hex << "#" << std::hex << std::setfill('0')
      << std::setw(2) << static_cast<int>(color[0])
      << std::setw(2) << static_cast<int>(color[1])
      << std::setw(2) << static_cast<int>(color[2]);
  return hex.str();
}

nlohmann::json curve_to_json(const Curve &curve) {
  nlohmann::json obj = {
    {"name", curve.name},
    {"color", curve_color_hex(curve.color)},
  };
  if (curve.derivative) {
    obj["transform"] = "derivative";
    if (curve.derivative_dt > 0.0) {
      obj["derivative_dt"] = curve.derivative_dt;
    }
  } else if (std::abs(curve.value_scale - 1.0) > 1.0e-9 || std::abs(curve.value_offset) > 1.0e-9) {
    obj["transform"] = "scale";
    obj["scale"] = curve.value_scale;
    obj["offset"] = curve.value_offset;
  }
  if (curve.custom_python.has_value()) {
    obj["custom_python"] = {
      {"linked_source", curve.custom_python->linked_source},
      {"additional_sources", curve.custom_python->additional_sources},
      {"globals_code", curve.custom_python->globals_code},
      {"function_code", curve.custom_python->function_code},
    };
  }
  return obj;
}

nlohmann::json workspace_node_to_json(const WorkspaceNode &node, const WorkspaceTab &tab) {
  if (node.is_pane) {
    if (node.pane_index < 0 || node.pane_index >= static_cast<int>(tab.panes.size())) {
      return nullptr;
    }
    const Pane &pane = tab.panes[static_cast<size_t>(node.pane_index)];
    nlohmann::json obj = {
      {"title", pane.title.empty() ? std::string("...") : pane.title},
    };
    if (pane.kind == PaneKind::Map) {
      obj["kind"] = "map";
    } else if (pane.kind == PaneKind::Thumbnail) {
      obj["kind"] = "thumbnail";
    } else if (pane.kind == PaneKind::Camera) {
      obj["kind"] = "camera";
      obj["camera_view"] = camera_view_spec(pane.camera_view).layout_name;
    }
    if (pane.range.valid) {
      obj["range"] = {
        {"left", pane.range.left}, {"right", pane.range.right},
        {"top", pane.range.top}, {"bottom", pane.range.bottom},
      };
    }
    if (pane.range.has_y_limit_min || pane.range.has_y_limit_max) {
      nlohmann::json limits = nlohmann::json::object();
      if (pane.range.has_y_limit_min) {
        limits["min"] = pane.range.y_limit_min;
      }
      if (pane.range.has_y_limit_max) {
        limits["max"] = pane.range.y_limit_max;
      }
      obj["y_limits"] = std::move(limits);
    }
    nlohmann::json curves = nlohmann::json::array();
    for (const Curve &curve : pane.curves) {
      if (!curve.runtime_only) {
        curves.push_back(curve_to_json(curve));
      }
    }
    obj["curves"] = std::move(curves);
    return obj;
  }

  if (node.children.empty()) return nullptr;
  nlohmann::json sizes = nlohmann::json::array();
  for (size_t i = 0; i < node.children.size(); ++i) {
    sizes.push_back(i < node.sizes.size() ? static_cast<double>(node.sizes[i])
                                          : 1.0 / static_cast<double>(node.children.size()));
  }
  nlohmann::json children = nlohmann::json::array();
  for (const WorkspaceNode &child : node.children) {
    children.push_back(workspace_node_to_json(child, tab));
  }
  return {
    {"split", node.orientation == SplitOrientation::Horizontal ? "horizontal" : "vertical"},
    {"sizes", std::move(sizes)},
    {"children", std::move(children)},
  };
}

}  // namespace

void save_layout_json(const SketchLayout &layout, const fs::path &path) {
  ensure_parent_dir(path);
  nlohmann::json tabs = nlohmann::json::array();
  for (const WorkspaceTab &tab : layout.tabs) {
    tabs.push_back({
      {"name", tab.tab_name},
      {"root", workspace_node_to_json(tab.root, tab)},
    });
  }
  const nlohmann::json root = {
    {"current_tab_index", std::clamp(layout.current_tab_index, 0, std::max(0, static_cast<int>(layout.tabs.size()) - 1))},
    {"tabs", std::move(tabs)},
  };
  write_file_or_throw(path, root.dump() + "\n");
}
