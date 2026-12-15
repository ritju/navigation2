from pathlib import Path
import sys


def insert_once(source, anchor, replacement):
    if source.count(anchor) != 1:
        raise ValueError(f"Expected exactly one source anchor {anchor!r}")
    return source.replace(anchor, replacement)


source_path, destination = map(Path, sys.argv[1:])
source = source_path.read_text()
source = insert_once(source, "#include <chrono>", "#include <chrono>\n#include <iostream>")
source = insert_once(
    source,
    "  nav2_costmap_2d::LayeredCostmap layers(global_frame, false, false);",
    """  nav2_costmap_2d::LayeredCostmap layers(global_frame, false, false);
  layers.resizeMap(10, 10, 1.0, 0.0, 0.0);""",
)
source = insert_once(
    source,
    "\n}\n\nvoid TestNode::createTFBroadcaster",
    """
  double min_x = 2.0, min_y = 2.0, max_x = 5.0, max_y = 5.0;
  std::cout << "BOUNDS,input," << min_x << ',' << min_y << ',' << max_x << ',' << max_y << '\\n';
  keepout_filter_->updateBounds(0.0, 0.0, 0.0, &min_x, &min_y, &max_x, &max_y);
  std::cout << "BOUNDS,output," << min_x << ',' << min_y << ',' << max_x << ',' << max_y << '\\n';
}

void TestNode::createTFBroadcaster""",
)
source = insert_once(
    source,
    "  bool is_checked;",
    "  bool is_checked;\n  static int sample = 0;\n  ++sample;",
)
source = insert_once(
    source,
    """      if (!is_checked) {
        EXPECT_EQ(master_grid_->getCost(x, y), free_value);
      }""",
    """      if (!is_checked) {
        EXPECT_EQ(master_grid_->getCost(x, y), free_value);
      }
      std::cout << "GRID," << sample << ',' << x << ',' << y << ','
                << static_cast<int>(master_grid_->getCost(x, y)) << ','
                << static_cast<int>(is_checked ? keepout_value : free_value) << '\\n';""",
)
destination.write_text(source)
