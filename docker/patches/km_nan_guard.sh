#!/bin/bash
# Applied at image build time to the copy of the sources inside the image (upstream files untouched).
# local_map/include/KM.hpp feeds the ellipse-centre distance matrix to the Hungarian solver; when a
# degenerate cluster yields a NaN ellipse centre, HungarianAlgorithm::step5 never terminates and
# local_map_pub freezes (observed in ~1/3 of runs; gdb backtrace in step5), so obstacle tracking stops
# and the planner works on stale predictions. Replace non-finite distances by a large finite cost.
set -e
f="$1/local_map/include/KM.hpp"
grep -q 'dis\[i\]\[j\] = calculate_dis(input_vector\[i\], last_label_list\[j\]);' "$f"
sed -i 's|dis\[i\]\[j\] = calculate_dis(input_vector\[i\], last_label_list\[j\]);|{ double d_ = calculate_dis(input_vector[i], last_label_list[j]); dis[i][j] = std::isfinite(d_) ? d_ : 1e6; } /* osrr: NaN guard */|' "$f"
grep -n 'osrr: NaN guard' "$f"
