#!/usr/bin/env bash
# Main comparison: Random vs Adaptive, 50 runs each, seeds 11/23/37, both families.
# Seeds are interleaved across families so a stop midway leaves balanced data.
# The runner resumes completed runs, so re-running this script continues.
# (no set -u: the ROS setup scripts read unset variables)
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
for seed in 11 23 37; do
  for family in dilemma occluded; do
    echo "$(date '+%F %T') start family=$family seed=$seed"
    python3 scripts/run_risk_search.py --config "config/risk_search_${family}.yaml" \
      --output-dir "data/experiments/main_${family}" --seeds "$seed"
    echo "$(date '+%F %T') end family=$family seed=$seed exit=$?"
  done
done
echo "$(date '+%F %T') all done"
