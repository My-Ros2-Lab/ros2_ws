from moveit_configs_utils import MoveItConfigsBuilder
from ament_index_python.packages import get_package_share_directory
import os
import yaml

# Build the config (this loads robot description, kinematics, joint limits, etc.)
moveit_config = MoveItConfigsBuilder(
    "panda",
    package_name="moveit_resources_panda_moveit_config"
).planning_pipelines(pipelines=["ompl"]).to_moveit_configs()

# Flatten everything into one dictionary
params = moveit_config.to_dict()

# Debug: see what keys we got
print("Keys from to_dict():", list(params.keys()))

# Fix: if OMPL keys leaked to root level, nest them under "ompl"
known_keys = {
    'robot_description', 'robot_description_semantic',
    'robot_description_kinematics', 'robot_description_planning',
    'joint_limits', 'planning_pipelines', 'cartesian_limits'
}
ompl_keys = [k for k in params.keys() if k not in known_keys]

if ompl_keys:
    print("Fixing: moving these root keys under 'ompl':", ompl_keys)
    ompl_cfg = {k: params.pop(k) for k in ompl_keys}
    params["ompl"] = ompl_cfg

# Ensure planning_pipelines list is set
params["planning_pipelines"] = ["ompl"]

print("Final top-level keys:", list(params.keys()))

# Save to YAML
with open('/tmp/moveit_params.yaml', 'w') as f:
    yaml.dump(params, f, default_flow_style=False)

print("\n✅ Saved to /tmp/moveit_params.yaml")
print("Run your node with:")
print("  ros2 run my_robot_pkg arm_planner --ros-args --params-file /tmp/moveit_params.yaml")