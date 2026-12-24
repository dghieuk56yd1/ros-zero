# Phụ lục: toàn bộ tham số YAML của 3 repo

Trang này do `docs/scripts/gen_yaml_appendix.py` sinh từ `_references/`, **không sửa tay**. Mỗi dòng có dạng `khóa.lồng.nhau = giá trị`; chú thích và đơn vị nằm trong file gốc.

## esp32-4wd-amr-ros2-humble

### `map_1797015747.yaml`

Nguồn: `_references/esp32-4wd-amr-ros2-humble/ros2_ws/map_1797015747.yaml` (7 tham số)

```text
image = 'map_1797015747.pgm'
mode = 'trinary'
resolution = 0.05
origin = [-3.3, -3.79, 0]
negate = 0
occupied_thresh = 0.65
free_thresh = 0.25
```

### `mapper_params_handheld.yaml`

Nguồn: `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_handheld.yaml` (54 tham số)

```text
slam_toolbox.ros__parameters.solver_plugin = 'solver_plugins::CeresSolver'
slam_toolbox.ros__parameters.ceres_linear_solver = 'SPARSE_NORMAL_CHOLESKY'
slam_toolbox.ros__parameters.ceres_preconditioner = 'SCHUR_JACOBI'
slam_toolbox.ros__parameters.ceres_trust_strategy = 'LEVENBERG_MARQUARDT'
slam_toolbox.ros__parameters.ceres_dogleg_type = 'TRADITIONAL_DOGLEG'
slam_toolbox.ros__parameters.ceres_loss_function = 'None'
slam_toolbox.ros__parameters.odom_frame = 'odom'
slam_toolbox.ros__parameters.map_frame = 'map'
slam_toolbox.ros__parameters.base_frame = 'base_footprint'
slam_toolbox.ros__parameters.scan_topic = '/scan'
slam_toolbox.ros__parameters.use_map_saver = True
slam_toolbox.ros__parameters.mode = 'mapping'
slam_toolbox.ros__parameters.debug_logging = False
slam_toolbox.ros__parameters.throttle_scans = 1
slam_toolbox.ros__parameters.transform_publish_period = 0.02
slam_toolbox.ros__parameters.map_update_interval = 3.0
slam_toolbox.ros__parameters.resolution = 0.05
slam_toolbox.ros__parameters.min_laser_range = 0.12
slam_toolbox.ros__parameters.max_laser_range = 8.0
slam_toolbox.ros__parameters.minimum_time_interval = 0.3
slam_toolbox.ros__parameters.transform_timeout = 0.5
slam_toolbox.ros__parameters.tf_buffer_duration = 30.0
slam_toolbox.ros__parameters.stack_size_to_use = 40000000
slam_toolbox.ros__parameters.enable_interactive_mode = True
slam_toolbox.ros__parameters.use_scan_matching = True
slam_toolbox.ros__parameters.use_scan_barycenter = True
slam_toolbox.ros__parameters.minimum_travel_distance = 0.0
slam_toolbox.ros__parameters.minimum_travel_heading = 0.0
slam_toolbox.ros__parameters.scan_buffer_size = 10
slam_toolbox.ros__parameters.scan_buffer_maximum_scan_distance = 10.0
slam_toolbox.ros__parameters.link_match_minimum_response_fine = 0.1
slam_toolbox.ros__parameters.link_scan_maximum_distance = 1.5
slam_toolbox.ros__parameters.loop_search_maximum_distance = 3.0
slam_toolbox.ros__parameters.do_loop_closing = True
slam_toolbox.ros__parameters.loop_match_minimum_chain_size = 10
slam_toolbox.ros__parameters.loop_match_maximum_variance_coarse = 3.0
slam_toolbox.ros__parameters.loop_match_minimum_response_coarse = 0.35
slam_toolbox.ros__parameters.loop_match_minimum_response_fine = 0.45
slam_toolbox.ros__parameters.correlation_search_space_dimension = 0.8
slam_toolbox.ros__parameters.correlation_search_space_resolution = 0.01
slam_toolbox.ros__parameters.correlation_search_space_smear_deviation = 0.1
slam_toolbox.ros__parameters.loop_search_space_dimension = 8.0
slam_toolbox.ros__parameters.loop_search_space_resolution = 0.05
slam_toolbox.ros__parameters.loop_search_space_smear_deviation = 0.03
slam_toolbox.ros__parameters.distance_variance_penalty = 0.5
slam_toolbox.ros__parameters.angle_variance_penalty = 1.0
slam_toolbox.ros__parameters.fine_search_angle_offset = 0.00349
slam_toolbox.ros__parameters.coarse_search_angle_offset = 0.349
slam_toolbox.ros__parameters.coarse_angle_resolution = 0.0349
slam_toolbox.ros__parameters.minimum_angle_penalty = 0.9
slam_toolbox.ros__parameters.minimum_distance_penalty = 0.5
slam_toolbox.ros__parameters.use_response_expansion = True
slam_toolbox.ros__parameters.min_pass_through = 2
slam_toolbox.ros__parameters.occupancy_threshold = 0.1
```

### `mapper_params_online_async.yaml`

Nguồn: `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/mapper_params_online_async.yaml` (54 tham số)

```text
slam_toolbox.ros__parameters.solver_plugin = 'solver_plugins::CeresSolver'
slam_toolbox.ros__parameters.ceres_linear_solver = 'SPARSE_NORMAL_CHOLESKY'
slam_toolbox.ros__parameters.ceres_preconditioner = 'SCHUR_JACOBI'
slam_toolbox.ros__parameters.ceres_trust_strategy = 'LEVENBERG_MARQUARDT'
slam_toolbox.ros__parameters.ceres_dogleg_type = 'TRADITIONAL_DOGLEG'
slam_toolbox.ros__parameters.ceres_loss_function = 'None'
slam_toolbox.ros__parameters.odom_frame = 'odom'
slam_toolbox.ros__parameters.map_frame = 'map'
slam_toolbox.ros__parameters.base_frame = 'base_footprint'
slam_toolbox.ros__parameters.scan_topic = '/scan'
slam_toolbox.ros__parameters.use_map_saver = True
slam_toolbox.ros__parameters.mode = 'mapping'
slam_toolbox.ros__parameters.debug_logging = False
slam_toolbox.ros__parameters.throttle_scans = 1
slam_toolbox.ros__parameters.transform_publish_period = 0.02
slam_toolbox.ros__parameters.map_update_interval = 3.0
slam_toolbox.ros__parameters.resolution = 0.05
slam_toolbox.ros__parameters.min_laser_range = 0.12
slam_toolbox.ros__parameters.max_laser_range = 8.0
slam_toolbox.ros__parameters.minimum_time_interval = 0.5
slam_toolbox.ros__parameters.transform_timeout = 0.5
slam_toolbox.ros__parameters.tf_buffer_duration = 30.0
slam_toolbox.ros__parameters.stack_size_to_use = 40000000
slam_toolbox.ros__parameters.enable_interactive_mode = True
slam_toolbox.ros__parameters.use_scan_matching = True
slam_toolbox.ros__parameters.use_scan_barycenter = True
slam_toolbox.ros__parameters.minimum_travel_distance = 0.2
slam_toolbox.ros__parameters.minimum_travel_heading = 0.1
slam_toolbox.ros__parameters.scan_buffer_size = 10
slam_toolbox.ros__parameters.scan_buffer_maximum_scan_distance = 10.0
slam_toolbox.ros__parameters.link_match_minimum_response_fine = 0.1
slam_toolbox.ros__parameters.link_scan_maximum_distance = 1.5
slam_toolbox.ros__parameters.loop_search_maximum_distance = 3.0
slam_toolbox.ros__parameters.do_loop_closing = True
slam_toolbox.ros__parameters.loop_match_minimum_chain_size = 10
slam_toolbox.ros__parameters.loop_match_maximum_variance_coarse = 3.0
slam_toolbox.ros__parameters.loop_match_minimum_response_coarse = 0.35
slam_toolbox.ros__parameters.loop_match_minimum_response_fine = 0.45
slam_toolbox.ros__parameters.correlation_search_space_dimension = 0.5
slam_toolbox.ros__parameters.correlation_search_space_resolution = 0.01
slam_toolbox.ros__parameters.correlation_search_space_smear_deviation = 0.1
slam_toolbox.ros__parameters.loop_search_space_dimension = 8.0
slam_toolbox.ros__parameters.loop_search_space_resolution = 0.05
slam_toolbox.ros__parameters.loop_search_space_smear_deviation = 0.03
slam_toolbox.ros__parameters.distance_variance_penalty = 0.5
slam_toolbox.ros__parameters.angle_variance_penalty = 1.0
slam_toolbox.ros__parameters.fine_search_angle_offset = 0.00349
slam_toolbox.ros__parameters.coarse_search_angle_offset = 0.349
slam_toolbox.ros__parameters.coarse_angle_resolution = 0.0349
slam_toolbox.ros__parameters.minimum_angle_penalty = 0.9
slam_toolbox.ros__parameters.minimum_distance_penalty = 0.5
slam_toolbox.ros__parameters.use_response_expansion = True
slam_toolbox.ros__parameters.min_pass_through = 2
slam_toolbox.ros__parameters.occupancy_threshold = 0.1
```

### `nav2_params.yaml`

Nguồn: `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params.yaml` (210 tham số)

```text
amcl.ros__parameters.use_sim_time = False
amcl.ros__parameters.alpha1 = 0.2
amcl.ros__parameters.alpha2 = 0.2
amcl.ros__parameters.alpha3 = 0.2
amcl.ros__parameters.alpha4 = 0.2
amcl.ros__parameters.alpha5 = 0.2
amcl.ros__parameters.base_frame_id = 'base_footprint'
amcl.ros__parameters.beam_skip_distance = 0.5
amcl.ros__parameters.beam_skip_error_threshold = 0.9
amcl.ros__parameters.beam_skip_threshold = 0.3
amcl.ros__parameters.do_beamskip = False
amcl.ros__parameters.global_frame_id = 'map'
amcl.ros__parameters.lambda_short = 0.1
amcl.ros__parameters.laser_likelihood_max_dist = 2.0
amcl.ros__parameters.laser_max_range = 8.0
amcl.ros__parameters.laser_min_range = 0.1
amcl.ros__parameters.laser_model_type = 'likelihood_field'
amcl.ros__parameters.max_beams = 60
amcl.ros__parameters.max_particles = 2000
amcl.ros__parameters.min_particles = 500
amcl.ros__parameters.odom_frame_id = 'odom'
amcl.ros__parameters.pf_err = 0.05
amcl.ros__parameters.pf_z = 0.99
amcl.ros__parameters.recovery_alpha_fast = 0.0
amcl.ros__parameters.recovery_alpha_slow = 0.0
amcl.ros__parameters.resample_interval = 1
amcl.ros__parameters.robot_model_type = 'nav2_amcl::DifferentialMotionModel'
amcl.ros__parameters.save_pose_rate = 0.5
amcl.ros__parameters.sigma_hit = 0.2
amcl.ros__parameters.tf_broadcast = True
amcl.ros__parameters.transform_tolerance = 0.5
amcl.ros__parameters.update_min_a = 0.15
amcl.ros__parameters.update_min_d = 0.1
amcl.ros__parameters.z_hit = 0.5
amcl.ros__parameters.z_max = 0.05
amcl.ros__parameters.z_rand = 0.5
amcl.ros__parameters.z_short = 0.05
amcl.ros__parameters.scan_topic = 'scan'
amcl.ros__parameters.set_initial_pose = True
amcl.ros__parameters.initial_pose.x = 0.0
amcl.ros__parameters.initial_pose.y = 0.0
amcl.ros__parameters.initial_pose.z = 0.0
amcl.ros__parameters.initial_pose.yaw = 0.0
bt_navigator.ros__parameters.use_sim_time = False
bt_navigator.ros__parameters.global_frame = 'map'
bt_navigator.ros__parameters.robot_base_frame = 'base_footprint'
bt_navigator.ros__parameters.odom_topic = '/odom'
bt_navigator.ros__parameters.transform_tolerance = 0.5
bt_navigator.ros__parameters.bt_loop_duration = 10
bt_navigator.ros__parameters.default_server_timeout = 20
bt_navigator.ros__parameters.wait_for_service_timeout = 1000
bt_navigator.ros__parameters.plugin_lib_names = ['nav2_compute_path_to_pose_action_bt_node', 'nav2_compute_path_through_poses_action_bt_node', 'nav2_smooth_path_action_bt_node', 'nav2_follow_path_action_bt_node', 'nav2_spin_action_bt_node', 'nav2_wait_action_bt_node', 'nav2_assisted_teleop_action_bt_node', 'nav2_back_up_action_bt_node', 'nav2_drive_on_heading_bt_node', 'nav2_clear_costmap_service_bt_node', 'nav2_is_stuck_condition_bt_node', 'nav2_goal_reached_condition_bt_node', 'nav2_goal_updated_condition_bt_node', 'nav2_globally_updated_goal_condition_bt_node', 'nav2_is_path_valid_condition_bt_node', 'nav2_initial_pose_received_condition_bt_node', 'nav2_reinitialize_global_localization_service_bt_node', 'nav2_rate_controller_bt_node', 'nav2_distance_controller_bt_node', 'nav2_speed_controller_bt_node', 'nav2_truncate_path_action_bt_node', 'nav2_truncate_path_local_action_bt_node', 'nav2_goal_updater_node_bt_node', 'nav2_recovery_node_bt_node', 'nav2_pipeline_sequence_bt_node', 'nav2_round_robin_node_bt_node', 'nav2_transform_available_condition_bt_node', 'nav2_time_expired_condition_bt_node', 'nav2_path_expiring_timer_condition', 'nav2_distance_traveled_condition_bt_node', 'nav2_single_trigger_bt_node', 'nav2_goal_updated_controller_bt_node', 'nav2_is_battery_low_condition_bt_node', 'nav2_navigate_through_poses_action_bt_node', 'nav2_navigate_to_pose_action_bt_node', 'nav2_remove_passed_goals_action_bt_node', 'nav2_planner_selector_bt_node', 'nav2_controller_selector_bt_node', 'nav2_goal_checker_selector_bt_node', 'nav2_controller_cancel_bt_node', 'nav2_path_longer_on_approach_bt_node', 'nav2_wait_cancel_bt_node', 'nav2_spin_cancel_bt_node', 'nav2_back_up_cancel_bt_node', 'nav2_assisted_teleop_cancel_bt_node', 'nav2_drive_on_heading_cancel_bt_node', 'nav2_is_battery_charging_condition_bt_node']
bt_navigator_navigate_through_poses_rclcpp_node.ros__parameters.use_sim_time = False
bt_navigator_navigate_to_pose_rclcpp_node.ros__parameters.use_sim_time = False
controller_server.ros__parameters.use_sim_time = False
controller_server.ros__parameters.controller_frequency = 10.0
controller_server.ros__parameters.min_x_velocity_threshold = 0.001
controller_server.ros__parameters.min_y_velocity_threshold = 0.5
controller_server.ros__parameters.min_theta_velocity_threshold = 0.001
controller_server.ros__parameters.failure_tolerance = 0.3
controller_server.ros__parameters.progress_checker_plugin = 'progress_checker'
controller_server.ros__parameters.goal_checker_plugins = ['general_goal_checker']
controller_server.ros__parameters.controller_plugins = ['FollowPath']
controller_server.ros__parameters.progress_checker.plugin = 'nav2_controller::SimpleProgressChecker'
controller_server.ros__parameters.progress_checker.required_movement_radius = 0.5
controller_server.ros__parameters.progress_checker.movement_time_allowance = 10.0
controller_server.ros__parameters.general_goal_checker.stateful = True
controller_server.ros__parameters.general_goal_checker.plugin = 'nav2_controller::SimpleGoalChecker'
controller_server.ros__parameters.general_goal_checker.xy_goal_tolerance = 0.15
controller_server.ros__parameters.general_goal_checker.yaw_goal_tolerance = 3.14
controller_server.ros__parameters.FollowPath.plugin = 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'
controller_server.ros__parameters.FollowPath.desired_linear_vel = 0.2
controller_server.ros__parameters.FollowPath.lookahead_dist = 0.4
controller_server.ros__parameters.FollowPath.min_lookahead_dist = 0.25
controller_server.ros__parameters.FollowPath.max_lookahead_dist = 0.7
controller_server.ros__parameters.FollowPath.lookahead_time = 1.5
controller_server.ros__parameters.FollowPath.use_velocity_scaled_lookahead_dist = True
controller_server.ros__parameters.FollowPath.rotate_to_heading_angular_vel = 0.4
controller_server.ros__parameters.FollowPath.use_rotate_to_heading = False
controller_server.ros__parameters.FollowPath.rotate_to_heading_min_angle = 0.785
controller_server.ros__parameters.FollowPath.max_angular_accel = 2.0
controller_server.ros__parameters.FollowPath.allow_reversing = False
controller_server.ros__parameters.FollowPath.transform_tolerance = 0.5
controller_server.ros__parameters.FollowPath.min_approach_linear_velocity = 0.05
controller_server.ros__parameters.FollowPath.approach_velocity_scaling_dist = 0.4
controller_server.ros__parameters.FollowPath.use_collision_detection = True
controller_server.ros__parameters.FollowPath.max_allowed_time_to_collision_up_to_carrot = 1.0
controller_server.ros__parameters.FollowPath.use_regulated_linear_velocity_scaling = True
controller_server.ros__parameters.FollowPath.regulated_linear_scaling_min_radius = 0.9
controller_server.ros__parameters.FollowPath.regulated_linear_scaling_min_speed = 0.1
controller_server.ros__parameters.FollowPath.use_cost_regulated_linear_velocity_scaling = False
controller_server.ros__parameters.FollowPath.cost_scaling_dist = 0.3
controller_server.ros__parameters.FollowPath.cost_scaling_gain = 1.0
controller_server.ros__parameters.FollowPath.inflation_cost_scaling_factor = 10.0
controller_server.ros__parameters.FollowPath.max_robot_pose_search_dist = 10.0
controller_server.ros__parameters.FollowPath.use_interpolation = True
local_costmap.local_costmap.ros__parameters.use_sim_time = False
local_costmap.local_costmap.ros__parameters.update_frequency = 5.0
local_costmap.local_costmap.ros__parameters.publish_frequency = 2.0
local_costmap.local_costmap.ros__parameters.global_frame = 'odom'
local_costmap.local_costmap.ros__parameters.robot_base_frame = 'base_footprint'
local_costmap.local_costmap.ros__parameters.transform_tolerance = 0.5
local_costmap.local_costmap.ros__parameters.rolling_window = True
local_costmap.local_costmap.ros__parameters.width = 3
local_costmap.local_costmap.ros__parameters.height = 3
local_costmap.local_costmap.ros__parameters.resolution = 0.05
local_costmap.local_costmap.ros__parameters.footprint = '[[0.245, 0.12], [0.245, -0.12], [-0.065, -0.12], [-0.065, 0.12]]'
local_costmap.local_costmap.ros__parameters.footprint_padding = 0.01
local_costmap.local_costmap.ros__parameters.plugins = ['obstacle_layer', 'inflation_layer']
local_costmap.local_costmap.ros__parameters.obstacle_layer.plugin = 'nav2_costmap_2d::ObstacleLayer'
local_costmap.local_costmap.ros__parameters.obstacle_layer.enabled = True
local_costmap.local_costmap.ros__parameters.obstacle_layer.observation_sources = 'scan'
local_costmap.local_costmap.ros__parameters.obstacle_layer.scan.topic = '/scan'
local_costmap.local_costmap.ros__parameters.obstacle_layer.scan.max_obstacle_height = 2.0
local_costmap.local_costmap.ros__parameters.obstacle_layer.scan.clearing = True
local_costmap.local_costmap.ros__parameters.obstacle_layer.scan.marking = True
local_costmap.local_costmap.ros__parameters.obstacle_layer.scan.data_type = 'LaserScan'
local_costmap.local_costmap.ros__parameters.obstacle_layer.scan.raytrace_max_range = 3.0
local_costmap.local_costmap.ros__parameters.obstacle_layer.scan.raytrace_min_range = 0.0
local_costmap.local_costmap.ros__parameters.obstacle_layer.scan.obstacle_max_range = 2.5
local_costmap.local_costmap.ros__parameters.obstacle_layer.scan.obstacle_min_range = 0.0
local_costmap.local_costmap.ros__parameters.inflation_layer.plugin = 'nav2_costmap_2d::InflationLayer'
local_costmap.local_costmap.ros__parameters.inflation_layer.cost_scaling_factor = 10.0
local_costmap.local_costmap.ros__parameters.inflation_layer.inflation_radius = 0.13
local_costmap.local_costmap.ros__parameters.always_send_full_costmap = True
global_costmap.global_costmap.ros__parameters.use_sim_time = False
global_costmap.global_costmap.ros__parameters.update_frequency = 1.0
global_costmap.global_costmap.ros__parameters.publish_frequency = 1.0
global_costmap.global_costmap.ros__parameters.global_frame = 'map'
global_costmap.global_costmap.ros__parameters.robot_base_frame = 'base_footprint'
global_costmap.global_costmap.ros__parameters.transform_tolerance = 0.5
global_costmap.global_costmap.ros__parameters.footprint = '[[0.245, 0.12], [0.245, -0.12], [-0.065, -0.12], [-0.065, 0.12]]'
global_costmap.global_costmap.ros__parameters.footprint_padding = 0.01
global_costmap.global_costmap.ros__parameters.resolution = 0.05
global_costmap.global_costmap.ros__parameters.track_unknown_space = True
global_costmap.global_costmap.ros__parameters.plugins = ['static_layer', 'obstacle_layer', 'inflation_layer']
global_costmap.global_costmap.ros__parameters.static_layer.plugin = 'nav2_costmap_2d::StaticLayer'
global_costmap.global_costmap.ros__parameters.static_layer.map_subscribe_transient_local = True
global_costmap.global_costmap.ros__parameters.obstacle_layer.plugin = 'nav2_costmap_2d::ObstacleLayer'
global_costmap.global_costmap.ros__parameters.obstacle_layer.enabled = True
global_costmap.global_costmap.ros__parameters.obstacle_layer.observation_sources = 'scan'
global_costmap.global_costmap.ros__parameters.obstacle_layer.scan.topic = '/scan'
global_costmap.global_costmap.ros__parameters.obstacle_layer.scan.max_obstacle_height = 2.0
global_costmap.global_costmap.ros__parameters.obstacle_layer.scan.clearing = True
global_costmap.global_costmap.ros__parameters.obstacle_layer.scan.marking = True
global_costmap.global_costmap.ros__parameters.obstacle_layer.scan.data_type = 'LaserScan'
global_costmap.global_costmap.ros__parameters.obstacle_layer.scan.raytrace_max_range = 3.0
global_costmap.global_costmap.ros__parameters.obstacle_layer.scan.raytrace_min_range = 0.0
global_costmap.global_costmap.ros__parameters.obstacle_layer.scan.obstacle_max_range = 2.5
global_costmap.global_costmap.ros__parameters.obstacle_layer.scan.obstacle_min_range = 0.0
global_costmap.global_costmap.ros__parameters.inflation_layer.plugin = 'nav2_costmap_2d::InflationLayer'
global_costmap.global_costmap.ros__parameters.inflation_layer.cost_scaling_factor = 10.0
global_costmap.global_costmap.ros__parameters.inflation_layer.inflation_radius = 0.13
global_costmap.global_costmap.ros__parameters.always_send_full_costmap = True
map_server.ros__parameters.use_sim_time = False
map_server.ros__parameters.yaml_filename = ''
map_saver.ros__parameters.use_sim_time = False
map_saver.ros__parameters.save_map_timeout = 5.0
map_saver.ros__parameters.free_thresh_default = 0.25
map_saver.ros__parameters.occupied_thresh_default = 0.65
map_saver.ros__parameters.map_subscribe_transient_local = True
planner_server.ros__parameters.use_sim_time = False
planner_server.ros__parameters.expected_planner_frequency = 20.0
planner_server.ros__parameters.planner_plugins = ['GridBased']
planner_server.ros__parameters.GridBased.plugin = 'nav2_navfn_planner/NavfnPlanner'
planner_server.ros__parameters.GridBased.tolerance = 0.5
planner_server.ros__parameters.GridBased.use_astar = False
planner_server.ros__parameters.GridBased.allow_unknown = True
smoother_server.ros__parameters.use_sim_time = False
smoother_server.ros__parameters.smoother_plugins = ['simple_smoother']
smoother_server.ros__parameters.simple_smoother.plugin = 'nav2_smoother::SimpleSmoother'
smoother_server.ros__parameters.simple_smoother.tolerance = 1e-10
smoother_server.ros__parameters.simple_smoother.max_its = 1000
smoother_server.ros__parameters.simple_smoother.do_refinement = True
behavior_server.ros__parameters.use_sim_time = False
behavior_server.ros__parameters.costmap_topic = 'local_costmap/costmap_raw'
behavior_server.ros__parameters.footprint_topic = 'local_costmap/published_footprint'
behavior_server.ros__parameters.cycle_frequency = 10.0
behavior_server.ros__parameters.behavior_plugins = ['spin', 'backup', 'drive_on_heading', 'assisted_teleop', 'wait']
behavior_server.ros__parameters.spin.plugin = 'nav2_behaviors/Spin'
behavior_server.ros__parameters.backup.plugin = 'nav2_behaviors/BackUp'
behavior_server.ros__parameters.drive_on_heading.plugin = 'nav2_behaviors/DriveOnHeading'
behavior_server.ros__parameters.wait.plugin = 'nav2_behaviors/Wait'
behavior_server.ros__parameters.assisted_teleop.plugin = 'nav2_behaviors/AssistedTeleop'
behavior_server.ros__parameters.global_frame = 'odom'
behavior_server.ros__parameters.robot_base_frame = 'base_footprint'
behavior_server.ros__parameters.transform_tolerance = 0.5
behavior_server.ros__parameters.simulate_ahead_time = 2.0
behavior_server.ros__parameters.max_rotational_vel = 0.4
behavior_server.ros__parameters.min_rotational_vel = 0.4
behavior_server.ros__parameters.rotational_acc_lim = 2.0
waypoint_follower.ros__parameters.use_sim_time = False
waypoint_follower.ros__parameters.loop_rate = 20
waypoint_follower.ros__parameters.stop_on_failure = False
waypoint_follower.ros__parameters.waypoint_task_executor_plugin = 'wait_at_waypoint'
waypoint_follower.ros__parameters.wait_at_waypoint.plugin = 'nav2_waypoint_follower::WaitAtWaypoint'
waypoint_follower.ros__parameters.wait_at_waypoint.enabled = True
waypoint_follower.ros__parameters.wait_at_waypoint.waypoint_pause_duration = 200
velocity_smoother.ros__parameters.use_sim_time = False
velocity_smoother.ros__parameters.smoothing_frequency = 20.0
velocity_smoother.ros__parameters.scale_velocities = False
velocity_smoother.ros__parameters.feedback = 'OPEN_LOOP'
velocity_smoother.ros__parameters.max_velocity = [0.3, 0.0, 0.4]
velocity_smoother.ros__parameters.min_velocity = [-0.3, 0.0, -0.4]
velocity_smoother.ros__parameters.max_accel = [0.8, 0.0, 2.0]
velocity_smoother.ros__parameters.max_decel = [-1.0, 0.0, -2.5]
velocity_smoother.ros__parameters.odom_topic = 'odom'
velocity_smoother.ros__parameters.odom_duration = 0.1
velocity_smoother.ros__parameters.deadband_velocity = [0.0, 0.0, 0.0]
velocity_smoother.ros__parameters.velocity_timeout = 1.0
```

### `nav2_params_no_encoder.yaml`

Nguồn: `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_bringup/config/nav2_params_no_encoder.yaml` (24 tham số)

```text
bt_navigator.ros__parameters.transform_tolerance = 1.0
controller_server.ros__parameters.progress_checker.required_movement_radius = 0.3
controller_server.ros__parameters.progress_checker.movement_time_allowance = 20.0
controller_server.ros__parameters.general_goal_checker.xy_goal_tolerance = 0.2
controller_server.ros__parameters.general_goal_checker.yaw_goal_tolerance = 0.35
controller_server.ros__parameters.FollowPath.desired_linear_vel = 0.1
controller_server.ros__parameters.FollowPath.lookahead_dist = 0.35
controller_server.ros__parameters.FollowPath.use_velocity_scaled_lookahead_dist = False
controller_server.ros__parameters.FollowPath.rotate_to_heading_angular_vel = 0.3
controller_server.ros__parameters.FollowPath.max_angular_accel = 0.6
controller_server.ros__parameters.FollowPath.transform_tolerance = 1.0
controller_server.ros__parameters.FollowPath.min_approach_linear_velocity = 0.04
controller_server.ros__parameters.FollowPath.regulated_linear_scaling_min_speed = 0.06
local_costmap.local_costmap.ros__parameters.global_frame = 'map'
local_costmap.local_costmap.ros__parameters.transform_tolerance = 1.0
global_costmap.global_costmap.ros__parameters.transform_tolerance = 1.0
behavior_server.ros__parameters.global_frame = 'map'
behavior_server.ros__parameters.transform_tolerance = 1.0
behavior_server.ros__parameters.max_rotational_vel = 0.3
behavior_server.ros__parameters.min_rotational_vel = 0.2
velocity_smoother.ros__parameters.max_velocity = [0.1, 0.0, 0.3]
velocity_smoother.ros__parameters.min_velocity = [-0.1, 0.0, -0.3]
velocity_smoother.ros__parameters.max_accel = [0.3, 0.0, 0.6]
velocity_smoother.ros__parameters.max_decel = [-0.5, 0.0, -1.0]
```

### `lidar_bridge.yaml`

Nguồn: `_references/esp32-4wd-amr-ros2-humble/ros2_ws/src/amr_lidar_bridge/config/lidar_bridge.yaml` (11 tham số)

```text
lidar_bridge.ros__parameters.udp_port = 8889
lidar_bridge.ros__parameters.bind_address = '0.0.0.0'
lidar_bridge.ros__parameters.frame_id = 'laser_frame'
lidar_bridge.ros__parameters.use_device_stamp = True
lidar_bridge.ros__parameters.max_stamp_skew = 1.0
lidar_bridge.ros__parameters.time_offset = 0.0
lidar_bridge.ros__parameters.range_min = -1.0
lidar_bridge.ros__parameters.range_max = -1.0
lidar_bridge.ros__parameters.allowed_source_ip = ''
lidar_bridge.ros__parameters.reliable_qos = True
lidar_bridge.ros__parameters.data_timeout = 2.0
```

## sorting-robot-sim

### `robot.yaml`

Nguồn: `_references/sorting-robot-sim/config/robot.yaml` (42 tham số)

```text
chassis.length = 0.5
chassis.width = 0.44
chassis.bottom = 0.035
chassis.top = 0.21
chassis.mass = 24.0
wheels.radius = 0.085
wheels.width = 0.041
wheels.hub_width = 0.0592
wheels.shaft = [0.014, 0.0439]
wheels.track = 0.511
wheels.mass = 2.95
wheels.max_speed = 25.0
wheels.torque = 12.0
wheels.motor = 'ZLTECH ZLLG65ASM250 V1.0, 24 V, encoder 1024 xung, 15 cặp cực, tải tối đa 100 kg / 2 bánh'
wheels.driver = 'ZLAC8015D'
casters.radius = 0.02
casters.x = 0.19
tray.size = 0.52
tray.thickness = 0.015
tray.pivot_z = 0.27
tray.hinge_inset = 0.02
tray.lip = 0.03
tray.max_tilt_deg = 40
tray.mass = 4.5
tray.max_payload = 20.0
cylinder.xs = [0.17, -0.17]
cylinder.base = [0.0, -0.04, 0.05]
cylinder.anchor_from_hinge = 0.16
cylinder.force = 500
cylinder.speed = 0.07
cylinder.bore = 0.025
cylinder.pressure = 600000
cylinder.timeconst = 0.08
cylinder.flow_damping = 400
battery.cell = 21700
battery.series = 7
battery.parallel = 4
battery.mass = 2.6
sensors.tof_z = 0.14
sensors.cliff_x = 0.215
sensors.cliff_y = 0.19
sensors.parcel_x = 0.13
```

### `warehouse.yaml`

Nguồn: `_references/sorting-robot-sim/config/warehouse.yaml` (29 tham số)

```text
grid.cell = 0.8
grid.border = 1
floor.height = 1.5
floor.thickness = 0.08
trunk.rows = 6
fleet.robots = 40
columns.lane_width = 4
columns.bottom = 8
columns.top_slots = [0, 1, 2, 5, 6, 7]
columns.lane.entry = 1
columns.lane.holes = 8
hole.size = 0.6
hole.bag_height = 1.3
induction.slots = [3, 4]
induction.count = 15
induction.conveyor.width = 0.6
induction.conveyor.length = 3.2
induction.conveyor.height = 0.9
induction.conveyor.speed = 0.3
induction.chute.top_out = 0.5
induction.chute.overhang = 0.25
induction.chute.bottom = 0.45
induction.chute.friction = 0.2
induction.gate.pivot = 0.36
induction.gate.open_deg = 80
charging.to_edge = True
charging.dock.width = 0.4
charging.dock.depth = 0.12
charging.dock.height = 0.18
```

## esp32-eye-in-hand-arm-ros2-humble

### `camera.yaml`

Nguồn: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_bringup/config/camera.yaml` (9 tham số)

```text
/**.ros__parameters.video_device = '/dev/video4'
/**.ros__parameters.framerate = 30.0
/**.ros__parameters.image_width = 640
/**.ros__parameters.image_height = 480
/**.ros__parameters.pixel_format = 'mjpeg2rgb'
/**.ros__parameters.camera_name = 'wrist_camera'
/**.ros__parameters.frame_id = 'camera_optical_frame'
/**.ros__parameters.camera_info_url = 'package://arm_bringup/config/wrist_camera.yaml'
/**.ros__parameters.io_method = 'mmap'
```

### `controllers.yaml`

Nguồn: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_bringup/config/controllers.yaml` (16 tham số)

```text
controller_manager.ros__parameters.update_rate = 50
controller_manager.ros__parameters.joint_state_broadcaster.type = 'joint_state_broadcaster/JointStateBroadcaster'
controller_manager.ros__parameters.arm_controller.type = 'joint_trajectory_controller/JointTrajectoryController'
controller_manager.ros__parameters.gripper_controller.type = 'forward_command_controller/ForwardCommandController'
arm_controller.ros__parameters.joints = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
arm_controller.ros__parameters.command_interfaces = ['position']
arm_controller.ros__parameters.state_interfaces = ['position', 'velocity']
arm_controller.ros__parameters.open_loop_control = True
arm_controller.ros__parameters.allow_partial_joints_goal = True
arm_controller.ros__parameters.allow_integration_in_goal_trajectories = True
arm_controller.ros__parameters.state_publish_rate = 50.0
arm_controller.ros__parameters.action_monitor_rate = 20.0
arm_controller.ros__parameters.constraints.stopped_velocity_tolerance = 0.0
arm_controller.ros__parameters.constraints.goal_time = 0.0
gripper_controller.ros__parameters.joints = ['gripper_joint']
gripper_controller.ros__parameters.interface_name = 'position'
```

### `wrist_camera.yaml`

Nguồn: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_bringup/config/wrist_camera.yaml` (16 tham số)

```text
image_width = 640
image_height = 480
camera_name = 'wrist_camera'
camera_matrix.rows = 3
camera_matrix.cols = 3
camera_matrix.data = [600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0]
distortion_model = 'plumb_bob'
distortion_coefficients.rows = 1
distortion_coefficients.cols = 5
distortion_coefficients.data = [0.0, 0.0, 0.0, 0.0, 0.0]
rectification_matrix.rows = 3
rectification_matrix.cols = 3
rectification_matrix.data = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
projection_matrix.rows = 3
projection_matrix.cols = 4
projection_matrix.data = [600.0, 0.0, 320.0, 0.0, 0.0, 600.0, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0]
```

### `ibvs.yaml`

Nguồn: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_ibvs/config/ibvs.yaml` (41 tham số)

```text
ibvs_node.ros__parameters.arm_joints = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
ibvs_node.ros__parameters.locked_joints = ['joint4']
ibvs_node.ros__parameters.rate = 30.0
ibvs_node.ros__parameters.auto_start = True
ibvs_node.ros__parameters.gain = 0.5
ibvs_node.ros__parameters.damping = 0.03
ibvs_node.ros__parameters.max_joint_vel = 0.4
ibvs_node.ros__parameters.jog_scale = 3.5
ibvs_node.ros__parameters.target_offset_px = [85.7, 95.4]
ibvs_node.ros__parameters.grasp_back = 0.025
ibvs_node.ros__parameters.grasp_right = 0.0
ibvs_node.ros__parameters.align_tol = 0.03
ibvs_node.ros__parameters.align_cycles = 10
ibvs_node.ros__parameters.depth_source = 'plane'
ibvs_node.ros__parameters.object_height = 0.02
ibvs_node.ros__parameters.grasp_depth = 0.176
ibvs_node.ros__parameters.depth_tol = 0.01
ibvs_node.ros__parameters.object_width_m = 0.06
ibvs_node.ros__parameters.range_max_age = 0.3
ibvs_node.ros__parameters.target_timeout = 0.7
ibvs_node.ros__parameters.lost_hold = 2.0
ibvs_node.ros__parameters.limit_margin = 0.08
ibvs_node.ros__parameters.blind_finish = 0.04
ibvs_node.ros__parameters.reach_distance = 0.11
ibvs_node.ros__parameters.reach_speed = 0.04
ibvs_node.ros__parameters.use_wrist_roll = True
ibvs_node.ros__parameters.jog_filter = 0.35
ibvs_node.ros__parameters.min_tool_z = 0.02
ibvs_node.ros__parameters.lift_distance = 0.08
ibvs_node.ros__parameters.lift_speed = 0.08
ibvs_node.ros__parameters.goto_max_vel = 0.5
ibvs_node.ros__parameters.goto_max_acc = 0.8
ibvs_node.ros__parameters.pose_tol = 0.03
ibvs_node.ros__parameters.search_pose = [0.0, 0.0, 1.38, 0.0, 1.45]
ibvs_node.ros__parameters.place_pose = [-1.339, 0.639, 0.827, 0.0, 1.346]
ibvs_node.ros__parameters.sweep_amplitude = 0.8
ibvs_node.ros__parameters.sweep_speed = 0.25
ibvs_node.ros__parameters.objects = ['bottle height=0.02 grip=57', 'orange height=0.03']
ibvs_node.ros__parameters.gripper_open = 0.0
ibvs_node.ros__parameters.gripper_closed = 1.0
ibvs_node.ros__parameters.gripper_wait = 1.0
```

### `joint_limits.yaml`

Nguồn: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_moveit_config/config/joint_limits.yaml` (26 tham số)

```text
default_velocity_scaling_factor = 0.3
default_acceleration_scaling_factor = 0.3
joint_limits.joint1.has_velocity_limits = True
joint_limits.joint1.max_velocity = 1.5
joint_limits.joint1.has_acceleration_limits = True
joint_limits.joint1.max_acceleration = 3.0
joint_limits.joint2.has_velocity_limits = True
joint_limits.joint2.max_velocity = 1.0
joint_limits.joint2.has_acceleration_limits = True
joint_limits.joint2.max_acceleration = 2.0
joint_limits.joint3.has_velocity_limits = True
joint_limits.joint3.max_velocity = 1.5
joint_limits.joint3.has_acceleration_limits = True
joint_limits.joint3.max_acceleration = 3.0
joint_limits.joint4.has_velocity_limits = True
joint_limits.joint4.max_velocity = 2.0
joint_limits.joint4.has_acceleration_limits = True
joint_limits.joint4.max_acceleration = 4.0
joint_limits.joint5.has_velocity_limits = True
joint_limits.joint5.max_velocity = 2.0
joint_limits.joint5.has_acceleration_limits = True
joint_limits.joint5.max_acceleration = 4.0
joint_limits.gripper_joint.has_velocity_limits = True
joint_limits.gripper_joint.max_velocity = 3.0
joint_limits.gripper_joint.has_acceleration_limits = False
joint_limits.gripper_joint.max_acceleration = 0.0
```

### `kinematics.yaml`

Nguồn: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_moveit_config/config/kinematics.yaml` (12 tham số)

```text
arm.kinematics_solver = 'pick_ik/PickIkPlugin'
arm.kinematics_solver_timeout = 0.05
arm.kinematics_solver_attempts = 3
arm.mode = 'global'
arm.stop_optimization_on_valid_solution = True
arm.position_scale = 1.0
arm.rotation_scale = 0.0
arm.position_threshold = 0.003
arm.orientation_threshold = 0.01
arm.cost_threshold = 0.001
arm.minimal_displacement_weight = 0.0
arm.gd_step_size = 0.0001
```

### `moveit_controllers.yaml`

Nguồn: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_moveit_config/config/moveit_controllers.yaml` (9 tham số)

```text
moveit_controller_manager = 'moveit_simple_controller_manager/MoveItSimpleControllerManager'
moveit_simple_controller_manager.controller_names = ['arm_controller']
moveit_simple_controller_manager.arm_controller.type = 'FollowJointTrajectory'
moveit_simple_controller_manager.arm_controller.action_ns = 'follow_joint_trajectory'
moveit_simple_controller_manager.arm_controller.default = True
moveit_simple_controller_manager.arm_controller.joints = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']
trajectory_execution.allowed_start_tolerance = 0.05
trajectory_execution.allowed_execution_duration_scaling = 2.0
trajectory_execution.allowed_goal_duration_margin = 1.0
```

### `ompl_planning.yaml`

Nguồn: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_moveit_config/config/ompl_planning.yaml` (8 tham số)

```text
planning_plugin = 'ompl_interface/OMPLPlanner'
request_adapters = 'default_planner_request_adapters/AddTimeOptimalParameterization default_planner_request_adapters/ResolveConstraintFrames default_planner_request_adapters/FixWorkspaceBounds default_planner_request_adapters/FixStartStateBounds default_planner_request_adapters/FixStartStateCollision default_planner_request_adapters/FixStartStatePathConstraints'
start_state_max_bounds_error = 0.1
planner_configs.RRTConnectkConfigDefault.type = 'geometric::RRTConnect'
planner_configs.RRTConnectkConfigDefault.range = 0.0
arm.planner_configs = ['RRTConnectkConfigDefault']
arm.projection_evaluator = 'joints(joint1,joint2)'
arm.longest_valid_segment_fraction = 0.005
```

### `servo.yaml`

Nguồn: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_moveit_config/config/servo.yaml` (31 tham số)

```text
use_gazebo = False
status_topic = '~/status'
command_in_type = 'speed_units'
scale.linear = 0.1
scale.rotational = 0.4
scale.joint = 0.5
publish_period = 0.034
low_latency_mode = False
command_out_type = 'trajectory_msgs/JointTrajectory'
publish_joint_positions = True
publish_joint_velocities = False
publish_joint_accelerations = False
smoothing_filter_plugin_name = 'online_signal_smoothing::ButterworthFilterPlugin'
is_primary_planning_scene_monitor = False
move_group_name = 'arm'
planning_frame = 'base_link'
ee_frame_name = 'tool0'
robot_link_command_frame = 'base_link'
incoming_command_timeout = 0.15
num_outgoing_halt_msgs_to_publish = 4
lower_singularity_threshold = 17.0
hard_stop_singularity_threshold = 30.0
joint_limit_margin = 0.03
cartesian_command_in_topic = '~/delta_twist_cmds'
joint_command_in_topic = '~/delta_joint_cmds'
joint_topic = '/joint_states'
command_out_topic = '/arm_controller/joint_trajectory'
check_collisions = True
collision_check_rate = 10.0
self_collision_proximity_threshold = 0.01
scene_collision_proximity_threshold = 0.02
```

### `bytetrack_arm.yaml`

Nguồn: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/config/bytetrack_arm.yaml` (7 tham số)

```text
tracker_type = 'bytetrack'
track_high_thresh = 0.25
track_low_thresh = 0.1
new_track_thresh = 0.3
track_buffer = 90
match_thresh = 0.9
fuse_score = True
```

### `vision.yaml`

Nguồn: `_references/esp32-eye-in-hand-arm-ros2-humble/ros2_ws/src/arm_vision/config/vision.yaml` (14 tham số)

```text
yolo_tracker.ros__parameters.image_topic = '/camera/image_raw/compressed'
yolo_tracker.ros__parameters.model = 'yolov8s.pt'
yolo_tracker.ros__parameters.device = '0'
yolo_tracker.ros__parameters.imgsz = 640
yolo_tracker.ros__parameters.conf = 0.15
yolo_tracker.ros__parameters.iou = 0.5
yolo_tracker.ros__parameters.tracker = 'bytetrack_arm.yaml'
yolo_tracker.ros__parameters.target_classes = ['bottle', 'orange']
yolo_tracker.ros__parameters.ignore_boxes = [0.0, 380.0, 190.0, 480.0, 595.0, 435.0, 640.0, 480.0]
yolo_tracker.ros__parameters.axis_model = 'mobile_sam.pt'
yolo_tracker.ros__parameters.axis_rate = 5.0
yolo_tracker.ros__parameters.lost_timeout = 2.0
yolo_tracker.ros__parameters.publish_debug_image = True
yolo_tracker.ros__parameters.draw_all = False
```
