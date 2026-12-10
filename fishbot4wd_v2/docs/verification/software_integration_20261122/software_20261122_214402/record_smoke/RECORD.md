# Stationary ROS observation

RUN_ID: record_smoke
Started UTC: 2026-11-22T14:25:50.554307+00:00
Finished UTC: 2026-11-22T14:25:52.584088+00:00
Evidence: isolated
Status: BLOCKED
Motion ready: false

Physical inhibit: not confirmed
Site clearance / battery / payload / photos: null (operator evidence pending)

| Check | Status | Reason |
|---|---|---|
| /scan | BLOCKED | no messages; values not measured |
| /odom | BLOCKED | no messages; values not measured |
| /imu | BLOCKED | no messages; values not measured |
| /wheel_speeds | BLOCKED | no messages; values not measured |
| /cmd_vel | BLOCKED | no messages; values not measured |
| /autonomy/cmd_vel_raw | NOT_TESTED | no goal sent; raw command silence is not a measured zero |
| /autonomy/gate_status | BLOCKED | no messages; values not measured |
| /autonomy/exploration_status | BLOCKED | no messages; values not measured |
| /map | BLOCKED | no messages; values not measured |
| physical_inhibit | BLOCKED | not confirmed by operator |
| scan_stamp_tf | BLOCKED | scan-time odom TF after 0.4 s observation delay |
| /cmd_vel:publishers | BLOCKED | required unique production endpoint |
| /cmd_vel:subscribers | BLOCKED | required unique production endpoint |
| /odom:publishers | BLOCKED | required unique production endpoint |
| /scan:publishers | BLOCKED | required unique production endpoint |
| /autonomy/cmd_vel_raw:publishers | BLOCKED | required unique production endpoint |
| config_servers | BLOCKED | one ROS server; DDS request/reply endpoints counted separately |
| unique_nodes | PASS | duplicate fully qualified names |
| map_tf_mode | PASS | SLAM and AMCL must not coexist |
| type:/scan | BLOCKED | publisher message type |
| type:/odom | BLOCKED | publisher message type |
| type:/imu | BLOCKED | publisher message type |
| type:/wheel_speeds | BLOCKED | publisher message type |
| type:/cmd_vel | BLOCKED | publisher message type |
| type:/autonomy/cmd_vel_raw | BLOCKED | publisher message type |
| node_disappearance | PASS | graph visibility only; does not prove process exit code |
| parameters:linear_speed_source | BLOCKED | same positive source required |
| parameters:run_budget_source | BLOCKED | same positive source required |
| parameters:FollowPath.allow_reversing | BLOCKED | existing execution-plan value false required |
| parameters:FollowPath.use_regulated_linear_velocity_scaling | BLOCKED | existing execution-plan value false required |
| tf_owner:odom->base_footprint | BLOCKED | one publisher GID per TF edge |
| tf_owner:base_footprint->base_link | BLOCKED | one publisher GID per TF edge |
| tf_owner:base_link->laser_frame | BLOCKED | one publisher GID per TF edge |
| tf_owner:map->odom | BLOCKED | one publisher GID per TF edge |
| tf_parent_conflicts | PASS | one parent per child frame |
| tf_age:odom->base_footprint | BLOCKED | gate chain freshness; direct AMCL edge uses measured future tolerance |
| tf_age:map->odom | BLOCKED | gate chain freshness; direct AMCL edge uses measured future tolerance |
| tf_age:map->base_footprint | BLOCKED | gate chain freshness; direct AMCL edge uses measured future tolerance |
| lifecycle:slam_toolbox | BLOCKED | active required |
| lifecycle:controller_server | BLOCKED | active required |
| lifecycle:planner_server | BLOCKED | active required |
| lifecycle:bt_navigator | BLOCKED | active required |
| agent | PASS | existing micro_ros container status; not restarted |
