# Why a long goal fails - how to find out in 2 minutes
Run navigation, send a far goal, then in other terminals:

1. Which Nav2 message ends the goal?   (look in the nav2 terminal)
   - "Failed to make progress" / "Controller patience exceeded"  -> robot is being blocked (safety node, footprint too small, wheel slip)
   - "Failed to create a plan" / "goal in unknown/lethal space"   -> map / costmap / planner problem
   - "Message Filter dropping message" / "Extrapolation into the future" -> TF or use_sim_time problem
2. Is the safety node blocking?     ros2 topic echo /cmd_vel_nav  vs  ros2 topic echo /cmd_vel_safe
   (nav2 sends motion, safe is zero  -> look for "BLOCKED"/"stale" warnings)
3. Is localisation drifting?        in RViz set Fixed Frame=map: laser scan must sit on the map walls
   while driving; if it slides away, AMCL/odometry is the problem.
4. TF tree sanity:                  ros2 run tf2_tools view_frames   (expect map->odom->base_footprint->base_link->...)
5. Real-time factor:                gz stats  (or Gazebo GUI bottom bar). RTF < 0.5 = everything times out.
