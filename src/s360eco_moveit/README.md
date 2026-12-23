# S360ECO launch configurations

- `demo.launch.py` uses `mock_components/GenericSystem`. The controller names
  in `moveit_controllers.yaml` and `ros2_controllers.yaml` match:
  `arm_controller` controls `Joint1` through `Joint6`, and
  `gripper_controller` controls `Joint_h1`, `Joint_h2`, and `Joint_q`.
  `joint_state_broadcaster` publishes the mock state of all nine movable joints.
- `spawn_controllers.launch.py` starts these controllers for an existing
  controller manager; it does not start the manager itself.
- `run_s360eco_demo.launch.py` is the real robot TCP entry point. It starts
  `publish_sequence_to_controller` and `subscribe_joint_states_from_controller`,
  which connect to the controller. It does not start a mock controller manager
  or accept a `ros2_control_hardware_type` argument. The bridge provides the
  `/execute_trajectory` action, so MoveGroup's action of the same name is disabled.
  The robot state publisher supplies `world -> base_link` from the URDF.
  This launch explicitly loads `tcp_moveit_controllers.yaml`, which keeps the
  original manager setting and leaves standard controllers undeclared. Omitting
  the list also avoids Humble's untyped empty-array parameter error.
  The mock FollowJointTrajectory controllers in
  `moveit_controllers.yaml` are used by the demo and are not loaded here.

The description package's `display.launch.py` opens RViz with its default
settings when `rviz/display.rviz` is absent. Add a RobotModel display using
`robot_description` and set the fixed frame to `base_link` when using that layout.

These configurations were checked statically without starting ROS, connecting
to the controller, or moving the robot. Runtime behavior still requires separate
validation in the intended ROS environment.
