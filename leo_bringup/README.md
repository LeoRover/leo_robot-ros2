# leo_bringup

`leo_bringup` starts the core ROS 2 nodes on a physical Leo Rover. It configures
the camera for the rover's hardware version and starts the firmware interfaces,
IMU and odometry filters, heading controller, and web interfaces.

## LeoOS startup

On LeoOS, the `ros-nodes.service` systemd user unit starts
`/etc/ros/robot.launch.xml` at boot. That file includes
[leo_bringup.launch.xml](launch/leo_bringup.launch.xml). Customize which nodes
start in `/etc/ros/robot.launch.xml` and set parameter overrides in
`/etc/ros/param_overrides.yaml`. See the
[LeoOS ROS startup documentation](https://docs.fictionlab.pl/leo-rover/documentation/leoos#ros-startup)
for details.

To list the package launch options without starting a second instance, run:

```sh
source /etc/ros/setup.bash
ros2 launch leo_bringup leo_bringup.launch.xml --show-args
```

## Fast DDS Discovery Server

On LeoOS, export `ROS_DISCOVERY_SERVER` in `/etc/ros/setup.bash`, which
configures both `ros-nodes.service` and `uros-agent.service`. Run `ros-restart`
to apply the environment change to both services.

[The launch file](launch/leo_bringup.launch.xml) sets `ROS_SUPER_CLIENT=true` for
`firmware_message_converter`, `web_video_server`, `rosbridge_server`, and
`rosapi_node` so they can discover endpoints before creating matching
subscriptions or clients. The other bringup processes can use ordinary
discovery clients.
