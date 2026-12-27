# Coffee robot

Autonomous indoor coffee-delivery robot. The original brief is in `Intial.md`.

## Agreed scope
- One floor, two lidded cups, 50-60 m each way, 0.5 m/s maximum.
- The robot delivers to a point outside the door and notifies the recipient.
- If it is blocked, it stops, asks for help, waits, then returns to the kitchen.

## Packages
| Package | Contents | Used on the real robot |
|---|---|---|
| `coffee_robot_description` | Shape, masses, joints, sensor positions | Yes, except `simulation.xacro` |
| `coffee_robot_control` | Wheel controller, speed and acceleration limits | Yes |
| `coffee_robot_localization` | Combines wheels and gyro into one position | Yes |
| `coffee_robot_navigation` | Making maps and driving with them | Yes |
| `coffee_robot_people` | Notices people, follows how they move, lowers the speed near them | Yes |
| `coffee_robot_service` | Coffee orders: web pages, delivery steps, notifications | Yes |
| `coffee_robot_sim` | Gazebo worlds, launch file, odometry test | No |

## Run
Build once, and again after adding files:

    source /opt/ros/lyrical/setup.bash
    colcon build --symlink-install

In every new terminal:

    source ~/Desktop/coffee_robot/install/setup.bash

Terminal 1, simulation:

    ros2 launch coffee_robot_sim sim.launch.py

Terminal 2, drive by keyboard (`i` forward, `j`/`l` turn, `k` stop):

    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true -p speed:=0.3 -p turn:=0.6

Or measure odometry error (close teleop first):

    ros2 run coffee_robot_sim odom_check.py square

Launch options:
- `headless:=true`, `rviz:=false`: run without windows
- `left_wheel_scale:=1.01`: imitate a 1% wheel calibration error
- `gyro_calibration:=false`: see what an uncorrected gyro does

Position topics: `/odom` (wheels + gyro, use this one), `/wheel/odom` (wheels only),
`/ground_truth/odom` (true position, simulation only).

## Make a map
Terminal 1, office, map maker and map view:

    ros2 launch coffee_robot_navigation mapping.launch.py

Terminal 2, drive round the whole corridor and back to the start, with the keyboard (command above)
or automatically, including every room (about 7 minutes). Its route fits only this office:

    ros2 run coffee_robot_navigation auto_tour.py

Then, with terminal 1 still running:

    ros2 run coffee_robot_navigation save_map.py
    ros2 run coffee_robot_navigation check_map.py

`save_map.py` replaces the existing map. To keep it, give another name: `save_map.py my_test`, then run
`colcon build --symlink-install` once and start navigation with `map:=my_test`.
To change the office, edit `office_layout.yaml`, then run `ros2 run coffee_robot_sim make_office.py`.

## Drive by itself
Close any other simulation first. Terminal 1:

    ros2 launch coffee_robot_navigation navigation.launch.py

Terminal 2 (places: `dock`, `kitchen`, `cabin_a`, `cabin_b`, `conference_room`):

    ros2 run coffee_robot_navigation go_to.py kitchen conference_room dock

To take over by keyboard while navigation runs, use this command. It goes through the collision
monitor, so the robot slows down and stops before walls:

    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true -p speed:=0.3 -p turn:=0.6 -r cmd_vel:=cmd_vel_nav

Switch the robot on somewhere else, for example inside cabin A. It is not told where it is:

    ros2 launch coffee_robot_navigation navigation.launch.py x:=10.5 y:=4 direction:=90

Put things in its way, in a third terminal:

    ros2 run coffee_robot_sim obstacle.py add 8.6 1
    ros2 run coffee_robot_sim obstacle.py remove

Places are in `places.yaml`; glass, private rooms and slow areas are in `zones.yaml`. After editing
the zones, run `ros2 run coffee_robot_navigation make_zones.py` and restart.

## Coffee service
Starts everything: office, navigation and the web pages. Close any other simulation first:

    ros2 launch coffee_robot_service coffee.launch.py

- Order page: http://localhost:8080
- Kitchen page: http://localhost:8080/kitchen

With `host:=0.0.0.0`, phones on the same Wi-Fi can open it too, at this computer's address. There is no
login, so do this only on a network you trust. Drinks and waiting times are in `service.yaml`.

Test the workflow without a robot:

    colcon test --packages-select coffee_robot_service && colcon test-result --verbose

## Markers
Positions are in `markers.yaml`. After editing, run both, then `colcon build --symlink-install`:

    ros2 run coffee_robot_navigation make_markers.py
    ros2 run coffee_robot_sim make_office.py

The pictures to print are in `src/coffee_robot_navigation/markers/`. The black square must be exactly
16 cm wide.

## People
Settings are in `people.yaml`. Add a walking or a standing person to the running simulation:

    ros2 run coffee_robot_sim people.py walk 16 1.55 3 1.55
    ros2 run coffee_robot_sim people.py stand 5.5 1.55

Gazebo cannot remove people, so restart the simulation to get rid of them. For night, add
`room_light:=0.02` to the launch command. To try the AI on your webcam (nothing is saved or sent):

    ros2 run coffee_robot_people try_detector.py

Sources and licences: `models/SOURCE.md` (AI model, Apache 2.0) and `models/person/SOURCE.md` (walking
person, CC BY 4.0: name the author if you publish it).

## Known simplifications
- The infrared picture is calculated by `camera_light.py`. The real robot uses the camera's own.
- The caster is a low-friction ball with no swivel.
- Wheel contact is a thin strip. A full-width cylinder made the robot over-turn.
- Glass is perfectly invisible to the sensors, so it must be marked in `zones.yaml`.
- The collision monitor is not certified safety. The real robot needs an emergency stop and bumper.
