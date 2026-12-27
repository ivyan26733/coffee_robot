# NOOB.md: our robot, explained simply

A study diary. Every checkpoint says **what** we built, **why**, **how**, and what went wrong.
Newest checkpoint goes at the bottom. For the commands to run things, see `README.md`.

## Progress

- [x] 0. Agree on the design
- [x] 1. A robot that moves and senses in simulation
- [x] 2. Combine the gyro with the wheels for a better position
- [x] 3. Build a virtual office and map it
- [x] 4. Drive itself to a room and avoid obstacles
- [x] 5. Coffee workflow and notifications
- [x] 6. Detect people and how they move, and adapt speed and behaviour (camera + AI, infrared in poor light)

## Words you will see everywhere

| Word | Simple meaning |
|---|---|
| **ROS 2** | Lets many small programs talk to each other. Think of a message broker. |
| **Node** | One running program, like a small service |
| **Topic** | A named channel for messages, such as `/cmd_vel` or `/scan` |
| **Package** | A folder of related code, like a Maven module |
| **Launch file** | Starts many programs together, a bit like `docker-compose` |
| **Gazebo** | The pretend real world, with physics |
| **RViz** | A window showing what the robot knows and senses |
| **URDF / xacro** | The file describing the robot's body. Xacro adds variables and templates. |
| **Frame / TF** | A point of view, such as "seen from the LiDAR". TF converts between them. |
| **Odometry** | Guessing position by counting wheel turns |
| **EKF** | Extended Kalman Filter: blends several imperfect sensors into one better estimate |
| **Bias** | A constant error, like a bathroom scale that always reads 1 kg too much |
| **Lifecycle node** | A node that starts idle and must be told to activate |
| **SLAM** | Drawing a map while working out where you are on it, at the same time |
| **Loop closure** | Recognising a place you have been before, and correcting the whole map |
| **Keepout map** | A second map marking places the robot must never drive |
| **Nav2** | A ready-made ROS 2 toolbox for driving to a place |
| **AMCL** | Finds the robot on a finished map, using many guesses at once |
| **Costmap** | A grid with a price for driving on each square |
| **Inflation** | Making squares near walls expensive, so that the robot keeps its distance |
| **Behaviour tree** | A decision flowchart: try this, and if it fails try that |
| **Action** | A request for a long job, with progress updates and a result |
| **Yaw** | Which way the robot is facing |
| **LiDAR** | A spinning laser that measures distance, at one height only |
| **IMU / gyro** | Feels turning and acceleration |

---

## Checkpoint 0: agreeing on the design

**What:** We decided what to build before writing code.

| Decision | Why |
|---|---|
| Two drive wheels plus casters | Simple, cheap, and can turn on the spot |
| LiDAR **and** a depth camera | LiDAR sees one height, so it misses tabletops |
| Ultrasonic sensors later | Laser light often passes through glass; sound bounces off it |
| Maximum 0.5 m/s, gentle braking | Safer near people, and the coffee stays in the cup |
| Deliver outside the door, then notify | The robot cannot open doors, and rooms are cramped |
| One floor only | Lifts are a big project of their own |
| Simulation first | Mistakes are free |

---

## Checkpoint 1: a robot that moves and senses

**What:** A virtual robot in a 12 x 8 m room that you drive with the keyboard.

**Why first:** Everything later, such as maps and self-driving, relies on movement and sensors
working properly.

### How it works

```
You hold "i"
  -> teleop_twist_keyboard   publishes "go 0.3 m/s" on /cmd_vel
  -> diff_drive_controller   works out how fast each wheel must spin
  -> Gazebo                  spins the wheels and applies physics
  -> sensors                 publish /scan, /imu/data, /camera/points
  -> RViz                    draws them
```

**Steering with two wheels:** both at the same speed = straight. One faster = curve.
Opposite directions = turn on the spot.

### Where it lives

| File (inside `src/`) | Job |
|---|---|
| `coffee_robot_description/urdf/coffee_robot.urdf.xacro` | The body |
| `coffee_robot_description/urdf/simulation.xacro` | Simulated sensors and motors |
| `coffee_robot_control/config/controllers.yaml` | Wheel size and speed limits |
| `coffee_robot_sim/launch/sim.launch.py` | Starts everything |
| `coffee_robot_sim/worlds/test_room.sdf` | The room |
| `coffee_robot_sim/config/bridge.yaml` | Copies sensor data from Gazebo to ROS |
| `coffee_robot_sim/scripts/odom_check.py` | Measures the position error |

**Why three packages?** The real robot can reuse most of `description` and `control`.
Only `sim` gets left behind.

### What we measured

The robot drives a path using only its wheel counting. We then compare where it *thinks* it is
with where it *really* is.

| Test | Position error | Heading error |
|---|---|---|
| 4 m straight, perfect wheels | 0.0 cm | 0.0 deg |
| 8 m square, perfect wheels | 3.0 cm | 1.2 deg |
| 4 m straight, 1% wheel size error | 19 cm | 5.4 deg |
| 8 m square, 1% wheel size error | 25 cm | 10.3 deg |

**Lesson:** Wheel counting is like walking with your eyes closed and counting steps. Small errors
keep adding up, so the robot also needs a gyro, a LiDAR and a map.

### Problems we hit

1. **The wheel controller would not start.**
   *Cause:* it never received its settings file. *Fix:* pass the file to it directly.
2. **The robot turned about 26 degrees too far around the square.**
   *Cause:* the simulated wheels were 4 cm wide, and physics touched the floor at the wrong part of
   the wheel. *Fix:* a thin contact strip at the wheel's centre.
   *Lesson:* it looked fine on screen. Only measuring revealed it.
3. **The keyboard did nothing.**
   *Cause:* Gazebo's clock was frozen at startup, and the controllers gave up after 5 seconds.
   *Fix:* they now wait up to 10 minutes. We do not know why the clock was frozen.
   *Lesson:* if the robot ignores you, run `ros2 control list_controllers`. Both should be `active`.
4. **"Permission denied" or "package not found".**
   *Cause:* running `install/setup.bash` instead of loading it.
   *Fix:* `source install/setup.bash`, in every new terminal.

### Try it yourself

1. Set `linear.x.max_velocity` to `0.1` in `controllers.yaml` and restart. The robot crawls,
   whatever the keyboard asks for. Set it back to `0.5` afterwards.
2. Drive up to the table and compare the LiDAR dots with the camera points in RViz.
3. While the simulation runs, use `ros2 topic list` to see every channel, then
   `ros2 topic echo /odom` to watch the robot's position guess change as you drive.

### Check yourself

- Why does the robot stop when you let go of the key?
- Why is a 1% wheel error such a problem over 50 m?
- What can the depth camera see that the LiDAR cannot?

### Not realistic yet

Casters are slippery balls, there is no suspension, and the room has no glass or raised thresholds.

---

## Checkpoint 2: combining the gyro with the wheels

**What:** The robot now works out its position from the wheels **and** the gyro together.

**Why:** In checkpoint 1, a 1% wheel error turned the robot's idea of "forward" by 10 degrees.
A wrong heading is the worst kind of error, because every metre driven afterwards goes the wrong way.

**The idea:** use each sensor only for what it is good at.

| Sensor | Good at | Bad at |
|---|---|---|
| Wheels | How far we moved | Turning: tiny wheel differences look like turns |
| Gyro | How fast we are turning | Distance: it cannot measure it at all |

### How it works

```
wheel controller  -> /wheel/odom ----------------------------> EKF -> /odom (best estimate)
gyro -> /imu/data_raw -> gyro_calibrator -> /imu/data -------> EKF
```

**Gyro calibration:** a real gyro reports a little turning even when it is still. We copied that
flaw into the simulation: 0.003 rad/s, about 10 degrees a minute. When the wheels are stopped,
the true turning speed is zero, so whatever the gyro says must be the bias. We average it and
subtract it.

**Three positions you can now compare:**

| Topic | Meaning |
|---|---|
| `/wheel/odom` | Wheels only |
| `/odom` | Wheels + gyro. The one everything else should use. |
| `/ground_truth/odom` | The real answer. Exists only in simulation. |

### Where it lives

New package `src/coffee_robot_localization/` ("localization" = working out where you are):

| File | Job |
|---|---|
| `config/ekf.yaml` | Which value to take from which sensor |
| `scripts/gyro_calibrator.py` | Finds and removes the gyro bias |
| `launch/localization.launch.py` | Starts both. The real robot will use it too. |

### What we measured

| Test | Wheels only | Wheels + gyro |
|---|---|---|
| 8 m square, perfect wheels | 3.1 cm, 1.2 deg | **0.6 cm, 0.1 deg** |
| 8 m square, 1% wheel error | 26.5 cm, 10.5 deg | **0.9 cm, 0.4 deg** |
| 4 m straight, 1% wheel error | 19.0 cm, 5.4 deg | **2.0 cm, 0.2 deg** |
| 8 m square, 1% wheel error, gyro **not** calibrated | 27.5 cm, 10.5 deg | 23.2 cm, 9.3 deg |

**Lessons:**
- The gyro fixes heading, even with bad wheels.
- An uncalibrated gyro is almost useless. More sensors only help if you handle their errors.
- The last 2 cm on the straight run is distance error. The gyro cannot fix that.

### Problems we hit

1. **The EKF ran but did nothing.** *Cause:* it is a lifecycle node, so it was waiting to be
   activated. *Fix:* `autostart=True` in the launch file.
2. **The EKF silently ignored the gyro.** *Cause:* one missing setting. The EKF attached its position
   to `base_link` instead of `base_footprint`, which cut the robot's frame tree in two, so it could
   not relate the gyro to the base. *Fix:* `base_link_frame_output: base_footprint` in `ekf.yaml`.
   *Lesson:* our first explanation was wrong, and our first fix only hid the problem. The tests still
   passed. It came out when we tried the navigation software, which needs the whole frame tree.
3. **Distance was about 4% too long.** *Cause:* the wheel controller worked out speed from position
   changes, and uneven timing skewed it. *Fix:* `position_feedback: false`, which uses the measured
   wheel speed. *Lesson:* the square test hid this, because errors going out cancelled the errors
   coming back. The straight test exposed it. Use more than one test.
4. **The test sometimes gave up immediately.** *Cause:* it counted messages instead of seconds.
   *Fix:* it now waits 30 real seconds.

5. **`/odom` was missing and the wheel controller failed to start.** *Cause:* a forgotten Gazebo
   window, opened before this project, had our world and a second robot loaded, and published on
   the same topics. Extra simulations left by crashed launches made it worse.
   *Fix:* our Gazebo now uses its own private channel (`GZ_PARTITION`), and the launch file
   refuses to start if another robot simulation is running.
   *Lessons:* close old simulations first. After a new package is added, run
   `source install/setup.bash` again. And check a suspect properly: we first dismissed that old
   Gazebo as harmless without testing it.

### Try it yourself

1. Compare a good and a bad gyro with 1% wrong wheels. Start the simulation with
   `left_wheel_scale:=1.01`, then run `odom_check.py square`. Repeat with
   `left_wheel_scale:=1.01 gyro_calibration:=false`.
2. While driving, run `ros2 topic echo /imu/data --field angular_velocity.z` and turn left and right.

### Check yourself

- Why do we calibrate only while the wheels are stopped?
- Why not use the gyro package's accelerometer to measure distance?
- `/odom` is now very good. Why do we still need a map?
  (Hint: errors shrink, but do they ever go back to zero by themselves?)

---

## Checkpoint 3: a virtual office and its map

**What:** A 24 x 14 m office, and a map of it drawn by the robot.

**Why:** Wheels and gyro only know movement *since the start*. A map lets the robot look around,
recognise walls and correct itself. It is our "indoor GPS".

### The office

A 2 m wide corridor runs in a loop around a kitchen, two cabins, a workspace and a conference room.
**Why a loop?** The robot meets its starting point again, which helps the map, and there is always a
second way round if one side is blocked.

It includes our two known troublemakers: a **glass wall** and **raised strips** on the floor.

### How mapping works

```
LiDAR scan + wheels/gyro -> SLAM Toolbox -> map
```

1. Wheels and gyro say roughly how far the robot moved.
2. SLAM slides the new scan over the earlier ones until the walls line up.
3. It adds the new walls to the map.
4. **Loop closure:** back at a known place, it sees how far it has drifted and corrects everything.

**Glass:** the laser passes straight through, so the glass wall is missing from the map. We list it by
hand in `zones.yaml`, and `make_zones.py` draws it on a separate **no-go layer**. It must be separate:
if glass were on the main map, the robot would look for a wall its LiDAR never sees.

### Where it lives

| File (inside `src/`) | Job |
|---|---|
| `coffee_robot_sim/config/office_layout.yaml` | The floor plan. Edit this to change the office. |
| `coffee_robot_sim/scripts/make_office.py` | Builds the Gazebo world from the floor plan |
| `coffee_robot_navigation/launch/mapping.launch.py` | Starts the office, SLAM and a map view |
| `coffee_robot_navigation/config/slam.yaml` | Map maker settings |
| `coffee_robot_navigation/scripts/auto_tour.py` | Drives the mapping route by itself |
| `coffee_robot_navigation/scripts/save_map.py` | Saves the map and adds the zones |
| `coffee_robot_navigation/scripts/check_map.py` | Compares the map with the floor plan |
| `coffee_robot_navigation/maps/` | The saved maps |

### What we measured

| Check | Result |
|---|---|
| Wall position error | typical 3 cm, 95% within 8 cm, worst 13 cm |
| Outside walls found | 99% |
| Glass wall found by LiDAR | 0%, as expected |
| Map drift just before loop closure (78 m drive) | first up to 78 cm; 13 cm after the improvement in checkpoint 4 |
| Map drift after loop closure | 2 to 3 cm |

**Lesson:** always end a mapping drive where it began, and overlap a little.

### Problems we hit

1. **The robot got stuck on a raised strip.** *Cause:* with a caster at the front and back, an 8 mm
   strip under the front caster lifted the drive wheels off the floor. *First try:* springs on the
   casters. It crossed, but rocked by almost 8 degrees, which would spill coffee. *Fix:* one caster
   instead of two. Like a three-legged stool, every contact point always touches the floor. It now
   crosses with a 2 degree tilt.
   *Lesson:* the simpler design beat the clever one, and finding this in simulation cost nothing.
2. **The first tour drove into a door frame.** *Cause:* a new SLAM map always starts at (0, 0), but our
   dock is at (1, 1), so every target was 1 m off. *Fix:* convert between the two.
3. **The stuck robot kept pushing.** *Fix:* each leg of the tour now has a time limit.

### Try it yourself

1. Make a map by driving with the keyboard. Skip the loop closure, save it, and run `check_map.py`.
   Then finish the loop and compare.
2. In RViz, drive past the glass wall and watch the red LiDAR dots appear *behind* it.
3. Move the `corridor_cabinet` in `office_layout.yaml`, run `make_office.py`, and map again.

### Check yourself

- Why does the robot need to see a place twice?
- Why is glass on a separate map?
- Why can a three-legged stool never wobble?

### Not realistic yet

Nobody walks around, every scan is clean, and the glass is perfectly invisible. Real glass sometimes
reflects the laser and gives random readings.

---

## Checkpoint 4: driving by itself

**What:** You say `go_to.py conference_room`. The robot plans a route, drives there, avoids things in
its way, and reports ARRIVED or BLOCKED.

**Why:** This is the heart of the project. Checkpoint 5 only adds the coffee orders on top.

### First, two improvements to Checkpoint 3

**1. The tour drove diagonally and close to walls.** It steered using the map, but the map was still
being drawn and was wrong by up to 80 cm. It never used the LiDAR to look at the walls. Now it measures
the left and right wall, stays in the middle, and stops if something is closer than 45 cm ahead.

**2. The map drifted.** In a long, plain corridor every place looks the same to a LiDAR, so SLAM slid
along it. The wheels and gyro were actually better, so we told SLAM to trust them more and search only
close to their answer. To compare fairly, we recorded one drive and replayed it with each setting:

| SLAM settings | Worst drift during the tour |
|---|---|
| Before | 81 cm |
| Only "trust the wheels more" | 86 cm (no help) |
| Also search a smaller area, demand sharper matches, use more scans | **16 cm** |

A completely new drive with the final settings drifted at most 13 cm.

**Lesson:** record once, replay many times. Only the settings change, so the comparison is fair.

### How it works

```
saved map + LiDAR -> AMCL ("where am I?")
                       |
place name -> planner ("which way?") -> controller ("how do I steer?")
                                          -> smoother -> collision monitor -> wheels
```

Think of a car journey:

| Part | Car journey |
|---|---|
| **AMCL** | GPS. Makes hundreds of guesses of the position and keeps those that match the LiDAR. |
| **Planner** | Google Maps. Finds the route, and again when something changes. |
| **Controller** | The driver. Aims at a point on the route just ahead, slower in curves and gaps. |
| **Velocity smoother** | A gentle foot on the pedals, so coffee does not spill. |
| **Collision monitor** | Automatic emergency braking. Looks only at the sensors. |
| **Behaviour tree** | The plan B list: wait, look again, back up, give up and report. |

**Costmap:** a grid where every square has a price. Walls are forbidden, squares near walls are
expensive, the middle of the corridor is free. The planner takes the cheapest route, so the robot
stays in the middle by itself.

**Zones** (`zones.yaml`) are rules the sensors cannot know: glass (never), private rooms (never) and
raised strips (slowly).

**Two kinds of eyes:** the LiDAR sees all around, but only at 20 cm height. The depth camera looks
forward and down, and sees low bags and table tops.

### Where it lives

All in `src/coffee_robot_navigation/`, except the last one:

| File | Job |
|---|---|
| `launch/navigation.launch.py` | Starts the office, all navigation parts and RViz |
| `config/nav2.yaml` | All navigation settings, with explanations |
| `config/places.yaml` | Names and positions of places |
| `config/zones.yaml` | Glass, private rooms and slow areas |
| `behavior_trees/drive_to_place.xml` | What to do when something goes wrong |
| `scripts/go_to.py` | Sends the robot to a place |
| `scripts/position_memory.py` | Remembers the position when switched off |
| `coffee_robot_navigation/rescue.py` | Before each trip: am I lost, in a tight corner, or inside a private room? |
| `scripts/make_zones.py` | Draws the zones as map layers |
| `coffee_robot_sim/scripts/obstacle.py` | Drops obstacles in the robot's way |

### What we measured

| Test (simulation) | Result |
|---|---|
| 20 trips, every pair of places, 370 m | 20 arrived, nothing touched |
| Distance from the target on arrival | 9 to 26 cm |
| Closest to a wall on those trips | 13 cm, in the 1 m wide kitchen door |
| Closest to the glass | 0.8 m |
| Speed over the raised strips | 0.2 to 0.3 m/s, instead of 0.45 |
| Box suddenly in the corridor | Went around it, 6 cm to spare |
| Low bag, invisible to the LiDAR | Went around it, 8 cm to spare |
| Person walking past | Passed, 12 cm to spare |
| Person in the kitchen door for 12 s | Waited, then went in |
| Corridor closed | Took the other way round, 33 m |
| Kitchen door blocked for good | Stopped 3 m away, reported BLOCKED after 73 s |

**Honest notes:** our target is 95 out of 100 trips; 20 is a good sign, not proof. The 20 trips were
driven before the fix of problem 5 below, and 6 more after it (all arrived). The gaps beside obstacles
are small because a 47 cm wide robot is squeezing through a 75 cm gap. A real robot should have more room.

### Problems we hit

1. **It tried to drive through private rooms.** The tour never entered them, so parts of their walls
   were missing from the map and looked like a shortcut. The robot went back and forth at the doors.
   *Fix:* private rooms are now no-go zones.
2. **It ran into a low bag.** The camera saw the bag and marked it. Then the LiDAR looked over it, saw
   nothing, and erased it. *Fix:* the camera has its own 3D layer that the LiDAR cannot erase.
   *Lesson:* two sensors can disagree and both be right. Do not let one delete what the other saw.
3. **Glass had no safety margin.** Nav2 normally adds the no-go zones *after* the margins around walls.
   *Fix:* change the order. We found this by thinking it through, before it caused a crash.
4. **It gave up on people too quickly**, after about 25 seconds. *Fix:* it now tries for a bit over a
   minute.
5. **It stopped for an obstacle that did not exist**, always on the strip in the east corridor. The
   strip tilts the robot by 2 degrees, so the floor 2 m ahead seemed 7 cm high, and we counted
   everything above 6 cm as an obstacle. *Fix:* use the camera only up to 1.5 m, and only for things
   above 9 cm. *The price:* the camera now ignores objects lower than 9 cm.
   *Lesson:* all trips had arrived, so the result looked perfect. The log showed the hidden waiting.

6. **It was lost and stuck in a corner** (you found this one). Driven by keyboard, it scraped along
   walls. The wheels turned but the robot did not move, so it believed it was in the corridor while it
   stood in the corner of cabin A. It could not turn, and every route from there was forbidden.
   *Fix:* `rescue.py` now checks three things before each trip:
   - **Lost?** Only 30% of the laser points matched the map at the believed place, so it looks for a
     better one (problem 7 tells how).
   - **Tight corner?** It plans tiny turns and moves with its true outline until it has room.
   - **Inside a private room?** The no-go rule is switched off until it is out. Glass stays forbidden.

   *Lesson:* a robot must be able to notice that it is wrong. Our tests always started it in a good
   place, so we never saw this. Real users do unexpected things.

7. **It was confident but wrong.** We dropped the robot at random places without telling it. Our first
   version took the first good match near the place where it believed it was, and was wrong 6 times out
   of 18. *Fix:*
   - Drive the mapping tour through every room, so that the map knows them.
   - Compare the whole office, not only nearby.
   - Follow each laser beam: it cannot pass through a wall, so look-alike corners lose points.
   - If two places fit almost equally well, say LOST and do not drive.

   | 36 random places | Found itself | Said LOST | Confident but wrong |
   |---|---|---|---|
   | New method and new map | 26 | 10 | 0 |

   *Lesson:* for a robot, "I do not know" is a good answer. Being sure and wrong is the dangerous one.
   Half of the LOST cases were in the corridor, where many places look the same. Markers will help.
8. **The map jumped by 2 metres** on the first tour through the rooms. SLAM thought that it knew a corner
   and bent the map to fit. *Fix:* demand much stronger proof before closing a loop.

### Switching off and on

`position_memory.py` writes the position to a small file every few seconds. At the next start, the robot
compares the laser with two places: the remembered one and the dock. It takes the one that fits. If
neither fits, `go_to.py` searches the whole map before the first trip.

Tested once each: switched on inside the workspace, cabin A and the conference room, and switched off
and on at cabin B's door. Every trip after that arrived.

### Markers: for places that look alike

A corridor looks the same to a laser almost everywhere. Restaurant robots solve this with markers fixed
in the building, so we do too. An **AprilTag** is a printed square, like a simple QR code, with a number.

1. `markers.yaml` lists where each marker is. `make_markers.py` draws them for printing.
2. The colour camera sees marker 6, and our list says "marker 6 is in the east corridor".
3. That tells the robot *roughly* where it is. The laser then finds the exact spot and confirms it.
4. If the robot is unsure and sees no marker, it turns around on the spot to look for one.

**Why not only markers?** A single marker gives the angle badly, and somebody might move one. Marker and
laser check each other.

The markers hang low, 30 cm above the floor, because our camera looks down to find bags.

Measured at the same 36 random spots, without telling the robot where it is:

| Method | Found | Lost | Confident but wrong |
|---|---|---|---|
| Laser only | 26 | 10 | 0 |
| Laser and markers | 36 | 0 | 0 |

It was at most 6 cm off and needed 6 to 64 seconds. Real markers get dirty, badly lit or hidden, so expect
somewhat worse results in a real office.

### Try it yourself

Terminal 1: `ros2 launch coffee_robot_navigation navigation.launch.py`

Terminal 2:

1. `ros2 run coffee_robot_navigation go_to.py cabin_a`
2. While it drives, in a third terminal: `ros2 run coffee_robot_sim obstacle.py add 8.6 1`
   (remove it with `obstacle.py remove`).
3. `obstacle.py add 13 1 --kind wall`, then `go_to.py conference_room`. It takes the other way round.
4. `obstacle.py add 5 2`, then `go_to.py kitchen`. The door is blocked, so it waits, then reports it.
5. Change `slow_percent` in `zones.yaml`, run `make_zones.py`, restart, and watch the strips.

### Check yourself

- What is the difference between the planner and the controller?
- Why does the robot stay in the middle of the corridor, although nobody told it to?
- Why can the LiDAR not see a bag on the floor?
- Why do we need the collision monitor when the planner already avoids obstacles?

### Not realistic yet

- If somebody carries the robot to a place that looks like another one, it says LOST and needs help.
- The collision monitor is software, **not certified safety**. The real robot also needs an emergency
  stop button and a bumper.
- Glass is known only because we marked it. An ultrasonic sensor on the real robot would help with
  glass doors that are sometimes open and sometimes closed.
- Our "people" are boxes that slide. Real people are less predictable.

---

## Checkpoint 5: the coffee service

**What:** People order on a web page. The robot fetches the cup, brings it to the door, tells the person,
waits, and goes home.

**Why:** Until now we had a robot that drives. This makes it a *coffee* robot.

### How it works

```
order page ----\                                   /--> robot (go to kitchen, cabin A, dock)
                web server -> database -> worker --
kitchen page --/                                   \--> messages on the pages
```

For a backend developer this is familiar: a controller (`web.py`), a repository (`store.py`) and a service
(`worker.py`). The only unusual part is that one "service call" drives a robot through the office.

The life of an order:

```
QUEUED -> LOADING -> ON_THE_WAY -> ARRIVED -> DONE
                         |            |
                         +--> RETURNING (blocked, or nobody came) -> RETURNED
```

| Situation | What happens |
|---|---|
| Two orders | Both cups in one trip. Same door = one stop. |
| Kitchen is slow | Reminder after 2 minutes, cancelled after 10 |
| Nobody takes the cup | Reminder after 2 minutes, back to the kitchen after 5 |
| The way is blocked | Asks for help on the kitchen page, waits 1 minute, tries once more, then brings the cup back |
| The program restarts | Orders are in the database. It remembers which cups are on board. |

### Where it lives

All in `src/coffee_robot_service/`:

| File | Job |
|---|---|
| `coffee_robot_service/worker.py` | The steps of a delivery |
| `coffee_robot_service/store.py` | Saves orders, and allows only sensible next steps |
| `coffee_robot_service/web.py` | The web server |
| `web/` | The two pages |
| `config/service.yaml` | Drinks, number of cups, waiting times |
| `scripts/coffee_service.py` | Connects all of this to the robot |
| `test/test_service.py` | Tests the workflow in one second, without a robot |

### Decisions

- **No new packages.** Python already has a web server and a database (SQLite). Enough for a prototype.
- **`worker.py` knows nothing about ROS.** So we can test "nobody comes for 5 minutes" without waiting.
- **One lock around every step.** If you press "I took my drink" at the very moment the time runs out,
  exactly one of the two wins.

### What we measured

One full run in the simulated office, 7 minutes, three orders, all delivered:

- Two cups to two rooms in one trip.
- We killed the service with a cup on board. After the restart it went on to the right room.
- A box stood exactly at cabin A's door. After almost 2 minutes of trying, the robot asked for help. We
  removed the box and pressed "The way is clear", and it delivered.

"Nobody takes the cup" and "the kitchen never loads" were tested only without the robot, with simulated time.

### Try it yourself

1. `ros2 launch coffee_robot_service coffee.launch.py`
2. Open `http://localhost:8080` and order a coffee.
3. Open `http://localhost:8080/kitchen` in a second tab. Press "Loaded" when the robot is there.
4. Order again, but do not take the cup. What happens after 2 and after 5 minutes?

### Check yourself

- Why does the database remember that a cup is on board?
- Why can an order not jump from QUEUED to DONE?

### Not realistic yet

- **The robot cannot feel whether a cup is there.** It trusts the buttons. A small weight sensor would help.
- **You must keep the page open** to be told. Real push messages need an outside service.
- **No login.** Anybody who can open the page can press any button. Use it only on a trusted network.

---

## Checkpoint 6: noticing people

**What:** The robot recognises people, works out where they are walking, and slows down near them. In the
dark it uses infrared.

**Why:** Until now a person was just "something in the way", like a box. It did not hit anybody, but it drove
past them at full speed. That feels rude, and people step into its path without warning.

### How it works

```
people camera --> AI finds people --> distance --> tracker --> speed rule --> speed limit
(colour, depth,   (YOLOX-Tiny)        (depth       (where will
 infrared)                             camera)      they be?)
```

1. **Find.** A small neural network called YOLOX-Tiny looks at 4 pictures per second. It has already learned
   what people look like from a huge photo collection, so we did not train anything.
2. **Measure.** The depth camera says how far away that person is.
3. **Track.** One picture shows *where* somebody is. Several pictures show *how they move*. This uses a
   "Kalman filter": guess where the person should be now, look, and correct the guess.
4. **Decide.** How close will this person be within the next 2 seconds? The closer, the slower: full speed
   (0.45 m/s) at 3.5 m, down to 0.15 m/s at 1.2 m. So somebody walking *towards* us counts as closer than
   somebody walking away.

**Infrared:** A real depth camera has its own infrared lamp, invisible to us. When the colour picture is too
dark, the robot switches to the grey infrared picture.

### Decisions

- **A second camera, looking slightly up.** The first one looks at the floor to find bags, and sees only
  legs. We measured it: with legs only, the AI was often unsure. With the whole person it was sure every time.
- **YOLOX** because its licence (Apache 2.0) also allows commercial use, and it runs on the OpenCV we
  already had. The better-known Ultralytics YOLO has a stricter licence.
- **AI makes the robot polite, not safe.** The AI can only *lower* the speed. Not hitting anybody is still the
  job of the collision monitor, which uses simple distances and no AI. If the people camera goes silent, the
  robot drives at half speed.

### Where it lives

`src/coffee_robot_people/`: `detector.py` (find), `tracker.py` (follow), `speed.py` (decide),
`people_watcher.py` (connects them to the robot), `config/people.yaml` (all numbers to play with).

### What we measured

| Question | Result |
|---|---|
| Finds a walking person by day | every checked picture, 1 to 7.5 m |
| Finds them in the dark with infrared | every checked picture up to about 4.5 m, rarely beyond |
| Speed while passing somebody coming towards us | 0.15 m/s, before: 0.45 |
| Speed next to a standing person | 0.15 m/s |
| Imagined people in an empty office | none in a 72 second trip |
| Price | 39 instead of 31 seconds for a trip past one person |

### Problems on the way

1. **Pictures got lost** between the programs because they were too big. *Fix:* smaller pictures.
2. **Our simulated person stood waist-deep in the floor**, and we first blamed the AI. *Lesson:* look at the
   picture before changing the program.
3. **It sped up right beside a standing person**, because they had left the picture and were forgotten.
   *Fix:* it remembers people beside it until they are behind it.

### Try it yourself

1. `ros2 launch coffee_robot_service coffee.launch.py`
2. Second terminal: `ros2 run coffee_robot_sim people.py walk 16 1.55 3 1.55`
3. Order a coffee. In RViz a person is an orange pillar, and the arrow shows where they will be in 1 second.
4. Night: add `room_light:=0.02` to the first command.
5. The AI on your own webcam: `ros2 run coffee_robot_people try_detector.py`

### Check yourself

- Why does the robot slow down more for somebody coming closer than for somebody at the same distance
  walking away?
- Why is the AI not allowed to be the emergency brake?

### Not realistic yet

- **One simulated person**, always with the same clothes. Real people differ, sit, carry things, or are
  partly hidden.
- **Our infrared is calculated**, not real.
- **It looks only forward** (86 degrees). It does not notice somebody coming from the side or from behind.
- **Simulated people do not notice the robot** and would walk straight through it.
