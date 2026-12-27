I want to collaborate with you on designing and eventually developing an autonomous indoor coffee-delivery robot.

I don't want you to immediately start coding or blindly follow my proposed architecture. I want you to act as a senior robotics engineer, robotics architect and technical collaborator.

Your job is to challenge my ideas, identify weaknesses, suggest better approaches and help us arrive at an architecture that is technically sound, maintainable and feasible within our budget.

## 1. Our vision

We want to build an autonomous mobile robot for a corporate office.

The robot should:
- Collect coffee from a designated kitchen.
- Navigate to cabins and conference rooms.
- Move autonomously through office corridors.
- Avoid people, furniture and unexpected obstacles.
- Deliver coffee safely.
- Return to its waiting or charging location.

Expected indoor travel distance is approximately 50–60 metres.

## 2. Our initial approach

Our current thinking is:

- Differential-drive mobile robot.
- Two independently controlled wheels and caster support.
- LiDAR for environmental perception.
- IMU and wheel encoders for localization.
- Optional depth camera.
- ROS 2 as the robotics middleware.
- Gazebo for simulation.
- RViz for visualization.
- SLAM Toolbox for mapping.
- Nav2 for autonomous navigation.
- URDF/Xacro for robot modelling.
- ros2_control for hardware control.

We are considering:
- Ubuntu 26.04
- ROS 2 Lyrical
- Gazebo Jetty
- Python and C++

However, these are our initial choices, not fixed requirements.

## 3. Constraints

- Total estimated hardware budget: ₹1–2 lakh.
- Simulation-first development.
- Avoid expensive hardware purchases until the architecture is validated.
- The robot will operate around people in a real office.
- The eventual system should be modular and maintainable.
- We want a realistic path from simulation to a physical robot.

## 4. My technical background

I have experience in backend development, Java, Spring Boot, Python, microservices, databases, APIs and distributed systems.

I am relatively new to ROS 2, Gazebo, SLAM, Nav2, robotics kinematics and autonomous navigation.

I want to understand the engineering decisions rather than simply receive generated code.

## 5. What I want from you initially

Let's have a technical architecture discussion.

Please:

1. Evaluate our proposed approach critically.
2. Identify missing components and overlooked requirements.
3. Suggest alternative hardware and software architectures where appropriate.
4. Explain whether our proposed technology stack is the best choice.
5. Discuss whether LiDAR alone is sufficient or whether we need additional sensors.
6. Discuss the best approach for localization, mapping and obstacle avoidance.
7. Explain the simulation-to-hardware transition and its challenges.
8. Suggest a practical architecture that balances reliability, complexity and budget.
9. Identify major technical risks and potential failure points.
10. Propose a phased development strategy.

For each major architectural decision, explain:
- Our proposed approach.
- Your recommended approach.
- Advantages and disadvantages.
- Cost and complexity implications.
- Why you recommend one over the other.

## 6. How we should collaborate

Do not immediately generate code, create files, install packages or modify the environment.

First, inspect our existing development environment when necessary, but ask before making system changes.

Let's discuss the architecture interactively. Ask me important questions when information is missing. Challenge my assumptions rather than simply agreeing with me.

We should finalise the architecture together before implementation begins.

Our objective is not just to make a robot move in Gazebo. It is to engineer a reliable autonomous indoor delivery robot that can eventually work in a real corporate office.
