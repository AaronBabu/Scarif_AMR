You are Claude Code acting as a senior robotics engineer. Create a complete, runnable ROS 2 Humble + Gazebo (gz-sim / Harmonic-or-newer) project that implements an “AMR Game” simulation environment and an LLM-driven controller that outputs continuous motion commands (drive distances and turn angles), NOT just high-level tool calls.

GOAL
Build a minimal but real AMR game loop where:
- Gazebo sim runs a differential-drive robot in a small warehouse-like world.
- A “Game Master” node spawns tasks (pickup/dropoff zones, deadlines, points).
- An “LLM Policy” node observes state and outputs continuous actions:
    action = { d_forward_meters, d_turn_radians, speed_mps, reason }
- An “Executor” node converts those actions into /cmd_vel (or a twist mux) and drives the robot for exactly the requested distance/turn using odometry feedback.
- A “Logger” node records episodes as JSONL for fine-tuning (prompt->action->outcome).
- Provide a baseline “heuristic policy” that works without an LLM for debugging.

HARD REQUIREMENTS
1) ROS 2 Humble. Provide install/run instructions for Ubuntu 22.04.
2) Gazebo (gz-sim). Provide a world file in the repo (simple warehouse with obstacles) and a diff-drive robot model (SDF/URDF) with lidar or depth + odom.
3) Control is continuous. The policy output must include:
   - d_forward_meters: float (clamped, e.g. [-2.0, 2.0])
   - d_turn_radians: float (clamped, e.g. [-pi, pi])
   - speed_mps: float (0..1.0)
   - optional: “reason” string (short)
4) Executor must be closed-loop: use /odom to drive the commanded distance and heading change precisely; stop at the end; handle overshoot.
5) Observations must be compact and LLM-friendly:
   - pose (x,y,yaw), linear vel, angular vel
   - battery %, current score
   - current active task (pickup zone, dropoff zone, time remaining)
   - a small local obstacle summary derived from lidar: e.g. 36-bin polar histogram of min ranges
   - last action and whether it succeeded or got stuck
6) Safety: stop if obstacle too close; recovery if stuck (e.g. back up then turn).
7) Dataset logging:
   - Each step logs a “prompt” object (the observation + task list + rules),
     the “action” object (d_forward_meters, d_turn_radians, speed_mps),
     and “result” metrics (collision flags, progress-to-goal, reward delta, time).
   - Output JSONL episode files with deterministic schema.
8) Provide an OpenAI/LLM adapter interface but keep it pluggable:
   - Default: a local “mock LLM” that returns a safe action.
   - Optional: an adapter that calls an external LLM via HTTP (but gate it behind a flag and keep secrets out of repo).
   - The LLM prompt must instruct the model to output STRICT JSON matching the action schema.

REPO STRUCTURE
Create a single git repo with:
- README.md with setup and commands
- a ROS 2 workspace (src/) containing packages:
  1) amr_game_description (robot + world)
  2) amr_game_bringup (launch files)
  3) amr_game_msgs (custom messages/services if needed)
  4) amr_game_master (task generator + scoring + episode reset service)
  5) amr_llm_policy (policy node + adapters + prompt templates)
  6) amr_action_executor (distance/turn executor using odom feedback)
  7) amr_game_logger (JSONL logger + schema)
- launch/ files to start everything with one command
- configs/ for clamps, reward weights, lidar binning, etc.

GAME DESIGN
- Map has named zones: START, PICKUP_A, PICKUP_B, DROPOFF_1, DROPOFF_2, CHARGER
- Tasks: “Go to PICKUP_X then go to DROPOFF_Y within T seconds for points”
- Reward/points: time penalty, collision penalty, success bonus
- Episode ends after N tasks or timeout; reset robot pose and tasks.

ENGINEERING DETAILS
- Use rclpy for nodes unless there is a strong reason for rclcpp.
- Use nav_msgs/Odometry for feedback; geometry_msgs/Twist for cmd_vel.
- Implement turning and straight driving as two phases with PID-ish control.
- Provide unit tests for: lidar binning, schema validation, action clamping, executor termination.
- Make sure packages build with colcon build.

DELIVERABLES
Output:
1) All source code files (with correct paths)
2) All package.xml and setup.py / CMakeLists where needed
3) All launch files
4) README with exact commands to run:
   - build
   - run sim
   - run game + heuristic
   - run game + mock LLM
   - run game + external LLM adapter (example)
5) Example JSONL episode output snippet.

IMPORTANT
- Don’t hand-wave. Write real code.
- Keep it minimal but complete.
- If something is nontrivial, implement a simple version now and leave TODOs only where unavoidable.
- Ensure the LLM is making distance+turn decisions each step, not “go to waypoint”.
- The system must run in a discrete timestep loop: every dt (e.g. 1s), observe->policy->execute action (which may take variable time but is tracked), then repeat.

Proceed to generate the entire repository contents in your answer.
