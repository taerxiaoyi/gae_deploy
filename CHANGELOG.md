# Change log

## [1.2.0.9] - 2026-09-10

### Added
- Collection body msg
- Collection hands msg
- Robot joint rotation test case
- Add Green required qos dds setting
- Add simulation robot mujoco hands pipeline (inclue passive hand joints)
- Add warmup and publish keypoints when hands init to safe pose

### Changed
- Change prefix to suffix in order to fit ros2 rules
- For rt topics also add suffix

## [1.2.0.8] - 2026-09-07

### Added
- Add Sber Green Cyclonedds sdk
- Add Mocap Task V5 prase logic

### Fixed
- Change print log and writing log to async mode

### Changed
- Change Green robot backend logic using Green sdk

## [1.2.0.7] - 2026-08-24

### Added
- Add computer gamepad for mujoco robots simulation
- Add mocap keypoints visualization in mujoco robots simulation
- Add localmocap and webgateway service installation
- Add current robot state and status

### Fixed
- Fix different robots keypoints visualization render error

### Changed
- Sending Mocap used msg before inference

## [1.2.0.6] - 2026-08-20

### Added
- Add runtime status function to record runtime info
- Send runtime info via HTTP
- Send internal and external mocap data to dashboard 
- Add liner acceleration data in simulate robot mujoco
- Simulate sending robot state when using o1 simulation
- Add local mocap domain id
- Add web gate way func

### Changed
- Simplify g1 exec code

### Fixed
- O1 Simulation need robot state

## [1.2.0.5] - 2026-08-11

### Added
- Add Cpp-httplib for http connection
- Extract http control server from Listener

### Changed
- Exchange Policy V4 keypoints and self observation position

## [1.2.0.4] - 2026-08-06

### Added
- Support mocap msg version v1 and v2

### Changed
- Set hands init time to 2 seconds

### Fixed
- Fix wuji hand test code right hand open error
- Fix hand mocap waiting error
- Fix o1 debug mode exit when sending hands command via sending body command at the same time

## [1.2.0.3] - 2026-07-28

### Added
- Add o1 low level gae logic
- Add imitate self robot func
- Add sim2real preparation phrase skip flag
- Add Robot green config
- Add cmd receive time flag for simulation

### Changed
- Extract sim2real btn logic to hareware

### Fixed
- Sim2real preparation phrase enable warmup
- O1 low level gae send default action

## [1.2.0.2] - 2026-07-08

### Added
- Add Mocap Task V4 prase logic and V4 idl support

## [1.2.0.1] - 2026-06-11

### Added
- Support for Wlrobot O1 to switch to debug mode automatically
- Support for Wlrobot O1 to switch to GAE mode automatically
- Add web ctrl gimbal related topic

### Changed
- Deploy policy version starts from 1.2.0

### Fixed
- Fix blending phrase current pos error

## [1.4.8] - 2026-05-29

### Added
- Extract common workflow logic
- Add gimbal manipulation test case
- Add robot IMU linear velocity 

## [1.4.7] - 2026-05-20

### Added
- Add register_build_option to simplify build option logic
- Add gimbal general framework for compatibility
- Add Common Gamepad support
- Add head gimbal rotation test case
- Add head gimbal enable parameter
- Add Mocap Task V3 parse logic

### Fixed
- Fix robot rotation bug when start policy 

## [1.4.6] - 2026-05-13

### Added
- Fully Decoupled the hand control module from the robot backend control logic 

## [1.4.5] - 2026-05-11

### Added
- Add hands_manipulation test case to publish hand state data all the time
- Add hands_order_reversed parameters

### Fixed
- Fix publish hand state data error
- Fix Brainco Revo2 hands cmd order error

## [1.4.4] - 2026-05-09

### Added
- Add close fingers test case for hands_manipulation and extract common action mode
- Add brainco revo2 hands support for Unitree G1
- Add hands moving to fist pose during init process
- Enable enter zero_torque_state switch

## [1.4.3] - 2026-05-08

### Added
- Add Robot to UE5 data control flag (Use common gamepad to support all wireless remote and provide codec logic)
- Add Hands State publisher 
- Fix inspire close fingers default UE pose error

## [1.4.2] - 2026-05-06

### Fixed
- Fix model compile error when using NPU on intel NUC (use THROUGHPUT PerformanceMode instead)
- Fix brainco revo2 sdk hands order bug (first right and then left hand)
- Fix inspire dfx fingers order bug (pinky, ring, middle, index, thumb-bend, thumb-rotation)
- Fix inspire dfx close fingers and close hands predefine action error

## [1.4.1] - 2026-04-30

### Added
- Add base dir path for task config to simplify configuration
- Add wuji, inspire predefined open, close fingers and close hands mocap data (including normalization data)

## [1.4.0] - 2026-04-29

### Changed
- Extract parsing hands logic to hand backend and apply it to base env level
- Add publisher_MocapUEHandMsg function to simulate any hands from open to close loop 

## [1.3.5] - 2026-04-27

### Changed
- Enable hands input normalization (set values to the range [0, 1]) 0 stands for close and 1 stands for open

## [1.3.4] - 2026-04-24

### Added
- Support save printing log for each run
- Let publisher_MocapUEMsg support different robot stand pose

### Fixed
- Fix publisher_MocapUEMsg default stand pose

## [1.2.1] - 2026-02-05

### Add
- Install support Ch-En version
- Version file sync with install folder file

### Fixed
- Solve O1 dds error in webctrl mode

## [1.2.0] - 2026-01-19

### Add
- Support select mocap Network card

### Fixed
- Solve dds link error
