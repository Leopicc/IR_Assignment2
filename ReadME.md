# Group 11 assignment 2
## Authors
Erba Lorenzo\
Fusari Nicolò\
Piccoli Leonardo Arduino

## Content
* scripts/
  - brainNode.py
  - manipulator_node.cpp
  - visionNode.py
* srv/
  - GetCubePositions.srv
  - Trigger.srv
* action/
  - MoveAndGrasp.action
* launch/
  - assignment.launch.py
  - camera.launch.py
- CMakeLists.txt
- package.xml
- report2.pdf

### Launch package
Before building the packages it may be necessary to launch the following commands:\
`pkill -9 -f gz`\
`pkill -9 -f ros2`\
`pkill -9 -f ruby`\
`pkill -9 -f rviz`\
so that the launch of every node is delayed of 3 seconds to allow coordination between components.\
\
Then the packages con be built and sourced with\
`colcon build`\
and\
`source install/setup.bash`\
\
After building and sourcing the package, it can be launched with:\
`ros2 launch group11_assignment_2 assignment.launch.py` \
or, to have in terminal only the output log of the nodes in this package:\
`ros2 launch group11_assignment_2 assignment.launch.py | grep -E "brain_node|vision_node|manipulator_node"`
