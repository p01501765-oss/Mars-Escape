# RobotModeCommand.msg
# Description of the robot's operation mode

# Possible operation modes
string mode  # Operation mode: REST, TROT, CRAWL, STAND, etc.

# Optional: Add additional parameters
uint16 robot_id  # Robot identifier (if multiple robots are used)