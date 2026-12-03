# RobotGaitCommand.msg
# Robot ID
uint16 robot_id
# Gait type
uint16 gait_type
# Body height
float32 body_height
# Step height
float32 leg_height


# RobotGaitConstants.msg
uint16 GAIT_TYPE_IDLE = 0
uint16 GAIT_TYPE_TROT = 1
uint16 GAIT_TYPE_TROT_RUN = 2
uint16 GAIT_TYPE_CLIMB_STAIR = 3
uint16 GAIT_TYPE_TROT_OBST = 4