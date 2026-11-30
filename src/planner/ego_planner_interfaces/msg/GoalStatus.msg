# Exact request as submitted on /ego/goal_pose_3d, including the sender's stamp.
geometry_msgs/PoseStamped goal

uint8 QUEUED=0
uint8 GLOBAL_SEARCH=1
uint8 GLOBAL_FIT=2
uint8 GLOBAL_READY=3
uint8 LOCAL_RETRY=4
uint8 TRAJECTORY_READY=5
uint8 SAFETY_STOP=6
uint8 REACHED=7
uint8 REJECTED=8
uint8 CANCELED=9

uint8 stage
string detail
