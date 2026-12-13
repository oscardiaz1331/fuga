# State of the whole race, published by the arbiter

uint8 WAITING=0   # Configured, start not given yet (arbiter inactive)
uint8 RUNNING=1
uint8 FINISHED=2  # Every robot has finished

std_msgs/Header header  # stamp: sim time of this status
uint8 state
RobotResult[] robots    # In the order of the arbiter's robots parameter
