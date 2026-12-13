# One robot in a race, as the arbiter sees it

uint8 WAITING=0   # Has not moved yet
uint8 RUNNING=1
uint8 EXIT=2      # Same three outcomes as fuga_eval::Result
uint8 TIMEOUT=3
uint8 NO_START=4

string name       # Its namespace, e.g. r0
string algorithm  # Agent it runs, e.g. wall_follower
uint8 state
float64 time_s         # From when it started moving. Only valid once finished
float64 path_length_m  # Only valid once finished
float64 coverage       # Fraction of the maze cells it has been in (0-1), live
uint32 rank            # 1 = first; full ties share it. 0 if it has not exited (yet)
