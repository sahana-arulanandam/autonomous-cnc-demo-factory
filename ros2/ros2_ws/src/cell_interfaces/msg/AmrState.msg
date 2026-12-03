std_msgs/Header header
string state            # IDLE | NAVIGATING | DOCKING | UNDOCKING | TRANSFERRING | FAILED
string target           # station of the current/last navigation or dock
string docked_at        # station name if docked, else empty
float64 x               # map frame (m, rad); ground-truth odometry in simulation
float64 y
float64 yaw
int32 nav_attempt       # increments per NavigateToStation goal
string last_result      # code of the last finished action
