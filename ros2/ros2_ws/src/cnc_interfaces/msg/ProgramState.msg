# Current or last program run on the controller (gateway run record).
std_msgs/Header header
string run_id                 # empty if no run since gateway start
string program                # path relative to programs/ on the controller
string state                  # NONE | RUNNING | COMPLETED | FAILED | ABORTED | TIMEOUT | ESTOPPED | DISCONNECTED
string fault_code             # from (abort, CNC_FAULT <code>) in G-code, e.g. door_open_timeout
string reason
int32 current_line
float64 duration_s
bool end_marker_seen          # CNC_PROGRAM_END completion marker observed
string[] errors               # LinuxCNC error-channel texts during the run
