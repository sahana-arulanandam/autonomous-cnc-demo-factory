# LinuxCNC controller state as reported by the gateway (GET /status), converted to SI.
# Machine coordinates = LinuxCNC joint coordinates (trivkins). Home = 0, Z negative downward.
std_msgs/Header header

bool gateway_reachable        # last HTTP poll of the gateway succeeded
bool connected                # gateway reports a live LinuxCNC session (process liveness checked)
string reason                 # why not reachable / not connected; empty otherwise
float64 gateway_latency_s     # round-trip of the last status poll

string task_state             # ESTOP | ESTOP_RESET | OFF | ON
bool estop
bool ext_estop_pressed        # simulated external e-stop button (HAL chain)
bool all_homed
string task_mode              # MANUAL | AUTO | MDI
string interp_state           # IDLE | READING | PAUSED | WAITING
string exec_state
bool paused

float64[3] position_machine_m
bool position_work_valid      # false if XY rotation is active
float64[3] position_work_m
float64 velocity_m_s

string work_offset_name       # e.g. G54
float64[3] work_offset_m      # active G5x offset
float64[3] g92_offset_m
float64[3] tool_length_offset_m
int32 tool_in_spindle

bool probe_tripped
float64[3] probed_position_machine_m

int32[] tool_ids              # LinuxCNC tool table (read live)
float64[] tool_radius_m
float64[] tool_length_m
