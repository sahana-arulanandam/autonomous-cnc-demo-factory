# Simulated camera estimate of the workpiece pose (deterministic sensor model, NOT metrology).
# Pose of the stock's work-zero corner expressed in frame 'fixture_nominal' (where that corner should be).
std_msgs/Header header
string part_id
geometry_msgs/Pose pose
bool valid
float64 confidence        # 0..1
string reason             # why invalid
