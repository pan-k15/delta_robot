# Where one item ended up in a tray.
string item_id
uint32 tray
uint32 row
uint32 col
bool placed
# False when the final pose could not be measured; the error fields are then meaningless.
bool error_measured
# Measured minus target, in the tray frame [m].
float64 error_x
float64 error_y
# Measured minus target yaw [rad].
float64 error_yaw
FailureReason failure
