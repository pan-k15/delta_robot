# header.stamp is the encoder sample time.
std_msgs/Header header
# Accumulated belt travel from the encoder [m]; does not wrap.
float64 position
# Belt speed, positive downstream [m/s].
float64 speed
