# One item seen by the camera. header.stamp is the image acquisition time, not the publish time.
std_msgs/Header header
string item_id
string item_class
# Centre of the item's top face, valid at header.stamp.
geometry_msgs/Pose pose
# Size along the item's own x, y, z axes [m].
geometry_msgs/Vector3 size
