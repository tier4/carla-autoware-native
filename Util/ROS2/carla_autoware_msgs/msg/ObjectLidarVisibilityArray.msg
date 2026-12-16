# Per-object LiDAR visibility of one ground-truth sample.
# header has the stamp and frame of the TrackedObjects sample it describes.

std_msgs/Header header
builtin_interfaces/Time capture_stamp   # simulation time of the LiDAR captures counted (equal to header.stamp when aligned)
uint64 frame                            # CARLA frame of the sample
uint16 lidars_expected                  # LiDARs used as the visibility source
uint16 lidars_counted                   # of those, the captures that matched this sample
bool scene_incomplete                   # some object in range is missing from the RGL scene (see STATUS_NOT_IN_SCENE)
ObjectLidarVisibility[] objects
