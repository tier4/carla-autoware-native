# LiDAR visibility of one ground-truth object, as observed by CARLA's simulated
# LiDARs (RGL), for one sample of /perception/object_recognition/ground_truth/objects.
# Published by sensor.other.autoware_objects. One element per TrackedObject of the
# sample, matched by object_id.

uint8 STATUS_NOT_EVALUATED=0   # no LiDAR visibility source for this sample (clairvoyant mode)
uint8 STATUS_VISIBLE=1         # at least one LiDAR return on the object
uint8 STATUS_NO_RETURNS=2      # the object is fully in the RGL scene but got no return (occluded / out of range / between rays)
uint8 STATUS_NOT_IN_SCENE=3    # the object is missing, wholly or partly, from the RGL scene: visibility unknown
uint8 STATUS_NO_CAPTURE=4      # no LiDAR capture matched this sample

uint8 SOURCE_NONE=0
uint8 SOURCE_FULL_RESOLUTION=1 # counts of the returns the simulated LiDARs output (exact)
uint8 SOURCE_LIGHTWEIGHT=2     # counts on a subset of the rays (rgl_visibility_only); the full-resolution count is estimated

unique_identifier_msgs/UUID object_id   # TrackedObject.object_id of the same object
uint32 actor_id                         # CARLA actor id
uint8 status
uint8 source
uint32 observed_points                  # returns counted on the traced rays, summed over the LiDARs
float32 ray_sampling_ratio              # traced rays / full-pattern rays (1.0 for full resolution, 0 if not evaluated)
float32 estimated_full_points           # SOURCE_FULL_RESOLUTION: observed_points; SOURCE_LIGHTWEIGHT: estimate; NaN otherwise
uint16 lidars_counted                   # LiDAR captures summed into observed_points
float32 distance_m                      # horizontal distance from the ego base_link to the box center
bool detection_evaluated                # the detection model was evaluated for this object
float32 detection_probability           # P(detected) given by the detection model (NaN if not evaluated)
bool detected                           # the object is in the DetectedObjects of this sample (before publishing delay)
