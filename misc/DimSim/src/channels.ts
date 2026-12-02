// Every DimSim channel; dimos's dimsim_connection.py uses the same names. No imports, so browser and bridge both load it.
// Published by the browser; the bridge forwards only these.
export const CH_IMAGE = "/color_image#sensor_msgs.Image";
export const CH_DEPTH = "/depth_image#sensor_msgs.Image";
// Published and read by the bridge itself.
export const CH_ODOM = "/odom#geometry_msgs.PoseStamped";
export const CH_LIDAR = "/lidar#sensor_msgs.PointCloud2";
export const CH_CMD_VEL = "/cmd_vel#geometry_msgs.Twist";
