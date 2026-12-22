// Every DimSim channel (dimsim_connection.py copies the names); no imports, so browser and bridge both load it.
export const CH_IMAGE = "/color_image#sensor_msgs.Image"; // from the browser
export const CH_DEPTH = "/depth_image#sensor_msgs.Image"; // from the browser
export const CH_ODOM = "/odom#geometry_msgs.PoseStamped";
export const CH_LIDAR = "/lidar#sensor_msgs.PointCloud2";
export const CH_CMD_VEL = "/cmd_vel#geometry_msgs.Twist";
