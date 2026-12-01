#include <mocap_optitrack/marker_publisher.h>

#include <cmath>
#include <geometry_msgs/PointStamped.h>

namespace mocap_optitrack
{

MarkerPublisher::MarkerPublisher(ros::NodeHandle& node) : nh(node)
{
  nh.param("marker_config/enabled", enabled, true);
  nh.param<std::string>("marker_config/frame_id", frameId, "world");
  nh.param<std::string>("marker_config/topic_prefix", topicPrefix, "markers");
}

void MarkerPublisher::publishPoint(const std::string& key, const Marker& marker,
                                   const ros::Time& stamp, const Version& version)
{
  if (!std::isfinite(marker.x) || !std::isfinite(marker.y) || !std::isfinite(marker.z))
    return;

  auto& topic = topics[key];
  if (!topic.publisher)
  {
    topic.publisher = nh.advertise<geometry_msgs::PointStamped>(topicPrefix + "/" + key + "/point", 1);
    ROS_INFO_STREAM("Publishing marker on " << topic.publisher.getTopic());
  }
  topic.lastSeen = ros::WallTime::now();

  geometry_msgs::PointStamped msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = frameId;
  // Match the existing rigid body publisher's coordinate convention.
  if (version < Version("2.0") && version >= Version("1.7"))
  {
    msg.point.x = -marker.x;
    msg.point.y = marker.z;
  }
  else
  {
    msg.point.x = marker.x;
    msg.point.y = -marker.z;
  }
  msg.point.z = marker.y;
  topic.publisher.publish(msg);
}

void MarkerPublisher::publish(const ros::Time& stamp, const ModelFrame& frame, const Version& version)
{
  if (!enabled)
    return;

  for (const auto& marker : frame.labeledMarkers)
  {
    // NatNet's labeled-marker section also contains standalone points.
    // Use classification flags, not ID bits: standalone IDs are arbitrary.
    if (!marker.occluded && !marker.hasModel && marker.unlabeled && !marker.active)
      publishPoint("id_" + std::to_string(marker.id), marker.position, stamp, version);
  }

  // Do not publish legacy otherMarkers: they lack active/passive flags and
  // would duplicate standalone points already received with IDs in NatNet 3+.

  // Unlabeled point IDs may change after occlusion. Retire unused publishers
  // so long sessions do not accumulate a publisher for every past ID.
  const auto now = ros::WallTime::now();
  for (auto it = topics.begin(); it != topics.end();)
  {
    if ((now - it->second.lastSeen).toSec() > 5.0)
      it = topics.erase(it);
    else
      ++it;
  }
}

}  // namespace mocap_optitrack
