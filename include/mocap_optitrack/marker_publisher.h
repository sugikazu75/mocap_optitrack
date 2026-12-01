#ifndef MOCAP_OPTITRACK_MARKER_PUBLISHER_H
#define MOCAP_OPTITRACK_MARKER_PUBLISHER_H

#include <map>
#include <string>
#include <ros/ros.h>
#include <mocap_optitrack/data_model.h>

namespace mocap_optitrack
{

class MarkerPublisher
{
public:
  explicit MarkerPublisher(ros::NodeHandle& nh);
  void publish(const ros::Time& stamp, const ModelFrame& frame, const Version& version);

private:
  struct Topic
  {
    ros::Publisher publisher;
    ros::WallTime lastSeen;
  };
  void publishPoint(const std::string& key, const Marker& marker,
                    const ros::Time& stamp, const Version& version);

  ros::NodeHandle nh;
  bool enabled;
  std::string frameId;
  std::string topicPrefix;
  std::map<std::string, Topic> topics;
};

}  // namespace mocap_optitrack
#endif
