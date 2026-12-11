#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <mocap_nokov/rigid_body_publisher.h>

#if __has_include(<tf2/LinearMath/Quaternion.hpp>)
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2/utils.hpp>
#else
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/utils.h>
#endif

namespace mocap_nokov
{

namespace utilities
{
  geometry_msgs::msg::PoseStamped getRosPose(RigidBody const& body, bool newCoordinates)
  {
    geometry_msgs::msg::PoseStamped poseStampedMsg;
    if (newCoordinates)
    {
      poseStampedMsg.pose.position.x = body.pose.position.x;
      poseStampedMsg.pose.position.y = body.pose.position.y;
      poseStampedMsg.pose.position.z = body.pose.position.z;
  
      poseStampedMsg.pose.orientation.x = body.pose.orientation.x;
      poseStampedMsg.pose.orientation.y = body.pose.orientation.y;
      poseStampedMsg.pose.orientation.z = body.pose.orientation.z;
      poseStampedMsg.pose.orientation.w = body.pose.orientation.w;
    }
    else
    {
      // y & z axes are swapped in the Nokov coordinate system
      poseStampedMsg.pose.position.x = body.pose.position.x;
      poseStampedMsg.pose.position.y = -body.pose.position.z;
      poseStampedMsg.pose.position.z = body.pose.position.y;
  
      poseStampedMsg.pose.orientation.x = body.pose.orientation.x;
      poseStampedMsg.pose.orientation.y = -body.pose.orientation.z;
      poseStampedMsg.pose.orientation.z = body.pose.orientation.y;
      poseStampedMsg.pose.orientation.w = body.pose.orientation.w;
    }
    return poseStampedMsg;
  }   

  nav_msgs::msg::Odometry getRosOdom(RigidBody const& body, bool newCoordinates)
  {
    nav_msgs::msg::Odometry odometryMsg;

    if (newCoordinates)
    {
      odometryMsg.pose.pose.position.x = body.pose.position.x;
      odometryMsg.pose.pose.position.y = body.pose.position.y;
      odometryMsg.pose.pose.position.z = body.pose.position.z;

      odometryMsg.pose.pose.orientation.x = body.pose.orientation.x;
      odometryMsg.pose.pose.orientation.y = body.pose.orientation.y;
      odometryMsg.pose.pose.orientation.z = body.pose.orientation.z;
      odometryMsg.pose.pose.orientation.w = body.pose.orientation.w;
    }
    else
    {
      odometryMsg.pose.pose.position.x = body.pose.position.x;
      odometryMsg.pose.pose.position.y = -body.pose.position.z;
      odometryMsg.pose.pose.position.z = body.pose.position.y;

      odometryMsg.pose.pose.orientation.x = body.pose.orientation.x;
      odometryMsg.pose.pose.orientation.y = -body.pose.orientation.z;
      odometryMsg.pose.pose.orientation.z = body.pose.orientation.y;
      odometryMsg.pose.pose.orientation.w = body.pose.orientation.w;
    }

    return odometryMsg;
  }
}

RigidBodyPublisher::RigidBodyPublisher(rclcpp::Node::SharedPtr &node, 
  Version const& sdkVersion,
  PublisherConfiguration const& config) :
    config(config), tfPublisher(node)
{
  if (config.publishPose)
    posePublisher = node->create_publisher<geometry_msgs::msg::PoseStamped>(config.poseTopicName, 1000);

  if (config.publishPose2d)
    pose2dPublisher = node->create_publisher<mocap_nokov::msg::Pose2D>(config.pose2dTopicName, 1000);

  if (config.publishOdom)
    odomPublisher = node->create_publisher<nav_msgs::msg::Odometry>(config.odomTopicName, 1000);

  useNewCoordinates = (sdkVersion >= Version("3.0"));
}

RigidBodyPublisher::~RigidBodyPublisher()
{

}

void RigidBodyPublisher::publish(rclcpp::Time const& time, RigidBody const& body, rclcpp::Logger logger)
{
  // don't do anything if no new data was provided
  if (!body.hasValidData())
  {
    return;
  }

  // NaN?
  if (body.pose.position.x != body.pose.position.x)
  {
    return;
  }

  geometry_msgs::msg::PoseStamped pose = utilities::getRosPose(body, useNewCoordinates);
  nav_msgs::msg::Odometry odometry = utilities::getRosOdom(body, useNewCoordinates);

  pose.header.stamp = time;
  odometry.header.stamp = time;

  if (config.publishPose)
  {
    //pose.header.frame_id = config.parentFrameId;
    pose.header.frame_id = std::to_string(body.iFrame);
    posePublisher->publish(pose);
  }

  tf2::Quaternion q(pose.pose.orientation.x,
                   pose.pose.orientation.y,
                   pose.pose.orientation.z,
                   pose.pose.orientation.w);


  if (config.publishOdom)
  {
    if (body.hasSdkVelocity)
    {
      if (useNewCoordinates)
      {
        odometry.twist.twist.linear.x = body.xVel;
        odometry.twist.twist.linear.y = body.yVel;
        odometry.twist.twist.linear.z = body.zVel;

        odometry.twist.twist.angular.x = body.rollVel;
        odometry.twist.twist.angular.y = body.pitchVel;
        odometry.twist.twist.angular.z = body.yawVel;
      }
      else
      {
        // Legacy Nokov coordinates swap y and z: y'=-z, z'=y.
        odometry.twist.twist.linear.x = body.xVel;
        odometry.twist.twist.linear.y = -body.zVel;
        odometry.twist.twist.linear.z = body.yVel;

        odometry.twist.twist.angular.x = body.rollVel;
        odometry.twist.twist.angular.y = -body.yawVel;
        odometry.twist.twist.angular.z = body.pitchVel;
      }
    }

    odometry.pose.covariance.fill(-1.0);
    odometry.twist.covariance.fill(-1.0);

    odometry.header.frame_id = config.parentFrameId;
    odometry.child_frame_id = config.childFrameId;
    odomPublisher->publish(odometry);
  }

  // publish 2D pose
  if (config.publishPose2d)
  {
        mocap_nokov::msg::Pose2D pose2d;
        pose2d.x = pose.pose.position.x;
        pose2d.y = pose.pose.position.y;
        pose2d.theta = tf2::getYaw(q);
        pose2dPublisher->publish(pose2d);
  }

  if (config.publishTf)
  {
    geometry_msgs::msg::TransformStamped transformStamped;
    transformStamped.header.frame_id = config.parentFrameId;
    transformStamped.header.stamp = time;
    transformStamped.child_frame_id = config.childFrameId;
    transformStamped.transform.rotation = pose.pose.orientation;
    transformStamped.transform.translation.x = pose.pose.position.x;
    transformStamped.transform.translation.y = pose.pose.position.y;
    transformStamped.transform.translation.z = pose.pose.position.z;

    tfPublisher.sendTransform(transformStamped);
  }
}


RigidBodyPublishDispatcher::RigidBodyPublishDispatcher(
  rclcpp::Node::SharedPtr &node, 
  Version const& sdkVersion,
  PublisherConfigurations const& configs)
{
  for (auto const& config : configs)
  {
    rigidBodyPublisherMap[config.rigidBodyId] = 
      RigidBodyPublisherPtr(new RigidBodyPublisher(node, sdkVersion, config));
  }
}

void RigidBodyPublishDispatcher::publish(
  rclcpp::Time const& time, 
  std::vector<RigidBody> const& rigidBodies,
  rclcpp::Logger logger
  )
{
  for (auto const& rigidBody : rigidBodies)
  {
    auto const& iter = rigidBodyPublisherMap.find(rigidBody.bodyId);

    if (iter != rigidBodyPublisherMap.end())
    {
      (*iter->second).publish(time, rigidBody, logger);
    }
  }
}


} // namespace
