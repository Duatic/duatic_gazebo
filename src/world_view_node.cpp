/*
 * Copyright 2026 Duatic AG
 *
 * Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
 * following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
 * disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
 * following disclaimer in the documentation and/or other materials provided with the distribution.
 *
 * 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
 * products derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
 * INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <gz/msgs/empty.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/scene.pb.h>
#include <gz/transport/Node.hh>

#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <urdf/model.h>

#include "std_msgs/msg/string.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace
{
constexpr unsigned int kGzTimeoutMs = 2000;
// A prop of one link may share its name with a link of the robot
constexpr int kFewestRobotLinks = 2;
constexpr char kWorldFrame[] = "world";
constexpr char kRobotFrame[] = "robot";

tf2::Transform toTransform(const gz::msgs::Pose & pose)
{
  const auto & q = pose.orientation();
  tf2::Quaternion rotation(q.x(), q.y(), q.z(), q.w());
  if (rotation.length2() == 0.0) {
    rotation = tf2::Quaternion::getIdentity();
  }
  const auto & p = pose.position();
  return tf2::Transform(rotation, tf2::Vector3(p.x(), p.y(), p.z()));
}

/** The file behind a "model://" URI, as Gazebo finds it. Anything else as it is. */
std::string resolveModelUri(const std::string & uri)
{
  const std::string scheme = "model://";
  const char * paths = std::getenv("GZ_SIM_RESOURCE_PATH");
  if (uri.rfind(scheme, 0) != 0 || paths == nullptr) {
    return uri;
  }
  std::istringstream directories(paths);
  std::string directory;
  while (std::getline(directories, directory, ':')) {
    const auto file = directory + "/" + uri.substr(scheme.size());
    if (!directory.empty() && std::filesystem::exists(file)) {
      return file;
    }
  }
  return uri;
}

/** "/ws/share/<package>/<path>" as "package://<package>/<path>", empty for a file outside any package. */
std::string packageUri(const std::string & uri)
{
  const auto file = resolveModelUri(uri);
  if (file.rfind("package://", 0) == 0) {
    return file;
  }
  const std::string share = "/share/";
  const auto at = file.rfind(share);
  return at == std::string::npos ? std::string{} : "package://" + file.substr(at + share.size());
}
}  // namespace

/** Publishes what a Gazebo world looks like, for viewers that are not Gazebo.
 *
 *  ~/scene (latched) holds one marker per visual. A model that moves has its markers in a frame
 *  named after it, any other in "world". ~/poses holds where the moving models and the robot are
 *  in "world". The robot itself, known by the links in its description, is left out of the scene,
 *  a viewer draws it from that description. A DELETE marker named "skipped" counts in its id the
 *  visuals that could not be sent. */
class WorldViewNode : public rclcpp::Node
{
public:
  WorldViewNode()
  : rclcpp::Node("world_view")
  {
    world_ = declare_parameter<std::string>("world", "empty");

    scene_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/scene",
      rclcpp::QoS(1).transient_local());
    pose_pub_ = create_publisher<tf2_msgs::msg::TFMessage>("~/poses", rclcpp::QoS(1));

    std::function<void(const gz::msgs::Pose_V &)> on_poses = [this](const gz::msgs::Pose_V & msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        poses_ = msg;
        received_ = true;
        fresh_ = true;
      };
    gz_.Subscribe("/world/" + world_ + "/dynamic_pose/info", on_poses);

    description_sub_ = create_subscription<std_msgs::msg::String>(
      "robot_description", rclcpp::QoS(1).transient_local(),
      [this](const std_msgs::msg::String & msg) {
        urdf::Model model;
        if (!model.initString(msg.data)) {
          return;
        }
        robot_links_.clear();
        for (const auto & link : model.links_) {
          robot_links_.insert(link.first);
        }
      });

    // Wall timers: a paused simulation is still worth looking at.
    scene_timer_ = create_wall_timer(std::chrono::seconds(2), [this]() {publishScene();});
    pose_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {publishPoses();});
  }

private:
  void publishScene()
  {
    gz::msgs::Empty request;
    gz::msgs::Scene scene;
    bool ok{false};
    if (!gz_.Request("/world/" + world_ + "/scene/info", request, kGzTimeoutMs, scene, ok) || !ok) {
      return;
    }

    std::set<unsigned int> posed;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      // Without a pose message yet, a moving model cannot be told from a fixed one.
      if (!received_) {
        return;
      }
      for (const auto & pose : poses_.pose()) {
        posed.insert(pose.id());
      }
    }

    std::string robot;
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker clear;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    markers.markers.push_back(clear);
    std::map<unsigned int, std::string> moving;
    skipped_ = 0;
    for (const auto & model : scene.model()) {
      if (isRobot(model)) {
        if (robot.empty()) {
          robot = model.name();
        }
        continue;
      }
      const bool moves = posed.count(model.id()) > 0;
      if (moves) {
        moving[model.id()] = model.name();
      }
      addModel(model, moves, markers);
    }
    visualization_msgs::msg::Marker skipped;
    skipped.ns = "skipped";
    skipped.id = skipped_;
    skipped.action = visualization_msgs::msg::Marker::DELETE;
    markers.markers.push_back(skipped);

    {
      std::lock_guard<std::mutex> lock(mutex_);
      moving_ = moving;
      robot_ = robot;
    }
    if (markers != scene_) {
      scene_ = markers;
      scene_pub_->publish(markers);
    }
  }

  bool isRobot(const gz::msgs::Model & model) const
  {
    if (model.link_size() < kFewestRobotLinks) {
      return false;
    }
    for (const auto & link : model.link()) {
      if (robot_links_.count(link.name()) == 0) {
        return false;
      }
    }
    return true;
  }

  void addModel(
    const gz::msgs::Model & model, bool moves,
    visualization_msgs::msg::MarkerArray & out)
  {
    int id = 0;
    addVisuals(
      model, model.name(), moves,
      moves ? tf2::Transform::getIdentity() : toTransform(model.pose()), id, out);
  }

  /** One marker per visual of `model` and of the models nested in it, `at` placing `model`. */
  void addVisuals(
    const gz::msgs::Model & model, const std::string & owner, bool moves,
    const tf2::Transform & at, int & id, visualization_msgs::msg::MarkerArray & out)
  {
    for (const auto & link : model.link()) {
      for (const auto & visual : link.visual()) {
        visualization_msgs::msg::Marker marker;
        if (!shape(visual.geometry(), marker)) {
          // A ground plane is left out on purpose
          if (visual.geometry().type() != gz::msgs::Geometry::PLANE) {
            ++skipped_;
          }
          continue;
        }
        marker.header.frame_id = moves ? owner : std::string(kWorldFrame);
        marker.ns = owner;
        marker.id = id++;
        const auto pose = at * toTransform(link.pose()) * toTransform(visual.pose());
        marker.pose.position.x = pose.getOrigin().x();
        marker.pose.position.y = pose.getOrigin().y();
        marker.pose.position.z = pose.getOrigin().z();
        marker.pose.orientation.x = pose.getRotation().x();
        marker.pose.orientation.y = pose.getRotation().y();
        marker.pose.orientation.z = pose.getRotation().z();
        marker.pose.orientation.w = pose.getRotation().w();
        const auto & color = visual.material().diffuse();
        const bool painted = visual.has_material() && visual.material().has_diffuse() &&
          !visual.material().has_pbr();
        if (marker.type != visualization_msgs::msg::Marker::MESH_RESOURCE) {
          marker.color.r = painted ? color.r() : 0.7;
          marker.color.g = painted ? color.g() : 0.7;
          marker.color.b = painted ? color.b() : 0.7;
          marker.color.a = painted ? color.a() : 1.0;
        } else if (painted) {
          // A material in the world file overrides the one in the mesh file
          marker.mesh_use_embedded_materials = false;
          marker.color.r = color.r();
          marker.color.g = color.g();
          marker.color.b = color.b();
          marker.color.a = color.a();
        }
        out.markers.push_back(marker);
      }
    }
    for (const auto & nested : model.model()) {
      addVisuals(nested, owner, moves, at * toTransform(nested.pose()), id, out);
    }
  }

  /** Fill in type and size. False for what a viewer is not sent: ground planes and unknown shapes. */
  bool shape(const gz::msgs::Geometry & geometry, visualization_msgs::msg::Marker & marker)
  {
    using Marker = visualization_msgs::msg::Marker;
    switch (geometry.type()) {
      case gz::msgs::Geometry::BOX:
        marker.type = Marker::CUBE;
        marker.scale.x = geometry.box().size().x();
        marker.scale.y = geometry.box().size().y();
        marker.scale.z = geometry.box().size().z();
        return true;
      case gz::msgs::Geometry::CYLINDER:
        marker.type = Marker::CYLINDER;
        marker.scale.x = marker.scale.y = 2.0 * geometry.cylinder().radius();
        marker.scale.z = geometry.cylinder().length();
        return true;
      case gz::msgs::Geometry::SPHERE:
        marker.type = Marker::SPHERE;
        marker.scale.x = marker.scale.y = marker.scale.z = 2.0 * geometry.sphere().radius();
        return true;
      case gz::msgs::Geometry::MESH: {
          marker.type = Marker::MESH_RESOURCE;
          marker.mesh_resource = packageUri(geometry.mesh().filename());
          if (marker.mesh_resource.empty()) {
            RCLCPP_WARN_ONCE(
            get_logger(), "Not shown, meshes outside a package: %s",
            geometry.mesh().filename().c_str());
            return false;
          }
          marker.mesh_use_embedded_materials = true;
          const auto & scale = geometry.mesh().scale();
          const bool unscaled = !geometry.mesh().has_scale();
          marker.scale.x = unscaled ? 1.0 : scale.x();
          marker.scale.y = unscaled ? 1.0 : scale.y();
          marker.scale.z = unscaled ? 1.0 : scale.z();
          return true;
        }
      default:
        return false;
    }
  }

  void publishPoses()
  {
    tf2_msgs::msg::TFMessage out;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!fresh_) {
        return;
      }
      fresh_ = false;
      const rclcpp::Time stamp(poses_.header().stamp().sec(), poses_.header().stamp().nsec());
      for (const auto & pose : poses_.pose()) {
        const auto model = moving_.find(pose.id());
        // Link poses share the message, told apart from the robot's model pose by name.
        const bool is_robot = !robot_.empty() && pose.name() == robot_;
        if (model == moving_.end() && !is_robot) {
          continue;
        }
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = stamp;
        transform.header.frame_id = kWorldFrame;
        transform.child_frame_id = is_robot ? std::string(kRobotFrame) : model->second;
        transform.transform.translation.x = pose.position().x();
        transform.transform.translation.y = pose.position().y();
        transform.transform.translation.z = pose.position().z();
        transform.transform.rotation.x = pose.orientation().x();
        transform.transform.rotation.y = pose.orientation().y();
        transform.transform.rotation.z = pose.orientation().z();
        transform.transform.rotation.w = pose.orientation().w();
        out.transforms.push_back(transform);
      }
    }
    if (!out.transforms.empty()) {
      pose_pub_->publish(out);
    }
  }

  std::string world_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr scene_pub_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr pose_pub_;
  rclcpp::TimerBase::SharedPtr scene_timer_;
  rclcpp::TimerBase::SharedPtr pose_timer_;
  visualization_msgs::msg::MarkerArray scene_;

  std::mutex mutex_;
  gz::msgs::Pose_V poses_;
  bool fresh_{false};
  bool received_{false};
  std::map<unsigned int, std::string> moving_;
  std::string robot_;
  std::set<std::string> robot_links_;
  int skipped_{0};
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;

  // Last, so it stops calling back before anything its callback uses is destroyed
  gz::transport::Node gz_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WorldViewNode>());
  rclcpp::shutdown();
  return 0;
}
