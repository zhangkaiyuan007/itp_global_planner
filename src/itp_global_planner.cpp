/**
 * @file global_planner.cpp
 * @author kyzhang (robert_kaiyuan@outlook.com)
 * @brief A ros2 interactive topological graph planner. It enables dynamic
construction, editing, and saving of waypoint graphs via RViz interactive
markers, and generates interpolated global paths using Dijkstra's algorithm.
 * @version 0.1
 * @date 2026-01-20
 * 
 * @copyright Copyright (c) 2026
 * 
 */
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <functional>
#include <geometry_msgs/msg/detail/point__struct.hpp>
#include <geometry_msgs/msg/detail/pose_stamped__struct.hpp>
#include <geometry_msgs/msg/detail/transform_stamped__struct.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <interactive_markers/interactive_marker_server.hpp>
#include <interactive_markers/menu_handler.hpp>
#include <memory>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <opencv2/core/mat.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/opencv.hpp>
#include <rclcpp/clock.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <string>
#include <tf2/exceptions.hpp>
#include <tf2/time.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <vector>
#include <visualization_msgs/msg/detail/interactive_marker__struct.hpp>
#include <visualization_msgs/msg/detail/interactive_marker_feedback__struct.hpp>
#include <visualization_msgs/msg/detail/marker_array__struct.hpp>
#include <visualization_msgs/msg/interactive_marker.hpp>
#include <visualization_msgs/msg/interactive_marker_feedback.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <yaml-cpp/node/parse.h>
#include <yaml-cpp/yaml.h>

using namespace std::chrono_literals;

struct GraphNode {
  int id;
  double x;
  double y;
};

struct GraphEdge {
  int source;
  int target;
};

struct NodeDist {
  int id;
  double dist;
  bool operator>(const NodeDist& other) const { return dist > other.dist; }
};

class GlobalPlanner : public rclcpp::Node {
public:
  GlobalPlanner() : Node("global_planner") {
    this->declare_parameter<std::string>("map_path", "RMUC2026.yaml");
    this->declare_parameter<std::string>("graph_file_path", "graph.yaml");
    this->declare_parameter<double>("interpolation_value", 0.6);

    map_path_ = this->get_parameter("map_path").as_string();
    graph_file_path_ = this->get_parameter("graph_file_path").as_string();
    interpolation_value_ =
        this->get_parameter("interpolation_value").as_double();

    node_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
        "clicked_point", 10,
        std::bind(&GlobalPlanner::nodeCallback, this, std::placeholders::_1));
    goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "goal_pose", 10,
        std::bind(&GlobalPlanner::pointCallback, this, std::placeholders::_1));

    map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("map", 10);
    edge_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
        "visualization_marker_array", 10);
    path_pub_ = this->create_publisher<nav_msgs::msg::Path>("path", 10);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    server_ = std::make_unique<interactive_markers::InteractiveMarkerServer>(
        "graph_nodes", this);
    initMenu();

    process_map();
    loadGraph();

    timer_ = this->create_wall_timer(
        1000ms, std::bind(&GlobalPlanner::timer_callback, this));

    server_->applyChanges();
  }

private:
  void initMenu() {
    /**
     * @brief Initialize menu bar in rviz.
     * @details It provides three functions: delete point, set path start point,
and set path end point.
     * @note Right-click the gray circle to select.
     */
    menu_handler_.insert("Delete Node",
                         std::bind(&GlobalPlanner::processMenuFeedback, this,
                                   std::placeholders::_1));
    menu_handler_.insert("Connection Start",
                         std::bind(&GlobalPlanner::processMenuFeedback, this,
                                   std::placeholders::_1));
    menu_handler_.insert("Connect to Start",
                         std::bind(&GlobalPlanner::processMenuFeedback, this,
                                   std::placeholders::_1));
  }

  void createNodeMarker(int id, double x, double y) {
    /**
     * @brief Create an interactive sphere marker
     * @param id Node id start from 0
     * @param x X coordinate of point
     * @param y Y coordinate of point
     * @details a two dof interactive marker
     */
    visualization_msgs::msg::InteractiveMarker int_marker;
    int_marker.header.frame_id = "map";
    int_marker.header.stamp = this->now();
    int_marker.name = std::to_string(id);
    int_marker.description = "Node " + std::to_string(id);
    int_marker.scale = 0.5;

    int_marker.pose.position.x = x;
    int_marker.pose.position.y = y;
    int_marker.pose.position.z = 0.0;

    // Sphere
    visualization_msgs::msg::Marker sphere_marker;
    sphere_marker.type = visualization_msgs::msg::Marker::SPHERE;
    sphere_marker.scale.x = 0.2;
    sphere_marker.scale.y = 0.2;
    sphere_marker.scale.z = 0.2;
    sphere_marker.color.r = 0.0;
    sphere_marker.color.g = 1.0;
    sphere_marker.color.b = 0.0;
    sphere_marker.color.a = 1.0;

    visualization_msgs::msg::InteractiveMarkerControl sphere_control;
    sphere_control.always_visible = true;
    sphere_control.markers.push_back(sphere_marker);
    sphere_control.interaction_mode = visualization_msgs::msg::
        InteractiveMarkerControl::MENU; // enable right-click menu
    int_marker.controls.push_back(sphere_control);

    // 2 dof movement control
    visualization_msgs::msg::InteractiveMarkerControl move_control;
    move_control.orientation.w = 1;
    move_control.orientation.x = 0;
    move_control.orientation.y = 1; // rotate 90 degree
    move_control.orientation.z = 0;
    move_control.name = "move_xy";
    move_control.interaction_mode =
        visualization_msgs::msg::InteractiveMarkerControl::MOVE_PLANE;
    int_marker.controls.push_back(move_control);

    server_->insert(int_marker);
    server_->setCallback(int_marker.name,
                         std::bind(&GlobalPlanner::processFeedback, this,
                                   std::placeholders::_1));

    menu_handler_.apply(*server_, int_marker.name);

    server_->applyChanges();
  }

  void processFeedback(
      const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr&
          feedback) {
    /**
     * @brief Feedback for mouse activity in rviz
     *
     */
    std::string node_id_str = feedback->marker_name;
    int node_id = std::stoi(node_id_str);

    switch (feedback->event_type) {
    case visualization_msgs::msg::InteractiveMarkerFeedback::POSE_UPDATE: {
      // feedback when dragging a node in rviz
      RCLCPP_INFO_ONCE(this->get_logger(), "Moving node %d...", node_id);
      if (nodes_.count(node_id)) {
        nodes_[node_id].x = feedback->pose.position.x;
        nodes_[node_id].y = feedback->pose.position.y;
        // update the edges
        publishEdges();
      }
      break;
    }
    case visualization_msgs::msg::InteractiveMarkerFeedback::MOUSE_UP: {
      // feedback when all nodes remain stationary
      RCLCPP_INFO(this->get_logger(), "Node %d position updated.", node_id);
      saveGraph();
      break;
    }
    }
  }

  void saveGraph() {
    /**
     * @brief Update the node value in yaml file
     *
     */
    YAML::Emitter out;
    out << YAML::BeginMap;

    // Save nodes
    out << YAML::Key << "nodes";
    out << YAML::Value << YAML::BeginSeq;

    // map id, x, y to yaml
    for (const auto& pair : nodes_) {
      const auto& node = pair.second;
      out << YAML::BeginMap;
      out << YAML::Key << "id" << YAML::Value << node.id;
      out << YAML::Key << "x" << YAML::Value << node.x;
      out << YAML::Key << "y" << YAML::Value << node.y;
      out << YAML::EndMap;
    }

    out << YAML::EndSeq;

    // Save edges
    out << YAML::Key << "edges";
    out << YAML::Value << YAML::BeginSeq;

    for (const auto& edge : edges_) {
      out << YAML::BeginMap;
      out << YAML::Key << "source" << YAML::Value << edge.source;
      out << YAML::Key << "target" << YAML::Value << edge.target;
      out << YAML::EndMap;
    }

    out << YAML::EndSeq;

    out << YAML::EndMap;

    // write in
    std::ofstream fout(graph_file_path_);
    if (fout.is_open()) {
      fout << out.c_str();
      fout.close();
      RCLCPP_INFO(this->get_logger(), "Graph saved to %s",
                  graph_file_path_.c_str());
    } else {
      RCLCPP_ERROR(this->get_logger(), "Failed to open file for writing: %s",
                   graph_file_path_.c_str());
    }
  }

  void processMenuFeedback(
      const visualization_msgs::msg::InteractiveMarkerFeedback::ConstSharedPtr&
          feedback) {
    /**
     * @brief Feedback for menu functions
     *
     */
    int node_id = std::stoi(feedback->marker_name);

    if (feedback->menu_entry_id == 1) { // Delete Node
      RCLCPP_INFO(this->get_logger(), "Deleting Node %d", node_id);
      server_->erase(feedback->marker_name);
      server_->applyChanges();

      // delete the node from nodes_
      nodes_.erase(node_id);

      // remove related edges
      auto new_end = std::remove_if(
          edges_.begin(), edges_.end(), [node_id](const GraphEdge& edge) {
            return edge.source == node_id || edge.target == node_id;
          });
      edges_.erase(new_end, edges_.end());

      publishEdges();

    } else if (feedback->menu_entry_id == 2) { // Connection Start
      connection_start_id_ = node_id;
      RCLCPP_INFO(
          this->get_logger(),
          "Selected Node %d as start. Right click another node to connect.",
          node_id);

    } else if (feedback->menu_entry_id == 3) { // Connect to Start
      if (connection_start_id_ == -1) {
        RCLCPP_WARN(this->get_logger(), "No start node selected!");
        return;
      }
      if (connection_start_id_ == node_id) {
        RCLCPP_WARN(this->get_logger(), "Cannot connect node to itself!");
        return;
      }

      // add new edge
      GraphEdge new_edge;
      new_edge.source = connection_start_id_;
      new_edge.target = node_id;
      edges_.push_back(new_edge);

      RCLCPP_INFO(this->get_logger(), "Connected Node %d -> Node %d",
                  connection_start_id_, node_id);
      connection_start_id_ = -1; // reset the start id
      publishEdges();            // update
    }
  }

  void publishEdges() {
    /**
     * @brief display the edge in rviz
     *
     */
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker edge_marker;

    edge_marker.header.frame_id = "map";
    edge_marker.header.stamp = this->now();
    edge_marker.ns = "edges";
    edge_marker.id = 0;
    edge_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    edge_marker.action = visualization_msgs::msg::Marker::ADD;
    edge_marker.scale.x = 0.05; // line width
    edge_marker.color.r = 1.0;
    edge_marker.color.g = 1.0;
    edge_marker.color.b = 1.0;
    edge_marker.color.a = 1.0;

    for (const auto& edge : edges_) {
      if (nodes_.find(edge.source) != nodes_.end() &&
          nodes_.find(edge.target) !=
              nodes_.end()) { // find both source node and target node

        geometry_msgs::msg::Point p1, p2;
        p1.x = nodes_[edge.source].x;
        p1.y = nodes_[edge.source].y;
        p2.x = nodes_[edge.target].x;
        p2.y = nodes_[edge.target].y;

        edge_marker.points.push_back(p1);
        edge_marker.points.push_back(p2);
      }
    }
    markers.markers.push_back(edge_marker);
    edge_pub_->publish(markers);
  }

  void process_map() {
    /**
     * @brief process the map
     * @details Including rotate the map and constructing the grid map
     */
    YAML::Node config = YAML::LoadFile(map_path_);

    cv::Mat map_image =
        cv::imread(config["image"].as<std::string>(), cv::IMREAD_GRAYSCALE);

    cv::flip(map_image, map_image, 0);

    map_ = std::make_shared<nav_msgs::msg::OccupancyGrid>();
    map_->header.frame_id = "map";
    map_->info.resolution = config["resolution"].as<double>();
    map_->info.height = map_image.rows;
    map_->info.width = map_image.cols;

    std::vector<double> origin = config["origin"].as<std::vector<double>>();
    map_->info.origin.position.x = origin[0];
    map_->info.origin.position.y = origin[1];
    map_->info.origin.position.z = 0.0;
    map_->info.origin.orientation.w = 1.0;

    map_->data.resize(map_image.total());
    const uint8_t* image_raw = map_image.ptr<uint8_t>();

    for (size_t i = 0; i < map_image.total(); ++i) {
      uint8_t val = image_raw[i];
      int8_t grid_val = -1;

      if (val == 255) {
        grid_val = 0; // white mean free space
      } else if (val == 0) {
        grid_val = 100; // black means obstacle
      }
      map_->data[i] = grid_val;
    }
  }

  void loadGraph() {
    /**
     * @brief load the graph from yaml file
     *
     */
    RCLCPP_INFO(this->get_logger(), "Loading graph from: %s",
                graph_file_path_.c_str());

    std::ifstream fin(graph_file_path_);
    if (!fin.good()) {
      RCLCPP_WARN(this->get_logger(),
                  "Graph file not found or empty, starting with empty graph.");
      return;
    }

    try {
      YAML::Node config = YAML::Load(fin);
      // read the node
      if (config["nodes"]) {
        for (const auto& node_yaml : config["nodes"]) {
          GraphNode node;
          node.id = node_yaml["id"].as<int>();
          node.x = node_yaml["x"].as<double>();
          node.y = node_yaml["y"].as<double>();

          // save to nodes_
          nodes_[node.id] = node;

          createNodeMarker(node.id, node.x, node.y);
        }
      }

      // read the edges
      if (config["edges"]) {
        for (const auto& edge_yaml : config["edges"]) {
          GraphEdge edge;
          edge.source = edge_yaml["source"].as<int>();
          edge.target = edge_yaml["target"].as<int>();

          edges_.push_back(edge);

        }
      }

      RCLCPP_INFO(this->get_logger(), "Graph loaded: %lu nodes, %lu edges.",
                  nodes_.size(), edges_.size());
    } catch (const std::exception& e) {
      RCLCPP_ERROR(this->get_logger(), "Failed to parse graph YAML: %s",
                   e.what());
    }
  }

  void timer_callback() {
    if (map_) {
      map_->header.stamp = this->now();
      map_pub_->publish(*map_);
      publishEdges();
    }
  }

  void nodeCallback(const geometry_msgs::msg::PointStamped::SharedPtr msg) {
    /**
     * @brief create a new node
     *
     */
    int new_id = getNextId(); // move to the next id
    GraphNode node;

    node.id = new_id;
    node.x = msg->point.x;
    node.y = msg->point.y;
    nodes_[new_id] = node;

    createNodeMarker(new_id, node.x, node.y);
    RCLCPP_INFO(this->get_logger(), "Added Node %d at (%.2f, %.2f)", new_id,
                node.x, node.y);
  }

  void pointCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    /**
     * @brief recieve the goal_pose, find the closest node
     * 
     */
    // search for transform from map to base_link
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform =
          tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
    } catch (tf2::TransformException& ex) {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                            "TF Error: %s", ex.what());
      return;
    }

    double robot_x = transform.transform.translation.x;
    double robot_y = transform.transform.translation.y;
    double goal_x = msg->pose.position.x;
    double goal_y = msg->pose.position.y;

    // avoid the same goal
    if (std::hypot(last_goal_pos_.x - goal_x, last_goal_pos_.y - goal_y) <
        0.01) {
      return;
    }
    last_goal_pos_ = msg->pose.position;

    int start_node_id = findClosestNode(robot_x, robot_y);
    int goal_node_id = findClosestNode(goal_x, goal_y);
    if (start_node_id == -1 || goal_node_id == -1) {
      RCLCPP_WARN(this->get_logger(), "Can't find closest node in graph.");
      return;
    }

    std::vector<int> path_nodes = getShortestPath(start_node_id, goal_node_id);
    if (path_nodes.empty()) {
      RCLCPP_WARN(this->get_logger(), "No path between two node.");
      return;
    }

    // create a path
    nav_msgs::msg::Path path_msg;
    path_msg.header.stamp = this->now();
    path_msg.header.frame_id = "map";

    // from base_link to first node in path
    {
      double x0 = robot_x;
      double y0 = robot_y;
      double x1 = nodes_[path_nodes[0]].x;
      double y1 = nodes_[path_nodes[0]].y;

      double dist = std::hypot(x1 - x0, y1 - y0);
      int num_interp = static_cast<int>(dist / interpolation_value_);

      for (int j = 0; j < num_interp; ++j) {
        double t = (double)(j + 1) / (num_interp + 1);
        geometry_msgs::msg::PoseStamped p;
        p.header = path_msg.header;
        p.pose.position.x = (1 - t) * x0 + t * x1;
        p.pose.position.y = (1 - t) * y0 + t * y1;
        p.pose.orientation.w = 1.0;
        path_msg.poses.push_back(p);
      }

      // add the first node itself
      geometry_msgs::msg::PoseStamped p_node;
      p_node.header = path_msg.header;
      p_node.pose.position.x = x1;
      p_node.pose.position.y = y1;
      p_node.pose.orientation.w = 1.0;
      path_msg.poses.push_back(p_node);
    }

    // for node between start and goal
    for (size_t i = 0; i < path_nodes.size() - 1; ++i) {
      double x0 = nodes_[path_nodes[i]].x;
      double y0 = nodes_[path_nodes[i]].y;
      double x1 = nodes_[path_nodes[i + 1]].x;
      double y1 = nodes_[path_nodes[i + 1]].y;

      double dist = std::hypot(x1 - x0, y1 - y0);
      int num_interp = static_cast<int>(dist / interpolation_value_);

      for (int j = 0; j < num_interp; ++j) {
        double t = (double)(j + 1) / (num_interp + 1);
        geometry_msgs::msg::PoseStamped p;
        p.header = path_msg.header;
        p.pose.position.x = (1 - t) * x0 + t * x1;
        p.pose.position.y = (1 - t) * y0 + t * y1;
        p.pose.orientation.w = 1.0;
        path_msg.poses.push_back(p);
      }

      // add the next node itself
      geometry_msgs::msg::PoseStamped p_node;
      p_node.header = path_msg.header;
      p_node.pose.position.x = x1;
      p_node.pose.position.y = y1;
      p_node.pose.orientation.w = 1.0;
      path_msg.poses.push_back(p_node);
    }

    // publish the path
    path_pub_->publish(path_msg);
    RCLCPP_INFO(this->get_logger(),
                "Published path with %lu waypoints (from graph size: %lu)",
                path_msg.poses.size(), path_nodes.size());
  }

  std::vector<int> getShortestPath(int start_id, int goal_id) {
    /**
     * @brief dijkstra algo to find the shoetest path
     * 
     */
    std::map<int, double> dist;
    std::map<int, int> prev;
    for (const auto& pair : nodes_) {
      dist[pair.first] = std::numeric_limits<double>::max();
    }

    dist[start_id] = 0.0;
    std::priority_queue<NodeDist, std::vector<NodeDist>, std::greater<NodeDist>>
        pq;
    pq.push({start_id, 0.0});

    // save every edge and its neighbors into a map like {1, [2, 3]}
    std::map<int, std::vector<int>> adj;
    for (const auto& edge : edges_) {
      adj[edge.source].push_back(edge.target);
    }

    while (!pq.empty()) {
      int u = pq.top().id;
      double d = pq.top().dist;
      pq.pop();

      if (d > dist[u])
        continue; // old path which can be skip
      if (u == goal_id)
        break; // find the goal

      if (adj.find(u) != adj.end()) {
        for (int v : adj[u]) {
          // calc Euclid distance as weight
          double weight =
              std::hypot(nodes_[v].x - nodes_[u].x, nodes_[v].y - nodes_[u].y);
          if (dist[u] + weight < dist[v]) {
            dist[v] = dist[u] + weight;
            prev[v] = u;
            pq.push({v, dist[v]});
          }
        }
      }
    }

    // rebuild the path
    std::vector<int> path;
    if (dist[goal_id] == std::numeric_limits<double>::max()) {
      return path; // init the dist between unvisited node with start node
    }

    for (int at = goal_id; at != start_id; at = prev[at]) {
      path.push_back(at);
      if (prev.find(at) == prev.end())
        return {};
    }
    path.push_back(start_id);
    std::reverse(path.begin(), path.end());
    return path;
  }

  int findClosestNode(double x, double y) {
    /**
     * @brief find the closest node for the goal_pose
     * 
     */
    int closest_id = -1;
    double min_dist = std::numeric_limits<double>::max();

    for (const auto& pair : nodes_) {
      double dx = pair.second.x - x;
      double dy = pair.second.y - y;
      double dist = std::sqrt(dx * dx + dy * dy);

      if (dist < min_dist) { // find closer node
        min_dist = dist;
        closest_id = pair.first;
      }
    }
    return closest_id;
  }

  int getNextId() {
    if (nodes_.empty()) // there is no node
      return 0; // first node
    return nodes_.rbegin()->first + 1;
  }

  geometry_msgs::msg::Point last_goal_pos_;
  std::unique_ptr<interactive_markers::InteractiveMarkerServer> server_;
  interactive_markers::MenuHandler menu_handler_;
  int connection_start_id_ = -1;

  std::string map_path_;
  std::string graph_file_path_;
  double interpolation_value_;
  std::map<int, GraphNode> nodes_;
  std::vector<GraphEdge> edges_;

  nav_msgs::msg::OccupancyGrid::SharedPtr map_;

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr edge_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr node_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<GlobalPlanner>();
  RCLCPP_INFO(node->get_logger(), "Global Planner node started.");
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}