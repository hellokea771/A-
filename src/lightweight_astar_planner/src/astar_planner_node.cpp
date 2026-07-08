#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <limits>
#include <memory>
#include <queue>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace lightweight_astar_planner
{

struct MapConfig
{
  std::string image = "map.pgm";
  double resolution = 0.05;
  double origin_x = 0.0;
  double origin_y = 0.0;
  double origin_yaw = 0.0;
  int negate = 0;
  double occupied_thresh = 0.65;
  double free_thresh = 0.25;
};

struct Cell
{
  int x = 0;
  int y = 0;

  bool operator==(const Cell & other) const
  {
    return x == other.x && y == other.y;
  }
};

struct CellHash
{
  std::size_t operator()(const Cell & cell) const
  {
    const auto a = static_cast<std::uint64_t>(static_cast<std::uint32_t>(cell.x));
    const auto b = static_cast<std::uint64_t>(static_cast<std::uint32_t>(cell.y));
    return static_cast<std::size_t>((a << 32U) ^ b);
  }
};

struct QueueNode
{
  Cell cell;
  double f = 0.0;

  bool operator<(const QueueNode & other) const
  {
    return f > other.f;
  }
};

std::string trim(const std::string & input)
{
  const auto begin = input.find_first_not_of(" \t\r\n");
  if (begin == std::string::npos) {
    return "";
  }
  const auto end = input.find_last_not_of(" \t\r\n");
  return input.substr(begin, end - begin + 1);
}

std::string strip_quotes(const std::string & input)
{
  auto value = trim(input);
  if (value.size() >= 2 &&
    ((value.front() == '"' && value.back() == '"') || (value.front() == '\'' && value.back() == '\'')))
  {
    return value.substr(1, value.size() - 2);
  }
  return value;
}

std::string dirname(const std::string & path)
{
  const auto pos = path.find_last_of('/');
  if (pos == std::string::npos) {
    return ".";
  }
  return path.substr(0, pos);
}

std::vector<double> parse_list3(const std::string & input)
{
  auto value = trim(input);
  value.erase(std::remove(value.begin(), value.end(), '['), value.end());
  value.erase(std::remove(value.begin(), value.end(), ']'), value.end());
  std::replace(value.begin(), value.end(), ',', ' ');

  std::stringstream ss(value);
  std::vector<double> result;
  double item = 0.0;
  while (ss >> item) {
    result.push_back(item);
  }
  return result;
}

MapConfig load_map_yaml(const std::string & path)
{
  std::ifstream file(path);
  if (!file.is_open()) {
    throw std::runtime_error("Failed to open map yaml: " + path);
  }

  MapConfig config;
  std::string line;
  while (std::getline(file, line)) {
    const auto comment_pos = line.find('#');
    if (comment_pos != std::string::npos) {
      line = line.substr(0, comment_pos);
    }
    line = trim(line);
    if (line.empty()) {
      continue;
    }

    const auto colon_pos = line.find(':');
    if (colon_pos == std::string::npos) {
      continue;
    }
    const auto key = trim(line.substr(0, colon_pos));
    const auto value = trim(line.substr(colon_pos + 1));

    if (key == "image") {
      config.image = strip_quotes(value);
    } else if (key == "resolution") {
      config.resolution = std::stod(value);
    } else if (key == "origin") {
      const auto origin = parse_list3(value);
      if (origin.size() >= 2) {
        config.origin_x = origin[0];
        config.origin_y = origin[1];
        config.origin_yaw = origin.size() >= 3 ? origin[2] : 0.0;
      }
    } else if (key == "negate") {
      config.negate = std::stoi(value);
    } else if (key == "occupied_thresh") {
      config.occupied_thresh = std::stod(value);
    } else if (key == "free_thresh") {
      config.free_thresh = std::stod(value);
    }
  }

  if (!config.image.empty() && config.image.front() != '/') {
    config.image = dirname(path) + "/" + config.image;
  }
  return config;
}

std::string read_token(std::istream & input)
{
  std::string token;
  while (input >> token) {
    if (!token.empty() && token[0] == '#') {
      std::string ignored;
      std::getline(input, ignored);
      continue;
    }
    return token;
  }
  throw std::runtime_error("Unexpected end of PGM header");
}

void read_pgm(
  const std::string & path,
  int & width,
  int & height,
  std::vector<int> & pixels_top_left)
{
  std::ifstream file(path, std::ios::binary);
  if (!file.is_open()) {
    throw std::runtime_error("Failed to open pgm: " + path);
  }

  const auto magic = read_token(file);
  width = std::stoi(read_token(file));
  height = std::stoi(read_token(file));
  const auto max_value = std::stoi(read_token(file));
  if (width <= 0 || height <= 0 || max_value <= 0) {
    throw std::runtime_error("Invalid PGM size or max value");
  }

  pixels_top_left.assign(static_cast<std::size_t>(width * height), 0);

  if (magic == "P5") {
    file.get();
    std::vector<unsigned char> raw(static_cast<std::size_t>(width * height));
    file.read(reinterpret_cast<char *>(raw.data()), static_cast<std::streamsize>(raw.size()));
    if (file.gcount() != static_cast<std::streamsize>(raw.size())) {
      throw std::runtime_error("PGM pixel count does not match width * height");
    }
    for (std::size_t i = 0; i < raw.size(); ++i) {
      pixels_top_left[i] = static_cast<int>(std::round(raw[i] * 255.0 / max_value));
    }
  } else if (magic == "P2") {
    for (int i = 0; i < width * height; ++i) {
      const auto value = std::stoi(read_token(file));
      pixels_top_left[static_cast<std::size_t>(i)] =
        static_cast<int>(std::round(value * 255.0 / max_value));
    }
  } else {
    throw std::runtime_error("Unsupported PGM format: " + magic);
  }
}

class AStarPlannerNode : public rclcpp::Node
{
public:
  AStarPlannerNode()
  : Node("lightweight_astar_planner")
  {
    const auto default_map_yaml = std::string("/home/li/A*/map.yaml");
    map_yaml_ = declare_parameter<std::string>("map_yaml", default_map_yaml);
    inflation_radius_ = declare_parameter<double>("inflation_radius", 0.30);
    robot_radius_ = declare_parameter<double>("robot_radius", 0.20);
    allow_unknown_ = declare_parameter<bool>("allow_unknown", false);
    allow_diagonal_ = declare_parameter<bool>("allow_diagonal", true);
    cost_weight_ = declare_parameter<double>("cost_weight", 2.0);
    publish_period_ = declare_parameter<double>("publish_period", 1.0);

    load_map_and_costmap();

    auto transient_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/map", transient_qos);
    costmap_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/costmap", transient_qos);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/plan", transient_qos);
    marker_pub_ = create_publisher<visualization_msgs::msg::Marker>("/astar_start_goal", transient_qos);

    initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10,
      std::bind(&AStarPlannerNode::on_initial_pose, this, std::placeholders::_1));
    goal_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/goal_pose", 10,
      std::bind(&AStarPlannerNode::on_goal_pose, this, std::placeholders::_1));
    simple_goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/move_base_simple/goal", 10,
      std::bind(&AStarPlannerNode::on_goal_pose, this, std::placeholders::_1));

    timer_ = create_wall_timer(
      std::chrono::duration<double>(std::max(0.2, publish_period_)),
      std::bind(&AStarPlannerNode::publish_maps, this));
    publish_maps();

    RCLCPP_INFO(get_logger(), "Lightweight C++ A* planner is ready.");
    RCLCPP_INFO(get_logger(), "RViz: Fixed Frame = map, use 2D Pose Estimate and 2D Goal Pose.");
    RCLCPP_INFO(get_logger(), "Topics: /map, /costmap, /initialpose, /goal_pose, /plan.");
  }

private:
  int index(int x, int y) const
  {
    return y * width_ + x;
  }

  bool in_bounds(int x, int y) const
  {
    return x >= 0 && y >= 0 && x < width_ && y < height_;
  }

  bool is_traversable(int x, int y) const
  {
    return in_bounds(x, y) && costmap_[static_cast<std::size_t>(index(x, y))] < 100;
  }

  void load_map_and_costmap()
  {
    const auto config = load_map_yaml(map_yaml_);
    resolution_ = config.resolution;
    origin_x_ = config.origin_x;
    origin_y_ = config.origin_y;
    origin_yaw_ = config.origin_yaw;

    std::vector<int> pixels_top_left;
    read_pgm(config.image, width_, height_, pixels_top_left);

    occupancy_.assign(static_cast<std::size_t>(width_ * height_), -1);
    for (int y = 0; y < height_; ++y) {
      for (int x = 0; x < width_; ++x) {
        const auto top_left_index = (height_ - 1 - y) * width_ + x;
        const auto pixel = pixels_top_left[static_cast<std::size_t>(top_left_index)];
        const auto occ_prob = config.negate ? pixel / 255.0 : (255 - pixel) / 255.0;

        int value = -1;
        if (occ_prob > config.occupied_thresh) {
          value = 100;
        } else if (occ_prob < config.free_thresh) {
          value = 0;
        }
        occupancy_[static_cast<std::size_t>(index(x, y))] = value;
      }
    }

    build_costmap();
    RCLCPP_INFO(
      get_logger(), "Loaded map: %s, size=%dx%d, resolution=%.3f, origin=(%.3f, %.3f)",
      config.image.c_str(), width_, height_, resolution_, origin_x_, origin_y_);
  }

  void build_costmap()
  {
    costmap_.assign(occupancy_.size(), 0);
    std::vector<Cell> obstacles;

    for (int y = 0; y < height_; ++y) {
      for (int x = 0; x < width_; ++x) {
        const auto idx = static_cast<std::size_t>(index(x, y));
        if (occupancy_[idx] == 100) {
          costmap_[idx] = 100;
          obstacles.push_back({x, y});
        } else if (occupancy_[idx] == -1) {
          costmap_[idx] = allow_unknown_ ? 50 : 100;
        }
      }
    }

    const auto inflation = std::max(inflation_radius_, robot_radius_);
    const auto inflation_cells = static_cast<int>(std::ceil(inflation / resolution_));
    if (inflation_cells <= 0) {
      return;
    }

    for (const auto & obstacle : obstacles) {
      for (int dy = -inflation_cells; dy <= inflation_cells; ++dy) {
        for (int dx = -inflation_cells; dx <= inflation_cells; ++dx) {
          const auto nx = obstacle.x + dx;
          const auto ny = obstacle.y + dy;
          if (!in_bounds(nx, ny)) {
            continue;
          }
          const auto distance = std::hypot(dx, dy) * resolution_;
          if (distance > inflation) {
            continue;
          }

          const auto idx = static_cast<std::size_t>(index(nx, ny));
          if (costmap_[idx] == 100) {
            continue;
          }
          const auto inflated_cost =
            std::max(1, static_cast<int>(std::round(99.0 * (1.0 - distance / inflation))));
          costmap_[idx] = std::max(costmap_[idx], inflated_cost);
        }
      }
    }
  }

  void on_initial_pose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    Cell cell;
    if (!world_to_grid(msg->pose.pose.position.x, msg->pose.pose.position.y, cell)) {
      RCLCPP_WARN(get_logger(), "Initial pose is outside the map.");
      return;
    }

    start_ = cell;
    has_start_ = true;
    RCLCPP_INFO(
      get_logger(), "Set start: grid=(%d, %d), world=(%.2f, %.2f)",
      cell.x, cell.y, msg->pose.pose.position.x, msg->pose.pose.position.y);
    publish_start_goal_markers();
    try_plan();
  }

  void on_goal_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    Cell cell;
    if (!world_to_grid(msg->pose.position.x, msg->pose.position.y, cell)) {
      RCLCPP_WARN(get_logger(), "Goal pose is outside the map.");
      return;
    }

    goal_ = cell;
    has_goal_ = true;
    RCLCPP_INFO(
      get_logger(), "Set goal: grid=(%d, %d), world=(%.2f, %.2f)",
      cell.x, cell.y, msg->pose.position.x, msg->pose.position.y);
    publish_start_goal_markers();
    try_plan();
  }

  void try_plan()
  {
    if (!has_start_ || !has_goal_) {
      return;
    }
    if (!is_traversable(start_.x, start_.y)) {
      RCLCPP_WARN(get_logger(), "Start is not traversable. Choose a free cell.");
      publish_empty_path();
      return;
    }
    if (!is_traversable(goal_.x, goal_.y)) {
      RCLCPP_WARN(get_logger(), "Goal is not traversable. Choose a free cell.");
      publish_empty_path();
      return;
    }

    const auto path = astar(start_, goal_);
    if (path.empty()) {
      RCLCPP_WARN(get_logger(), "A* failed: no path found.");
      publish_empty_path();
      return;
    }

    RCLCPP_INFO(get_logger(), "A* success: %zu points.", path.size());
    publish_path(path);
  }

  std::vector<Cell> astar(const Cell & start, const Cell & goal)
  {
    std::priority_queue<QueueNode> open;
    std::unordered_map<Cell, Cell, CellHash> came_from;
    std::unordered_map<Cell, double, CellHash> g_score;
    std::unordered_map<Cell, bool, CellHash> closed;

    open.push({start, 0.0});
    g_score[start] = 0.0;

    while (!open.empty()) {
      const auto current = open.top().cell;
      open.pop();

      if (closed[current]) {
        continue;
      }
      if (current == goal) {
        return reconstruct_path(came_from, current);
      }
      closed[current] = true;

      for (const auto & item : neighbors(current)) {
        const auto neighbor = item.first;
        const auto step_cost = item.second;
        if (closed[neighbor]) {
          continue;
        }

        const auto cell_cost = costmap_[static_cast<std::size_t>(index(neighbor.x, neighbor.y))];
        const auto extra_cost = cost_weight_ * (static_cast<double>(cell_cost) / 100.0);
        const auto tentative_g = g_score[current] + step_cost + extra_cost;

        const auto old = g_score.find(neighbor);
        if (old != g_score.end() && tentative_g >= old->second) {
          continue;
        }

        came_from[neighbor] = current;
        g_score[neighbor] = tentative_g;
        const auto f = tentative_g + heuristic(neighbor, goal);
        open.push({neighbor, f});
      }
    }

    return {};
  }

  std::vector<std::pair<Cell, double>> neighbors(const Cell & cell) const
  {
    const std::vector<std::pair<Cell, double>> directions = allow_diagonal_ ?
      std::vector<std::pair<Cell, double>>{
        {{-1, 0}, 1.0}, {{1, 0}, 1.0}, {{0, -1}, 1.0}, {{0, 1}, 1.0},
        {{-1, -1}, std::sqrt(2.0)}, {{-1, 1}, std::sqrt(2.0)},
        {{1, -1}, std::sqrt(2.0)}, {{1, 1}, std::sqrt(2.0)}} :
      std::vector<std::pair<Cell, double>>{
        {{-1, 0}, 1.0}, {{1, 0}, 1.0}, {{0, -1}, 1.0}, {{0, 1}, 1.0}};

    std::vector<std::pair<Cell, double>> result;
    for (const auto & direction : directions) {
      const Cell next{cell.x + direction.first.x, cell.y + direction.first.y};
      if (is_traversable(next.x, next.y)) {
        result.push_back({next, direction.second});
      }
    }
    return result;
  }

  std::vector<Cell> reconstruct_path(
    const std::unordered_map<Cell, Cell, CellHash> & came_from,
    Cell current) const
  {
    std::vector<Cell> path{current};
    auto it = came_from.find(current);
    while (it != came_from.end()) {
      current = it->second;
      path.push_back(current);
      it = came_from.find(current);
    }
    std::reverse(path.begin(), path.end());
    return path;
  }

  double heuristic(const Cell & a, const Cell & b) const
  {
    return std::hypot(a.x - b.x, a.y - b.y);
  }

  bool world_to_grid(double wx, double wy, Cell & cell)
  {
    if (std::abs(origin_yaw_) > 1e-6) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "This teaching demo assumes map origin yaw is 0. Current yaw: %.3f", origin_yaw_);
    }

    cell.x = static_cast<int>(std::floor((wx - origin_x_) / resolution_));
    cell.y = static_cast<int>(std::floor((wy - origin_y_) / resolution_));
    return in_bounds(cell.x, cell.y);
  }

  std::pair<double, double> grid_to_world(const Cell & cell) const
  {
    return {
      origin_x_ + (cell.x + 0.5) * resolution_,
      origin_y_ + (cell.y + 0.5) * resolution_};
  }

  nav_msgs::msg::OccupancyGrid make_grid_msg(const std::vector<int> & data)
  {
    nav_msgs::msg::OccupancyGrid msg;
    msg.header.stamp = now();
    msg.header.frame_id = "map";
    msg.info.resolution = resolution_;
    msg.info.width = static_cast<std::uint32_t>(width_);
    msg.info.height = static_cast<std::uint32_t>(height_);
    msg.info.origin.position.x = origin_x_;
    msg.info.origin.position.y = origin_y_;
    msg.info.origin.position.z = 0.0;
    msg.info.origin.orientation.w = 1.0;
    msg.data.resize(data.size());
    for (std::size_t i = 0; i < data.size(); ++i) {
      msg.data[i] = static_cast<signed char>(data[i]);
    }
    return msg;
  }

  void publish_maps()
  {
    map_pub_->publish(make_grid_msg(occupancy_));
    costmap_pub_->publish(make_grid_msg(costmap_));
  }

  void publish_path(const std::vector<Cell> & grid_path)
  {
    nav_msgs::msg::Path msg;
    msg.header.stamp = now();
    msg.header.frame_id = "map";

    for (const auto & cell : grid_path) {
      const auto world = grid_to_world(cell);
      geometry_msgs::msg::PoseStamped pose;
      pose.header = msg.header;
      pose.pose.position.x = world.first;
      pose.pose.position.y = world.second;
      pose.pose.position.z = 0.0;
      pose.pose.orientation.w = 1.0;
      msg.poses.push_back(pose);
    }

    path_pub_->publish(msg);
  }

  void publish_empty_path()
  {
    nav_msgs::msg::Path msg;
    msg.header.stamp = now();
    msg.header.frame_id = "map";
    path_pub_->publish(msg);
  }

  void publish_start_goal_markers()
  {
    visualization_msgs::msg::Marker marker;
    marker.header.stamp = now();
    marker.header.frame_id = "map";
    marker.ns = "astar_start_goal";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.scale.x = 0.25;
    marker.scale.y = 0.25;
    marker.scale.z = 0.25;
    marker.color.a = 1.0;
    marker.color.r = 0.1;
    marker.color.g = 0.8;
    marker.color.b = 0.2;

    if (has_start_) {
      const auto world = grid_to_world(start_);
      geometry_msgs::msg::Point point;
      point.x = world.first;
      point.y = world.second;
      point.z = 0.1;
      marker.points.push_back(point);
    }
    if (has_goal_) {
      const auto world = grid_to_world(goal_);
      geometry_msgs::msg::Point point;
      point.x = world.first;
      point.y = world.second;
      point.z = 0.1;
      marker.points.push_back(point);
    }

    marker_pub_->publish(marker);
  }

  std::string map_yaml_;
  double inflation_radius_ = 0.30;
  double robot_radius_ = 0.20;
  bool allow_unknown_ = false;
  bool allow_diagonal_ = true;
  double cost_weight_ = 2.0;
  double publish_period_ = 1.0;

  int width_ = 0;
  int height_ = 0;
  double resolution_ = 0.05;
  double origin_x_ = 0.0;
  double origin_y_ = 0.0;
  double origin_yaw_ = 0.0;
  std::vector<int> occupancy_;
  std::vector<int> costmap_;

  Cell start_;
  Cell goal_;
  bool has_start_ = false;
  bool has_goal_ = false;

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr simple_goal_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace lightweight_astar_planner

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<lightweight_astar_planner::AStarPlannerNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("lightweight_astar_planner"), "%s", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
