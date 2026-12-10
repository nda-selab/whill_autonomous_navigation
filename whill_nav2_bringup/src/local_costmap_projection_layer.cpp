#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace whill_nav2_bringup
{

class LocalCostmapProjectionLayer : public nav2_costmap_2d::Layer
{
public:
  using Costmap = nav2_msgs::msg::Costmap;

  void onInitialize() override
  {
    auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("Costmap node unavailable");
    }

    declareParameter("enabled", rclcpp::ParameterValue(true));
    declareParameter("topic", rclcpp::ParameterValue(
      std::string("/local_costmap/costmap_raw")));
    declareParameter("source_timeout", rclcpp::ParameterValue(1.5));

    node->get_parameter(name_ + ".enabled", enabled_);
    node->get_parameter(name_ + ".topic", topic_);
    node->get_parameter(name_ + ".source_timeout", source_timeout_);

    if (!std::isfinite(source_timeout_) || source_timeout_ <= 0.0) {
      throw std::runtime_error("Invalid source_timeout");
    }

    current_ = false;

    auto qos = rclcpp::QoS(rclcpp::KeepLast(1))
      .reliable()
      .transient_local();

    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;

    subscription_ = node->create_subscription<Costmap>(
      topic_, qos,
      [this](Costmap::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        local_map_ = validMap(*msg) ? msg : nullptr;
      },
      options);

    RCLCPP_INFO(logger_, "Local costmap projection: %s", topic_.c_str());
  }

  void updateBounds(
    double, double, double,
    double * min_x, double * min_y,
    double * max_x, double * max_y) override
  {
    if (!enabled_) {
      return;
    }

    auto * master = layered_costmap_->getCostmap();

    // Rebuild the entire global costmap.
    *min_x = std::min(*min_x, master->getOriginX());
    *min_y = std::min(*min_y, master->getOriginY());
    *max_x = std::max(*max_x, master->getOriginX() + master->getSizeInMetersX());
    *max_y = std::max(*max_y, master->getOriginY() + master->getSizeInMetersY());
  }

  void updateCosts(
    nav2_costmap_2d::Costmap2D & master,
    int min_i, int min_j, int max_i, int max_j) override
  {
    if (!enabled_) {
      return;
    }

    Costmap::ConstSharedPtr local;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      local = local_map_;
    }

    // Remove all previous global information.
    for (int j = min_j; j < max_j; ++j) {
      auto * row = master.getCharMap()
        + static_cast<std::size_t>(j) * master.getSizeInCellsX();

      std::fill(
        row + min_i, row + max_i,
        nav2_costmap_2d::NO_INFORMATION);
    }

    current_ = false;

    if (!local) {
      return;
    }

    const rclcpp::Time stamp(
      local->header.stamp, clock_->get_clock_type());

    const double age = (clock_->now() - stamp).seconds();

    if (age < 0.0 || age > source_timeout_) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 2000,
        "Local costmap is stale: %.3f s", age);
      return;
    }

    const auto & meta = local->metadata;
    const double lr = meta.resolution;
    const double gr = master.getResolution();

    const double lx = meta.origin.position.x;
    const double ly = meta.origin.position.y;
    const double lx_end = lx + meta.size_x * lr;
    const double ly_end = ly + meta.size_y * lr;

    constexpr double eps = 1e-6;
    constexpr double index_eps = 1e-5;

    // Project overlapping local cells into each global cell.
    for (int j = min_j; j < max_j; ++j) {
      const double y0 = master.getOriginY() + j * gr;
      const double y1 = y0 + gr;

      if (y1 <= ly + eps || y0 >= ly_end - eps) {
        continue;
      }

      const int sy0 = lowerIndex(y0, ly, lr, meta.size_y, index_eps);
      const int sy1 = upperIndex(y1, ly, lr, meta.size_y, index_eps);

      for (int i = min_i; i < max_i; ++i) {
        const double x0 = master.getOriginX() + i * gr;
        const double x1 = x0 + gr;

        if (x1 <= lx + eps || x0 >= lx_end - eps) {
          continue;
        }

        const int sx0 = lowerIndex(x0, lx, lr, meta.size_x, index_eps);
        const int sx1 = upperIndex(x1, lx, lr, meta.size_x, index_eps);

        bool unknown = (
          x0 < lx - eps || x1 > lx_end + eps ||
          y0 < ly - eps || y1 > ly_end + eps);

        unsigned char max_cost = nav2_costmap_2d::FREE_SPACE;

        for (int sy = sy0; sy < sy1; ++sy) {
          for (int sx = sx0; sx < sx1; ++sx) {
            const auto index =
              static_cast<std::size_t>(sy) * meta.size_x + sx;

            const unsigned char cost = local->data[index];

            if (cost == nav2_costmap_2d::NO_INFORMATION) {
              unknown = true;
            } else {
              max_cost = std::max(max_cost, cost);
            }
          }
        }

        unsigned char projected_cost = max_cost;

        // Preserve collision cells even if another cell is unknown.
        if (unknown &&
          max_cost < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
        {
          projected_cost = nav2_costmap_2d::NO_INFORMATION;
        }

        master.setCost(i, j, projected_cost);
      }
    }

    current_ = true;
  }

  void reset() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    local_map_.reset();
    current_ = false;
  }

  bool isClearable() override
  {
    return false;
  }

private:
  bool validMap(const Costmap & msg) const
  {
    const auto & m = msg.metadata;
    const auto & p = m.origin.position;
    const auto & q = m.origin.orientation;

    return
      msg.header.frame_id == layered_costmap_->getGlobalFrameID() &&
      std::isfinite(m.resolution) && m.resolution > 0.0 &&
      m.size_x > 0 && m.size_y > 0 &&
      m.size_x <= 4096 && m.size_y <= 4096 &&
      std::isfinite(p.x) && std::isfinite(p.y) &&
      std::abs(q.x) < 1e-6 &&
      std::abs(q.y) < 1e-6 &&
      std::abs(q.z) < 1e-6 &&
      std::abs(std::abs(q.w) - 1.0) < 1e-6 &&
      msg.data.size() ==
        static_cast<std::size_t>(m.size_x) * m.size_y;
  }

  static int lowerIndex(
    double position, double origin,
    double resolution, int size, double eps)
  {
    return static_cast<int>(std::clamp(
      std::floor((position - origin) / resolution + eps),
      0.0, static_cast<double>(size)));
  }

  static int upperIndex(
    double position, double origin,
    double resolution, int size, double eps)
  {
    return static_cast<int>(std::clamp(
      std::ceil((position - origin) / resolution - eps),
      0.0, static_cast<double>(size)));
  }

  std::string topic_;
  double source_timeout_{1.5};

  std::mutex mutex_;
  Costmap::ConstSharedPtr local_map_;
  rclcpp::Subscription<Costmap>::SharedPtr subscription_;
};

}  // namespace whill_nav2_bringup

PLUGINLIB_EXPORT_CLASS(
  whill_nav2_bringup::LocalCostmapProjectionLayer,
  nav2_costmap_2d::Layer)