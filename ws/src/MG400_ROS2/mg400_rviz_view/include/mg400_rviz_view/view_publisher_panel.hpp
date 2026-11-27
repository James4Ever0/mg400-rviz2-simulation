#ifndef MG400_RVIZ_VIEW__VIEW_PUBLISHER_PANEL_HPP_
#define MG400_RVIZ_VIEW__VIEW_PUBLISHER_PANEL_HPP_

#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>
#include <mg400_msgs/msg/rviz_view.hpp>

class QLabel;
class QTimer;

namespace mg400_rviz_view
{

/// Publishes the current RViz view controller camera at 10 Hz.
/**
 * RViz does not expose its interactive camera on a ROS topic.  This small
 * panel is loaded by display.rviz and reads the active Ogre camera directly
 * from the view manager.  It publishes only observations; it never changes
 * the view.
 */
class ViewPublisherPanel : public rviz_common::Panel
{
public:
  explicit ViewPublisherPanel(QWidget * parent = nullptr);
  ~ViewPublisherPanel() override;

  void onInitialize() override;

private:
  void publish_view();

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<mg400_msgs::msg::RvizView>::SharedPtr publisher_;
  QTimer * timer_;
  QLabel * status_;
};

}  // namespace mg400_rviz_view

#endif  // MG400_RVIZ_VIEW__VIEW_PUBLISHER_PANEL_HPP_
