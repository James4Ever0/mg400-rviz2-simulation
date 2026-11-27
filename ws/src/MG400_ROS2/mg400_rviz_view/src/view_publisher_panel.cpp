#include "mg400_rviz_view/view_publisher_panel.hpp"

#include <OgreCamera.h>
#include <OgreViewport.h>

#include <QString>
#include <QTimer>
#include <QLabel>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>

#include <rviz_common/display_context.hpp>
#include <rviz_common/view_controller.hpp>
#include <rviz_common/view_manager.hpp>

namespace mg400_rviz_view
{

ViewPublisherPanel::ViewPublisherPanel(QWidget * parent)
: rviz_common::Panel(parent), timer_(nullptr), status_(nullptr)
{
  auto * layout = new QVBoxLayout(this);
  layout->setContentsMargins(4, 4, 4, 4);
  status_ = new QLabel(
    "Waiting for the RViz view manager. This panel will publish /rviz_view.",
    this);
  status_->setWordWrap(true);
  layout->addWidget(status_);
}

ViewPublisherPanel::~ViewPublisherPanel()
{
  if (timer_) {
    timer_->stop();
  }
}

void ViewPublisherPanel::onInitialize()
{
  auto node_abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!node_abstraction) {
    status_->setText("RViz ROS node is unavailable; /rviz_view not published.");
    return;
  }
  node_ = node_abstraction->get_raw_node();
  publisher_ = node_->create_publisher<mg400_msgs::msg::RvizView>("rviz_view", 10);

  timer_ = new QTimer(this);
  connect(timer_, &QTimer::timeout, this, &ViewPublisherPanel::publish_view);
  timer_->start(100);
  status_->setText("Publishing the current RViz camera on /rviz_view at 10 Hz.");
}

void ViewPublisherPanel::publish_view()
{
  if (!publisher_ || !node_) {
    return;
  }

  auto * context = getDisplayContext();
  if (!context) {
    return;
  }
  auto * view_manager = context->getViewManager();
  if (!view_manager) {
    return;
  }
  auto * view = view_manager->getCurrent();
  if (!view) {
    return;
  }
  auto * camera = view->getCamera();
  if (!camera) {
    return;
  }

  const Ogre::Vector3 eye = camera->getRealPosition();
  const Ogre::Vector3 forward = camera->getRealDirection();
  const Ogre::Vector3 up = camera->getRealUp();

  mg400_msgs::msg::RvizView msg;
  msg.header.stamp = node_->now();
  msg.header.frame_id = context->getFixedFrame().toStdString();
  msg.view_controller = view->getClassId().toStdString();

  msg.eye.x = eye.x;
  msg.eye.y = eye.y;
  msg.eye.z = eye.z;
  msg.forward.x = forward.x;
  msg.forward.y = forward.y;
  msg.forward.z = forward.z;
  msg.up.x = up.x;
  msg.up.y = up.y;
  msg.up.z = up.z;

  msg.fov_y = camera->getFOVy().valueRadians();
  msg.near_clip = camera->getNearClipDistance();
  msg.far_clip = camera->getFarClipDistance();

  if (auto * viewport = camera->getViewport()) {
    msg.viewport_width = static_cast<uint32_t>(viewport->getActualWidth());
    msg.viewport_height = static_cast<uint32_t>(viewport->getActualHeight());
  }
  if (msg.viewport_height > 0) {
    msg.aspect_ratio = static_cast<double>(msg.viewport_width) /
      static_cast<double>(msg.viewport_height);
  }

  if (camera->getProjectionType() == Ogre::PT_PERSPECTIVE) {
    msg.projection = "perspective";
    msg.ortho_height = 0.0;
  } else {
    msg.projection = "orthographic";
    msg.ortho_height = camera->getOrthoWindowHeight();
  }

  publisher_->publish(msg);
}

}  // namespace mg400_rviz_view

PLUGINLIB_EXPORT_CLASS(mg400_rviz_view::ViewPublisherPanel, rviz_common::Panel)
