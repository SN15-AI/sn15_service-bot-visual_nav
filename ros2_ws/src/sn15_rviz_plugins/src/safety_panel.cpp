#include <memory>
#include <string>

#include <QHBoxLayout>
#include <QLabel>
#include <QMetaObject>
#include <QPushButton>
#include <QVBoxLayout>
#include <QWidget>

#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_common/panel.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace sn15_rviz_plugins
{

class SafetyPanel : public rviz_common::Panel
{
public:
  explicit SafetyPanel(QWidget * parent = nullptr)
  : rviz_common::Panel(parent)
  {
    auto * layout = new QVBoxLayout;

    status_label_ = new QLabel("Safety gate: not connected");
    status_label_->setWordWrap(true);
    layout->addWidget(status_label_);

    auto * button_row = new QHBoxLayout;
    estop_button_ = new QPushButton("E-STOP");
    reset_button_ = new QPushButton("Reset Gate");
    estop_button_->setMinimumHeight(48);
    reset_button_->setMinimumHeight(48);
    estop_button_->setStyleSheet("QPushButton { background-color: #b00020; color: white; font-weight: 700; }");
    reset_button_->setStyleSheet("QPushButton { background-color: #455a64; color: white; font-weight: 600; }");
    button_row->addWidget(estop_button_);
    button_row->addWidget(reset_button_);
    layout->addLayout(button_row);

    note_label_ = new QLabel("E-stop latches /sn15_safety_gate and forces zero velocity. Reset only clears the software gate; it does not start motion.");
    note_label_->setWordWrap(true);
    layout->addWidget(note_label_);

    setLayout(layout);

    connect(estop_button_, &QPushButton::clicked, this, [this]() { sendEstop(); });
    connect(reset_button_, &QPushButton::clicked, this, [this]() { sendReset(); });
  }

  void onInitialize() override
  {
    auto abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
    if (!abstraction) {
      setStatus("Safety gate: RViz ROS node unavailable");
      return;
    }

    node_ = abstraction->get_raw_node();
    estop_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/sn15_safety_gate/estop_cmd", 10);
    reset_pub_ = node_->create_publisher<std_msgs::msg::Bool>("/sn15_safety_gate/reset_cmd", 10);
    estop_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_safety_gate/estop");
    reset_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_safety_gate/reset");
    state_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/sn15_safety_gate/state",
      10,
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        QMetaObject::invokeMethod(
          this,
          [this, text = msg->data]() { setStatus("Safety gate: " + text); },
          Qt::QueuedConnection);
      });
    setStatus("Safety gate: waiting for state");
  }

private:
  void sendEstop()
  {
    if (!node_ || !estop_pub_) {
      setStatus("E-stop failed: panel is not initialized");
      return;
    }

    std_msgs::msg::Bool msg;
    msg.data = true;
    estop_pub_->publish(msg);
    callTrigger(estop_client_);
    setStatus("E-stop requested");
  }

  void sendReset()
  {
    if (!node_ || !reset_pub_) {
      setStatus("Reset failed: panel is not initialized");
      return;
    }

    std_msgs::msg::Bool msg;
    msg.data = true;
    reset_pub_->publish(msg);
    callTrigger(reset_client_);
    setStatus("Safety gate reset requested");
  }

  void callTrigger(const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client)
  {
    if (!client || !client->service_is_ready()) {
      return;
    }
    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    client->async_send_request(request);
  }

  void setStatus(const std::string & text)
  {
    status_label_->setText(QString::fromStdString(text));
  }

  QLabel * status_label_ {nullptr};
  QLabel * note_label_ {nullptr};
  QPushButton * estop_button_ {nullptr};
  QPushButton * reset_button_ {nullptr};
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr reset_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr estop_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_client_;
};

}  // namespace sn15_rviz_plugins

PLUGINLIB_EXPORT_CLASS(sn15_rviz_plugins::SafetyPanel, rviz_common::Panel)
