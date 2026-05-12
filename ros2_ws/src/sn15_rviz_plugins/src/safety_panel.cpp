#include <array>
#include <memory>
#include <string>

#include <QApplication>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMetaObject>
#include <QPushButton>
#include <QGridLayout>
#include <QTimer>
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

    auto * teleop_group = new QGroupBox("Manual teleop");
    auto * teleop_layout = new QGridLayout;
    forward_button_ = makeTeleopButton("Forward");
    back_button_ = makeTeleopButton("Back");
    left_button_ = makeTeleopButton("Left");
    right_button_ = makeTeleopButton("Right");
    stop_button_ = new QPushButton("Stop");
    stop_button_->setMinimumHeight(44);
    stop_button_->setStyleSheet("QPushButton { background-color: #263238; color: white; font-weight: 700; }");
    teleop_status_label_ = new QLabel("RViz teleop relay: waiting");
    teleop_status_label_->setWordWrap(true);
    teleop_layout->addWidget(forward_button_, 0, 1);
    teleop_layout->addWidget(left_button_, 1, 0);
    teleop_layout->addWidget(stop_button_, 1, 1);
    teleop_layout->addWidget(right_button_, 1, 2);
    teleop_layout->addWidget(back_button_, 2, 1);
    teleop_layout->addWidget(teleop_status_label_, 3, 0, 1, 3);
    teleop_group->setLayout(teleop_layout);
    layout->addWidget(teleop_group);

    setLayout(layout);

    teleop_keepalive_timer_ = new QTimer(this);
    teleop_keepalive_timer_->setInterval(250);
    connect(teleop_keepalive_timer_, &QTimer::timeout, this, [this]() { sendTeleopKeepalive(); });

    connect(estop_button_, &QPushButton::clicked, this, [this]() { sendEstop(); });
    connect(reset_button_, &QPushButton::clicked, this, [this]() { sendReset(); });
    connect(forward_button_, &QPushButton::pressed, this, [this]() { startTeleopHold("forward", forward_button_); });
    connect(back_button_, &QPushButton::pressed, this, [this]() { startTeleopHold("back", back_button_); });
    connect(left_button_, &QPushButton::pressed, this, [this]() { startTeleopHold("left", left_button_); });
    connect(right_button_, &QPushButton::pressed, this, [this]() { startTeleopHold("right", right_button_); });
    connect(forward_button_, &QPushButton::released, this, [this]() { stopTeleopHold(); });
    connect(back_button_, &QPushButton::released, this, [this]() { stopTeleopHold(); });
    connect(left_button_, &QPushButton::released, this, [this]() { stopTeleopHold(); });
    connect(right_button_, &QPushButton::released, this, [this]() { stopTeleopHold(); });
    connect(stop_button_, &QPushButton::clicked, this, [this]() { stopTeleopHold(); });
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
    teleop_forward_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_manual_teleop/forward");
    teleop_back_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_manual_teleop/back");
    teleop_left_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_manual_teleop/left");
    teleop_right_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_manual_teleop/right");
    teleop_stop_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_manual_teleop/stop");
    state_sub_ = node_->create_subscription<std_msgs::msg::String>(
      "/sn15_safety_gate/state",
      10,
      [this](std_msgs::msg::String::ConstSharedPtr msg) {
        QMetaObject::invokeMethod(
          this,
          [this, text = msg->data]() { setStatus(compactSafetyState(text)); },
          Qt::QueuedConnection);
      });
    setStatus("Safety gate: waiting for state");
    setTeleopStatus("RViz teleop relay: waiting");
  }

private:
  QPushButton * makeTeleopButton(const QString & text)
  {
    auto * button = new QPushButton(text);
    button->setMinimumHeight(44);
    button->setAutoRepeat(false);
    return button;
  }

  void sendEstop()
  {
    stopTeleopHold();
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

  void startTeleopHold(const std::string & command, QPushButton * button)
  {
    held_teleop_command_ = command;
    held_teleop_button_ = button;
    requestTeleop(command);
    if (teleop_keepalive_timer_) {
      teleop_keepalive_timer_->start();
    }
  }

  void stopTeleopHold()
  {
    held_teleop_command_.clear();
    held_teleop_button_ = nullptr;
    if (teleop_keepalive_timer_) {
      teleop_keepalive_timer_->stop();
    }
    requestTeleop("stop");
  }

  void sendTeleopKeepalive()
  {
    const bool left_mouse_down = (QApplication::mouseButtons() & Qt::LeftButton) == Qt::LeftButton;
    if (!left_mouse_down || !held_teleop_button_ || !held_teleop_button_->isDown()) {
      stopTeleopHold();
      return;
    }
    if (!held_teleop_command_.empty()) {
      requestTeleop(held_teleop_command_, true);
    }
  }

  void requestTeleop(const std::string & command, bool quiet = false)
  {
    auto client = teleopClient(command);
    if (!client) {
      if (!quiet) {
        setTeleopStatus("Unknown teleop command: " + command);
      }
      return;
    }
    if (!client->service_is_ready()) {
      if (!quiet) {
        setTeleopStatus("RViz teleop relay is not ready for " + command);
      }
      return;
    }
    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    client->async_send_request(
      request,
      [this, command, quiet](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        std::string text;
        try {
          auto response = future.get();
          text = response->success ? "Teleop " : "Teleop rejected ";
          text += command + ": " + response->message;
        } catch (const std::exception & exc) {
          text = std::string("Teleop failed: ") + exc.what();
        }
        if (quiet) {
          return;
        }
        QMetaObject::invokeMethod(
          this,
          [this, text]() { setTeleopStatus(text); },
          Qt::QueuedConnection);
      });
  }

  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr teleopClient(const std::string & command)
  {
    if (command == "forward") {
      return teleop_forward_client_;
    }
    if (command == "back") {
      return teleop_back_client_;
    }
    if (command == "left") {
      return teleop_left_client_;
    }
    if (command == "right") {
      return teleop_right_client_;
    }
    if (command == "stop") {
      return teleop_stop_client_;
    }
    return nullptr;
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
    if (text == status_text_) {
      return;
    }
    status_text_ = text;
    status_label_->setText(QString::fromStdString(text));
  }

  std::string compactSafetyState(const std::string & text) const
  {
    if (text.find("\"estopped\": true") != std::string::npos || text.find("\"estopped\":true") != std::string::npos) {
      return "E-stop: latched";
    }
    if (text.find("\"estopped\": false") != std::string::npos || text.find("\"estopped\":false") != std::string::npos) {
      return "E-stop: ready";
    }
    return "E-stop: state received";
  }

  void setTeleopStatus(const std::string & text)
  {
    teleop_status_label_->setText(QString::fromStdString(text));
  }

  QLabel * status_label_ {nullptr};
  QLabel * note_label_ {nullptr};
  QLabel * teleop_status_label_ {nullptr};
  QPushButton * estop_button_ {nullptr};
  QPushButton * reset_button_ {nullptr};
  QPushButton * forward_button_ {nullptr};
  QPushButton * back_button_ {nullptr};
  QPushButton * left_button_ {nullptr};
  QPushButton * right_button_ {nullptr};
  QPushButton * stop_button_ {nullptr};
  QTimer * teleop_keepalive_timer_ {nullptr};
  QPushButton * held_teleop_button_ {nullptr};
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr reset_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr estop_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr teleop_forward_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr teleop_back_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr teleop_left_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr teleop_right_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr teleop_stop_client_;
  std::string status_text_;
  std::string held_teleop_command_;
};

}  // namespace sn15_rviz_plugins

PLUGINLIB_EXPORT_CLASS(sn15_rviz_plugins::SafetyPanel, rviz_common::Panel)
