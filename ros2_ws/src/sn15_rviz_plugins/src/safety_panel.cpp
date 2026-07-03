#include <array>
#include <memory>
#include <string>

#include <QApplication>
#include <QGroupBox>
#include <QKeyEvent>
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
#include "std_srvs/srv/trigger.hpp"

namespace sn15_rviz_plugins
{

class SafetyPanel : public rviz_common::Panel
{
public:
  explicit SafetyPanel(QWidget * parent = nullptr)
  : rviz_common::Panel(parent)
  {
    setFocusPolicy(Qt::StrongFocus);
    qApp->installEventFilter(this);

    auto * layout = new QVBoxLayout;

    status_label_ = new QLabel("Home navigator: not connected");
    status_label_->setWordWrap(true);
    layout->addWidget(status_label_);

    go_home_button_ = new QPushButton("Go Home");
    go_home_button_->setMinimumHeight(48);
    go_home_button_->setStyleSheet("QPushButton { background-color: #1565c0; color: white; font-weight: 700; }");
    layout->addWidget(go_home_button_);

    save_home_button_ = new QPushButton("Save Current Pose As Home");
    save_home_button_->setMinimumHeight(40);
    layout->addWidget(save_home_button_);

    unlock_wheels_button_ = new QPushButton("Unlock Wheels For Manual Move");
    unlock_wheels_button_->setMinimumHeight(42);
    unlock_wheels_button_->setStyleSheet("QPushButton { background-color: #f9a825; color: #111111; font-weight: 700; }");
    layout->addWidget(unlock_wheels_button_);

    lock_wheels_button_ = new QPushButton("Lock Wheels / Re-arm Drive");
    lock_wheels_button_->setMinimumHeight(40);
    layout->addWidget(lock_wheels_button_);

    note_label_ = new QLabel("Go Home stops manual teleop, asks active missions to stop, cancels active Nav2 goals, and sends the saved home pose. Save Home also cancels active navigation and zeros motion before persisting the current map pose. Unlock Wheels resets localization to the saved home pose before disabling the motor controller so the robot can be pushed by hand; Lock Wheels re-arms the drive.");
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
    teleop_status_label_ = new QLabel("RViz teleop relay: waiting. Arrow/WASD starts motion, Space/Esc stops.");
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

    connect(go_home_button_, &QPushButton::clicked, this, [this]() { sendGoHome(); });
    connect(save_home_button_, &QPushButton::clicked, this, [this]() { sendSaveHome(); });
    connect(unlock_wheels_button_, &QPushButton::clicked, this, [this]() { sendUnlockWheels(); });
    connect(lock_wheels_button_, &QPushButton::clicked, this, [this]() { sendLockWheels(); });
    connect(forward_button_, &QPushButton::clicked, this, [this]() { startLatchedTeleop("forward"); });
    connect(back_button_, &QPushButton::clicked, this, [this]() { startLatchedTeleop("back"); });
    connect(left_button_, &QPushButton::clicked, this, [this]() { startLatchedTeleop("left"); });
    connect(right_button_, &QPushButton::clicked, this, [this]() { startLatchedTeleop("right"); });
    connect(stop_button_, &QPushButton::clicked, this, [this]() { stopTeleopHold(); });
  }

  ~SafetyPanel() override
  {
    qApp->removeEventFilter(this);
    stopTeleopHold();
  }

  void onInitialize() override
  {
    auto abstraction = getDisplayContext()->getRosNodeAbstraction().lock();
    if (!abstraction) {
      setStatus("Home navigator: RViz ROS node unavailable");
      return;
    }

    node_ = abstraction->get_raw_node();
    go_home_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_home_navigator/go_home");
    save_home_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_home_navigator/save_current_pose_as_home");
    reset_home_pose_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_map_odom_anchor/reset_to_saved_home");
    unlock_wheels_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_drive_bridge/unlock_wheels");
    lock_wheels_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_drive_bridge/lock_wheels");
    teleop_forward_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_manual_teleop/forward");
    teleop_back_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_manual_teleop/back");
    teleop_left_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_manual_teleop/left");
    teleop_right_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_manual_teleop/right");
    teleop_stop_client_ = node_->create_client<std_srvs::srv::Trigger>("/sn15_manual_teleop/stop");
    setStatus("Home navigator: ready");
    setTeleopStatus("RViz teleop relay: waiting");
  }

private:
  QPushButton * makeTeleopButton(const QString & text)
  {
    auto * button = new QPushButton(text);
    button->setMinimumHeight(44);
    button->setAutoRepeat(false);
    button->setFocusPolicy(Qt::NoFocus);
    return button;
  }

  bool eventFilter(QObject * object, QEvent * event) override
  {
    if (event->type() == QEvent::KeyPress) {
      auto * key_event = static_cast<QKeyEvent *>(event);
      if (handleTeleopKey(key_event)) {
        return true;
      }
    }
    return rviz_common::Panel::eventFilter(object, event);
  }

  bool handleTeleopKey(QKeyEvent * event)
  {
    std::string command;
    switch (event->key()) {
      case Qt::Key_Up:
      case Qt::Key_W:
        command = "forward";
        break;
      case Qt::Key_Down:
      case Qt::Key_S:
        command = "back";
        break;
      case Qt::Key_Left:
      case Qt::Key_A:
        command = "left";
        break;
      case Qt::Key_Right:
      case Qt::Key_D:
        command = "right";
        break;
      case Qt::Key_Space:
      case Qt::Key_Escape:
        command = "stop";
        break;
      default:
        return false;
    }
    if (event->isAutoRepeat()) {
      return true;
    }
    if (command == "stop") {
      stopTeleopHold();
    } else {
      startLatchedTeleop(command);
    }
    return true;
  }

  void sendGoHome()
  {
    stopTeleopHold();
    if (!node_ || !go_home_client_) {
      setStatus("Go Home failed: panel is not initialized");
      return;
    }
    if (!go_home_client_->service_is_ready()) {
      setStatus("Go Home unavailable: /sn15_home_navigator/go_home is not ready");
      return;
    }

    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    go_home_client_->async_send_request(
      request,
      [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        std::string text;
        try {
          auto response = future.get();
          text = response->success ? "Go Home accepted: " : "Go Home rejected: ";
          text += response->message;
        } catch (const std::exception & exc) {
          text = std::string("Go Home failed: ") + exc.what();
        }
        QMetaObject::invokeMethod(
          this,
          [this, text]() { setStatus(text); },
          Qt::QueuedConnection);
      });
    setStatus("Go Home requested");
  }

  void sendSaveHome()
  {
    if (!node_ || !save_home_client_) {
      setStatus("Save Home failed: panel is not initialized");
      return;
    }
    if (!save_home_client_->service_is_ready()) {
      setStatus("Save Home unavailable: /sn15_home_navigator/save_current_pose_as_home is not ready");
      return;
    }

    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    save_home_client_->async_send_request(
      request,
      [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        std::string text;
        try {
          auto response = future.get();
          text = response->success ? "Save Home accepted: " : "Save Home rejected: ";
          text += response->message;
        } catch (const std::exception & exc) {
          text = std::string("Save Home failed: ") + exc.what();
        }
        QMetaObject::invokeMethod(
          this,
          [this, text]() { setStatus(text); },
          Qt::QueuedConnection);
      });
    setStatus("Save Home requested");
  }

  void sendUnlockWheels()
  {
    stopTeleopHold();
    if (!node_) {
      setStatus("Unlock Wheels failed: panel is not initialized");
      return;
    }
    if (!reset_home_pose_client_) {
      sendDriveService(unlock_wheels_client_, "Unlock Wheels", "/sn15_drive_bridge/unlock_wheels");
      return;
    }
    if (!reset_home_pose_client_->service_is_ready()) {
      setStatus("Unlock Wheels requested: saved-home reset unavailable, unlocking wheels directly");
      sendDriveService(unlock_wheels_client_, "Unlock Wheels", "/sn15_drive_bridge/unlock_wheels");
      return;
    }

    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    reset_home_pose_client_->async_send_request(
      request,
      [this](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        bool reset_ok = false;
        std::string text;
        try {
          auto response = future.get();
          reset_ok = response->success;
          text = response->message;
        } catch (const std::exception & exc) {
          text = exc.what();
        }
        QMetaObject::invokeMethod(
          this,
          [this, reset_ok, text]() {
            if (!reset_ok) {
              setStatus("Unlock Wheels rejected: saved-home pose reset failed: " + text);
              return;
            }
            setStatus("Unlock Wheels: saved-home pose reset accepted: " + text);
            sendDriveService(unlock_wheels_client_, "Unlock Wheels", "/sn15_drive_bridge/unlock_wheels");
          },
          Qt::QueuedConnection);
      });
    setStatus("Unlock Wheels requested: resetting pose to saved home first");
  }

  void sendLockWheels()
  {
    stopTeleopHold();
    sendDriveService(lock_wheels_client_, "Lock Wheels", "/sn15_drive_bridge/lock_wheels");
  }

  void sendDriveService(
    const rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr & client,
    const std::string & label,
    const std::string & service_name)
  {
    if (!node_ || !client) {
      setStatus(label + " failed: panel is not initialized");
      return;
    }
    if (!client->service_is_ready()) {
      setStatus(label + " unavailable: " + service_name + " is not ready");
      return;
    }

    auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
    client->async_send_request(
      request,
      [this, label](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        std::string text;
        try {
          auto response = future.get();
          text = response->success ? label + " accepted: " : label + " rejected: ";
          text += response->message;
        } catch (const std::exception & exc) {
          text = label + " failed: " + exc.what();
        }
        QMetaObject::invokeMethod(
          this,
          [this, text]() { setStatus(text); },
          Qt::QueuedConnection);
      });
    setStatus(label + " requested");
  }

  void startLatchedTeleop(const std::string & command)
  {
    held_teleop_command_ = command;
    requestTeleop(command);
  }

  void stopTeleopHold()
  {
    held_teleop_command_.clear();
    requestTeleop("stop");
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

  void setStatus(const std::string & text)
  {
    if (text == status_text_) {
      return;
    }
    status_text_ = text;
    status_label_->setText(QString::fromStdString(text));
  }

  void setTeleopStatus(const std::string & text)
  {
    teleop_status_label_->setText(QString::fromStdString(text));
  }

  QLabel * status_label_ {nullptr};
  QLabel * note_label_ {nullptr};
  QLabel * teleop_status_label_ {nullptr};
  QPushButton * go_home_button_ {nullptr};
  QPushButton * save_home_button_ {nullptr};
  QPushButton * unlock_wheels_button_ {nullptr};
  QPushButton * lock_wheels_button_ {nullptr};
  QPushButton * forward_button_ {nullptr};
  QPushButton * back_button_ {nullptr};
  QPushButton * left_button_ {nullptr};
  QPushButton * right_button_ {nullptr};
  QPushButton * stop_button_ {nullptr};
  rclcpp::Node::SharedPtr node_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr go_home_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr save_home_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr reset_home_pose_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr unlock_wheels_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr lock_wheels_client_;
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
