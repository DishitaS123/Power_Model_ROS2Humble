#include "loads.h"
#include "test_load_node.h"

using namespace std::chrono_literals;
using std::placeholders::_1;

LoadPublisher::LoadPublisher()
: Node("load_publisher")
{
  // create publisher for total power draw
  this->publisher_ = this->create_publisher<sensor_msgs::msg::JointState>("total_power_draw_w", 10);

  this->power_draw_list_publisher_ = this->create_publisher<sensor_msgs::msg::JointState>(
    "power_draw_on_rails_w", 10);

  this->voltage_rail_control_sub = this->create_subscription<sensor_msgs::msg::JointState>(
    "/power_rail_distribution_v_a", 10,
    std::bind(&LoadPublisher::rail_control, this, _1));

  this->fault_control_sub =
    this->create_subscription<sensor_msgs::msg::JointState>(
    "/fault_status", 10,
    std::bind(&LoadPublisher::fault_control, this, _1));

  // gathers names of loads and size of total loads from launch file
  this->declare_parameter("normal_distribution_loads", std::vector<std::string>{});
  this->normal_distribution_loads =
    this->get_parameter("normal_distribution_loads").as_string_array();

  this->get_parameter("use_sim_time", use_sim_time);

  // gathers external loads topics names
  this->declare_parameter("external_loads_topics_list", std::vector<std::string>{});
  this->external_load_topics = this->get_parameter("external_loads_topics_list").as_string_array();

  this->declare_parameter("12V_rail_loads", std::vector<std::string>{});
  this->loads_12V_ = this->get_parameter("12V_rail_loads").as_string_array();

  this->declare_parameter("5V_rail_loads", std::vector<std::string>{});
  this->loads_5V_ = this->get_parameter("5V_rail_loads").as_string_array();

  this->declare_parameter("3_3V_rail_loads", std::vector<std::string>{});
  this->loads_3_3V_ = this->get_parameter("3_3V_rail_loads").as_string_array();

  this->loads_size = this->normal_distribution_loads.size() + this->external_load_topics.size();

  for (auto i : this->normal_distribution_loads) {
    this->load_names.push_back(i);
  }
  for (auto j : this->external_load_topics) {
    this->load_names.push_back(j);
  }

  // vector that stores load draws for each load
  load_draws_.resize(this->loads_size, 0.0);

  // vector that stores subscriber objects
  load_subscriptions_.resize(this->loads_size);

  for (size_t i = 0; i < normal_distribution_loads.size(); i++) {
    name = "electric_load_w_" + normal_distribution_loads[i] + "_w";

    // create subscription object for each load and listens for value
    load_subscriptions_[i] = this->create_subscription<sensor_msgs::msg::JointState>(
      name, 10,
      [this, i](const sensor_msgs::msg::JointState::SharedPtr msg) {
        if (!msg->position.empty()) {load_draws_[i] = msg->position[0];}
      });
  }

  for (size_t i = 0; i < external_load_topics.size(); i++) {
    external_name = external_load_topics[i];

    // create subscription object for each external load and listens for value
    load_subscriptions_[i +
      normal_distribution_loads.size()] = this->create_subscription<sensor_msgs::msg::JointState>(
      external_name, 10,
      [this, i](const sensor_msgs::msg::JointState::SharedPtr msg) {
        if (!msg->position.empty()) {
          load_draws_[i + normal_distribution_loads.size()] = msg->position[0];
        }
      });
  }

  // creates solar and umbilical power subscription which is external and comes from a different topic than the other loads
  this->solar_umbilical_power_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "solar_and_umbilical_power_w", 10,
    [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
      if (!msg->position.empty()) {solar_umbilical_power_load_ = msg->position[0];}
    });

  if (use_sim_time) {
    RCLCPP_INFO(this->get_logger(), "Using simulated time for loads model");
    this->timer_ = rclcpp::create_timer(
      this,
      // from rclcpp::Node
      this->get_clock(),
      rclcpp::Duration::from_seconds(1.0),
      std::bind(&LoadPublisher::timer_callback, this));
  } else {
    RCLCPP_INFO(this->get_logger(), "Using system time for loads model");
    timer_ = this->create_wall_timer(
      1000ms,
      std::bind(&LoadPublisher::timer_callback, this));
  }

  // subscribes to fault status
  this->fault_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
    "fault_status", 10,
    std::bind(&LoadPublisher::fault_callback, this, _1));
}

void LoadPublisher::SummationOfPower()
{
  // adds power draw before 12 V rails is turned off
  for (auto name_on_12V : this->loads_12V_) {
    for (size_t i = 0; i < load_names.size(); i++) {
      if (load_names[i].find(name_on_12V) != std::string::npos) {
        RCLCPP_INFO(
          this->get_logger(), "ADDED POWER DRAW ON 12V: %s %.2f",
          this->load_names[i].c_str(), this->load_draws_[i]);
        this->power_draw_on_rails_dict_["12V_Rail"] += this->load_draws_[i];
      }
    }
  }

  // adds power draw before 5 V rails is turned off
  for (auto name_on_5V : this->loads_5V_) {
    for (size_t j = 0; j < load_names.size(); j++) {
      if (load_names[j].find(name_on_5V) != std::string::npos) {
        RCLCPP_INFO(
          this->get_logger(), "ADDED POWER DRAW ON 5V: %s %.2f",
          this->load_names[j].c_str(), this->load_draws_[j]);
        this->power_draw_on_rails_dict_["5V_Rail"] += this->load_draws_[j];
        RCLCPP_INFO(
          this->get_logger(), "ADDED POWER DRAW ON 5V: %.2f",
          this->power_draw_on_rails_dict_["5V_Rail"]);
      }
    }
  }

  // adds power draw before 3.3 V rails is turned off
  for (auto name_on_3_3V : this->loads_3_3V_) {
    for (size_t d = 0; d < load_names.size(); d++) {
      if (load_names[d].find(name_on_3_3V) != std::string::npos) {
        RCLCPP_INFO(
          this->get_logger(), "ADDED POWER DRAW ON 3.3V: %s %.2f",
          this->load_names[d].c_str(), this->load_draws_[d]);
        this->power_draw_on_rails_dict_["3_3V_Rail"] += this->load_draws_[d];
        RCLCPP_INFO(
          this->get_logger(), "ADDED POWER DRAW ON 3.3V: %.2f",
          this->power_draw_on_rails_dict_["3_3V_Rail"]);
      }
    }
  }

  this->power_draw_on_rails_dict_["28V_Rail"] += this->solar_umbilical_power_load_;
}


void LoadPublisher::CheckRails()
{
  // debug statement
  // RCLCPP_INFO(
  //   this->get_logger(), "voltage: %.2f V, current: %.2f A, size: %.ld",
  //   this->battery_bus_voltage_, this->battery_bus_current_, rail_on_off_.size()); // size is four

  for (const auto & pair : this->rail_control_dict_) {
    RCLCPP_INFO(this->get_logger(), "%s : %f", pair.first.c_str(), pair.second);
  }

  if (rail_control_dict_["28V_Rail"] < 0.5) {  //TODO: <= or <
    this->power_draw_on_rails_dict_["28V_Rail"] = 0.0;
  }
  if (rail_control_dict_["12V_Rail"] < 0.5) {  //TODO: <= or <
    for (auto name_on_12V : this->loads_12V_) {
      for (size_t i = 0; i < load_names.size(); i++) {
        if (load_names[i].find(name_on_12V) != std::string::npos) {
          // debug statements
          //this->power_draw_on_rails_dict_["12V_Rail"] -= this->load_draws_[i];
          // RCLCPP_INFO(
          //   this->get_logger(), "SUBTRACTED POWER DRAW ON 12V: %.2f",
          //   this->power_draw_on_rails_dict_["12V_Rail"]);
          this->load_draws_[i] = 0.0;
          //this->power_draw_on_rails_dict_["12V_Rail"] = 0.0;

          RCLCPP_INFO(
            this->get_logger(), "CheckRails load turned off %s: %.2f",
            this->load_names[i].c_str(), this->load_draws_[i]);
        } else {
          // the name does not appear
        }
      }
      this->power_draw_on_rails_dict_["12V_Rail"] = 0.0;
    }
  }
  if (rail_control_dict_["5V_Rail"] < 0.5) {
    for (auto name_on_5V : this->loads_5V_) {
      for (size_t i = 0; i < load_names.size(); i++) {
        if (load_names[i].find(name_on_5V) != std::string::npos) {
          // debug statements
          // this->power_draw_on_rails_dict_["5V_Rail"] -= this->load_draws_[i];
          // RCLCPP_INFO(
          //   this->get_logger(), "SUBTRACTED POWER DRAW ON 5V: %.2f",
          //   this->power_draw_on_rails_dict_["5V_Rail"]);
          this->load_draws_[i] = 0.0;
          this->power_draw_on_rails_dict_["5V_Rail"] = 0.0;
        }
      }
      this->power_draw_on_rails_dict_["5V_Rail"] = 0.0;


    }
  }
  if (rail_control_dict_["3_3V_Rail"] < 0.5) {
    for (auto name_on_3_3V : this->loads_3_3V_) {
      for (size_t i = 0; i < load_names.size(); i++) {
        if (load_names[i].find(name_on_3_3V) != std::string::npos) {
          // debug statements
          // this->power_draw_on_rails_dict_["3_3V_Rail"] -= this->load_draws_[i];
          // RCLCPP_INFO(
          //   this->get_logger(), "SUBTRACTED POWER DRAW ON 3.3V: %.2f",
          //   this->power_draw_on_rails_dict_["3_3V_Rail"]);
          this->load_draws_[i] = 0.0;
        }
      }
      this->power_draw_on_rails_dict_["3_3V_Rail"] = 0.0;

    }
  }
}


void LoadPublisher::timer_callback()
{
  // calculating power draw on each rail prior to them being turned off
  SummationOfPower();
  //this->getPowerOutput();
  CheckRails();

  RCLCPP_INFO(
    this->get_logger(), "POWER RAIL DICTIONARY: 28V Rail %.2f",
    this->power_draw_on_rails_dict_["28V_Rail"]);
  RCLCPP_INFO(
    this->get_logger(), "POWER RAIL DICTIONARY: 12V Rail %.2f",
    this->power_draw_on_rails_dict_["12V_Rail"]);
  RCLCPP_INFO(
    this->get_logger(), "POWER RAIL DICTIONARY: 5V Rail %.2f",
    this->power_draw_on_rails_dict_["5V_Rail"]);
  RCLCPP_INFO(
    this->get_logger(), "POWER RAIL DICTIONARY: 3.3V Rail %.2f",
    this->power_draw_on_rails_dict_["3_3V_Rail"]);

  total_load_ = 0.0;
  // for each loads adds up the power draw as retrieved from the load draws array
  for (size_t i = 0; i < load_draws_.size(); i++) {
    total_load_ += load_draws_[i];
  }

  RCLCPP_INFO(this->get_logger(), "TEST: Publishing Total Power Draw: %.2f W", total_load_);

  // TODO: adds solar and umbilical power load
  total_load_ += solar_umbilical_power_load_;

  // publishes message to total power draw topic
  auto message = sensor_msgs::msg::JointState();
  message.name.push_back("total_power_draw_w");
  message.position.push_back(total_load_);
  message.velocity.push_back(0.0);

  RCLCPP_INFO(this->get_logger(), "Publishing Total Power Draw: %.2f W", total_load_);
  publisher_->publish(message);


  // publishes power_draw_rail_message to power_draw_on_rails_w topic
  auto power_draw_rail_message = sensor_msgs::msg::JointState();
  power_draw_rail_message.name.push_back("28V_Rail");
  power_draw_rail_message.position.push_back(this->power_draw_on_rails_dict_["28V_Rail"]);
  power_draw_rail_message.name.push_back("12V_Rail");
  power_draw_rail_message.position.push_back(this->power_draw_on_rails_dict_["12V_Rail"]);
  power_draw_rail_message.name.push_back("5V_Rail");
  power_draw_rail_message.position.push_back(this->power_draw_on_rails_dict_["5V_Rail"]);
  power_draw_rail_message.name.push_back("3_3V_Rail");
  power_draw_rail_message.position.push_back(this->power_draw_on_rails_dict_["3_3V_Rail"]);

  power_draw_list_publisher_->publish(power_draw_rail_message);

  this->power_draw_on_rails_dict_["28V_Rail"] = 0.0;
  this->power_draw_on_rails_dict_["12V_Rail"] = 0.0;
  this->power_draw_on_rails_dict_["5V_Rail"] = 0.0;
  this->power_draw_on_rails_dict_["3_3V_Rail"] = 0.0;
}

// void LoadPublisher::getPowerOutput()
// {
//   // creates subscriber to voltage rail feedback topic, outputs message in proper format, and publishes message to feedback topic
//   this->voltage_rail_control_sub = this->create_subscription<sensor_msgs::msg::JointState>(
//     "voltage_rails_on_off_control", 10,
//     [this](const sensor_msgs::msg::JointState::SharedPtr msg) {
//       if (!msg->position.empty()) {
//         // RCLCPP_INFO(
//         //   this->get_logger(), "Names: %s\nPosition: %s",
//         //   this->msg_formatter(msg->name).c_str(), this->msg_formatter(msg->position).c_str());

//         feedback_publisher_->publish(*msg);
//       }
//     });
// }


void LoadPublisher::rail_control(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  //pass through loads
  if (!msg->position.empty()) {
    // Use joint `name` entries as keys for the rail control map and
    // iterate safely using the minimum available elements.
    if (!msg->name.empty() && !msg->velocity.empty()) {
      size_t n = std::min(msg->name.size(), msg->position.size());
      for (size_t i = 0; i < n; ++i) {
        this->rail_control_dict_[msg->name[i]] = msg->position[i];
      }
    }
  } else {
    //RCLCPP_ERROR(this->get_logger(), "Message is empty.");
  }
}

void LoadPublisher::fault_control(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (!msg->position.empty()) {

    //this->battery_fault_code = msg->position[0];

    // if ((msg->position.size()) > 1) {
    //   //this->rail_fault_code = msg->position[1];
    // } else {
    RCLCPP_ERROR(this->get_logger(), "Fault Message is not empty.");
    // }

  } else {
    // Reset to sensible defaults when message empty
    // this->battery_fault_code = 0.0;
    // this->rail_fault_code = 0.0;
    RCLCPP_ERROR(this->get_logger(), "Fault Message is empty.");

  }
}


// subscribes to fault status topic to check if a fault is present
void LoadPublisher::fault_callback(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  if (!msg->position.empty()) {

    this->battery_fault_code = msg->position[0];

    if ((msg->position.size()) > 1) {
      this->rail_fault_code = msg->position[1];
    } else {
      RCLCPP_ERROR(this->get_logger(), "Message does not contain rail fault code.");
    }

  } else {
    // Reset to sensible defaults when message empty
    this->battery_fault_code = 0.0;
    this->rail_fault_code = 0.0;
    RCLCPP_ERROR(this->get_logger(), "Message is empty.");

  }
}
