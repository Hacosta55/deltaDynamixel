#include <cstdio>
#include <memory>
#include <string>

#include "dynamixel_sdk/dynamixel_sdk.h"
#include "rclcpp/rclcpp.hpp"
#include "rcutils/cmdline_parser.h"

#include "read_write_node.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include <algorithm>
#include <cmath>
using Vector3 = geometry_msgs::msg::Vector3;

/* -------------------- Dynamixel Control Table -------------------- */
#define ADDR_OPERATING_MODE    19
#define ADDR_TORQUE_ENABLE    24
#define ADDR_GOAL_POSITION    30
#define ADDR_PRESENT_POSITION 36

#define PROTOCOL_VERSION 1.0
#define BAUDRATE 1000000
#define DEVICE_NAME "/dev/ttyUSB0"

/* -------------------- Global Dynamixel Objects -------------------- */
dynamixel::PortHandler *portHandler;
dynamixel::PacketHandler *packetHandler;

uint8_t dxl_error = 0;
int dxl_comm_result = COMM_TX_FAIL;

uint16_t conver(float grados)
{
  grados = std::clamp(grados, -150.0f, 150.0f);
  return static_cast<uint16_t>(
    std::round((grados + 150.0f) * 1023.0f / 300.0f)
  );
}

/* -------------------- Node Constructor -------------------- */
ReadWriteNode::ReadWriteNode()
: Node("read_write_node")
{
  RCLCPP_INFO(this->get_logger(), "Run read write node");

  this->declare_parameter("qos_depth", 10);
  int qos_depth = 10;
  this->get_parameter("qos_depth", qos_depth);

  auto qos = rclcpp::QoS(rclcpp::KeepLast(qos_depth))
               .reliable()
               .durability_volatile();

  set_position_subscriber_ =
    this->create_subscription<Vector3>(
      "/vector3",
      qos,
      [this](const Vector3::SharedPtr msg) -> void
      {
        uint16_t goal_position11 = conver(msg->x);  // motor 1 (deg)
        uint16_t goal_position21 = conver(msg->y);  // motor 2 (deg)
        uint16_t goal_position31 = conver(msg->z);  // motor 3 (deg)

        //uint32_t goal_position12 =
        //  static_cast<uint32_t>(((goal_position11 / 360.0) * 1023.0) + 312);
        //uint32_t goal_position22 =
        //  static_cast<uint32_t>(((goal_position21 / 360.0) * 1023.0) + 312);
        //uint32_t goal_position32 =
        //  static_cast<uint32_t>(((goal_position31 / 360.0) * 1023.0) + 312);

        /* ---------------- Motor 1 ---------------- */
        dxl_comm_result = packetHandler->write2ByteTxRx(
          portHandler, 1, ADDR_GOAL_POSITION, goal_position11, &dxl_error);

        //dxl_comm_result = packetHandler->write4ByteTxRx(
        //  portHandler, 1, ADDR_GOAL_POSITION, goal_position12, &dxl_error);

        if (dxl_comm_result != COMM_SUCCESS)
          RCLCPP_ERROR(this->get_logger(), "%s",
                       packetHandler->getTxRxResult(dxl_comm_result));
        else if (dxl_error)
          RCLCPP_ERROR(this->get_logger(), "%s",
                       packetHandler->getRxPacketError(dxl_error));
        else
          RCLCPP_INFO(this->get_logger(),
                      "Set [ID: 1] [Goal Position: %d]", goal_position11);

        /* ---------------- Motor 2 ---------------- */
        dxl_comm_result = packetHandler->write2ByteTxRx(
          portHandler, 2, ADDR_GOAL_POSITION, goal_position21, &dxl_error);
        //dxl_comm_result = packetHandler->write4ByteTxRx(
        //  portHandler, 2, ADDR_GOAL_POSITION, goal_position22, &dxl_error);

        if (dxl_comm_result != COMM_SUCCESS)
          RCLCPP_ERROR(this->get_logger(), "%s",
                       packetHandler->getTxRxResult(dxl_comm_result));
        else if (dxl_error)
          RCLCPP_ERROR(this->get_logger(), "%s",
                       packetHandler->getRxPacketError(dxl_error));
        else
          RCLCPP_INFO(this->get_logger(),
                      "Set [ID: 2] [Goal Position: %d]", goal_position21);

        /* ---------------- Motor 3 ---------------- */
        dxl_comm_result = packetHandler->write2ByteTxRx(
          portHandler, 3, ADDR_GOAL_POSITION, goal_position31, &dxl_error);
        //dxl_comm_result = packetHandler->write4ByteTxRx(
        //  portHandler, 3, ADDR_GOAL_POSITION, goal_position32, &dxl_error);

        if (dxl_comm_result != COMM_SUCCESS)
          RCLCPP_ERROR(this->get_logger(), "%s",
                       packetHandler->getTxRxResult(dxl_comm_result));
        else if (dxl_error)
          RCLCPP_ERROR(this->get_logger(), "%s",
                       packetHandler->getRxPacketError(dxl_error));
        else
          RCLCPP_INFO(this->get_logger(),
                      "Set [ID: 3] [Goal Position: %d]", goal_position31);
      }
    );
}


ReadWriteNode::~ReadWriteNode() {}

/* -------------------- Dynamixel Setup -------------------- */
void setupDynamixel(uint8_t dxl_id)
{
  dxl_comm_result = packetHandler->write1ByteTxRx(
    portHandler, dxl_id, ADDR_OPERATING_MODE, 3, &dxl_error);

  if (dxl_comm_result != COMM_SUCCESS)
    RCLCPP_ERROR(rclcpp::get_logger("read_write_node"),
                 "Failed to set Position Control Mode");
  else
    RCLCPP_INFO(rclcpp::get_logger("read_write_node"),
                "Position Control Mode enabled");

  dxl_comm_result = packetHandler->write1ByteTxRx(
    portHandler, dxl_id, ADDR_TORQUE_ENABLE, 1, &dxl_error);

  if (dxl_comm_result != COMM_SUCCESS)
    RCLCPP_ERROR(rclcpp::get_logger("read_write_node"),
                 "Failed to enable torque");
  else
    RCLCPP_INFO(rclcpp::get_logger("read_write_node"),
                "Torque enabled");
}

/* -------------------- Main -------------------- */
int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  portHandler = dynamixel::PortHandler::getPortHandler(DEVICE_NAME);
  packetHandler = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

  if (!portHandler->openPort()) {
    RCLCPP_ERROR(rclcpp::get_logger("read_write_node"),
                 "Failed to open port");
    return -1;
  }

  if (!portHandler->setBaudRate(BAUDRATE)) {
    RCLCPP_ERROR(rclcpp::get_logger("read_write_node"),
                 "Failed to set baudrate");
    return -1;
  }

  setupDynamixel(1);
  setupDynamixel(2);
  setupDynamixel(3);

  auto node = std::make_shared<ReadWriteNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();

  packetHandler->write1ByteTxRx(portHandler, 1, ADDR_TORQUE_ENABLE, 0, &dxl_error);
  packetHandler->write1ByteTxRx(portHandler, 2, ADDR_TORQUE_ENABLE, 0, &dxl_error);
  packetHandler->write1ByteTxRx(portHandler, 3, ADDR_TORQUE_ENABLE, 0, &dxl_error);

  return 0;
}
