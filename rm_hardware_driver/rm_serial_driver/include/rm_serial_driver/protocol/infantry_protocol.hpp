
#ifndef SERIAL_DRIVER_INFANTRY_PROTOCOL_HPP_
#define SERIAL_DRIVER_INFANTRY_PROTOCOL_HPP_

#include "rm_serial_driver/protocol.hpp"

namespace ist::serial_driver::protocol {
// 步兵通信协议
class ProtocolInfantry : public Protocol {
public:
  explicit ProtocolInfantry(std::string_view port_name, bool enable_data_print);

  ~ProtocolInfantry() = default;

  void send(const rm_interfaces::msg::GimbalCmd &data) override;

  bool receive(rm_interfaces::msg::SerialReceiveData &data) override;

  std::vector<rclcpp::SubscriptionBase::SharedPtr> getSubscriptions(
    rclcpp::Node::SharedPtr node) override;

  std::vector<rclcpp::Client<rm_interfaces::srv::SetMode>::SharedPtr> getClients(
    rclcpp::Node::SharedPtr node) const override;

  std::string getErrorMessage() override { return packet_tool_->getErrorMessage(); }

private:
  FixedPacketTool<16>::SharedPtr packet_tool_;
};
}  // namespace ist::serial_driver::protocol

#endif  // SERIAL_DRIVER_INFANTRY_PROTOCOL_HPP_
