// Copyright 2026 Justo Dario Valverde
// Licensed under the PolyForm Noncommercial License 1.0.0 (see LICENSE).

#include <memory>

#include "lsrc_mov_control/kinematic_translator.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<lsrc_mov_control::KinematicTranslator>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("kinematic_translator"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
