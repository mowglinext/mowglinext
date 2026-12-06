// Copyright (C) 2024 Cedric <cedric@mowgli.dev>
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "mowgli_map/map_server_node.hpp"

int main(int argc, char** argv)
{
   std::this_thread::sleep_for(std::chrono::seconds(60));//Renaud


  rclcpp::init(argc, argv);

  const auto node = std::make_shared<mowgli_map::MapServerNode>();

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
