// Copyright 2026 Rahul-cs50
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "rmw/validate_full_topic_name.h"

#include "rmw_dds_common/name_utils.hpp"

TEST(test_name_utils, test_valid_names)
{
  const std::vector<std::string> names = {
    "/a", "/chatter", "/ns/chatter", "/_hidden/a_1/b", "/fibonacci/_action/send_goal"};
  for (const std::string & name : names) {
    EXPECT_TRUE(rmw_dds_common::is_valid_ros_name(name)) << name;
  }
}

TEST(test_name_utils, test_invalid_names)
{
  const std::vector<std::string> names = {
    "", "/", "a", "rt/a", "//a", "/a/", "/a//b", "/1a", "/a/1b", "/a-b", "/a b", "/~", "/{a}"};
  for (const std::string & name : names) {
    EXPECT_FALSE(rmw_dds_common::is_valid_ros_name(name)) << name;
  }
}

TEST(test_name_utils, test_embedded_null_character)
{
  // The part before the null character is a valid name
  EXPECT_FALSE(rmw_dds_common::is_valid_ros_name(std::string("/a\0b", 4)));
  EXPECT_FALSE(rmw_dds_common::is_valid_ros_name(std::string("/a\0", 3)));
}

TEST(test_name_utils, test_name_length)
{
  const std::string longest = "/" + std::string(RMW_TOPIC_MAX_NAME_LENGTH - 1, 'a');
  EXPECT_TRUE(rmw_dds_common::is_valid_ros_name(longest));
  EXPECT_FALSE(rmw_dds_common::is_valid_ros_name(longest + "a"));
}
