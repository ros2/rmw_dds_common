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

#include "rmw_dds_common/name_utils.hpp"

#include <string>

#include "rmw/ret_types.h"
#include "rmw/validate_full_topic_name.h"

bool
rmw_dds_common::is_valid_ros_name(const std::string & name)
{
  // Start from an error, so that only the validator can report a valid name
  int validation_result = RMW_TOPIC_INVALID_IS_EMPTY_STRING;
  // Pass the size, so that a name with an embedded null character is not cut short
  rmw_ret_t ret = rmw_validate_full_topic_name_with_size(
    name.c_str(), name.size(), &validation_result, nullptr);
  return RMW_RET_OK == ret && RMW_TOPIC_VALID == validation_result;
}
