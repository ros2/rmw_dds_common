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

#ifndef RMW_DDS_COMMON__NAME_UTILS_HPP_
#define RMW_DDS_COMMON__NAME_UTILS_HPP_

#include <string>

#include "rmw_dds_common/visibility_control.h"

namespace rmw_dds_common
{

/// Check if a demangled DDS topic name is a valid ROS topic or service name.
/**
 * Any DDS application can create a topic whose name starts with a ROS prefix,
 * e.g. "rt/a-b", so removing the prefix is not enough to get a ROS name.
 * This function applies the same check as rcl does when it creates a topic or
 * a service, see rmw_validate_full_topic_name().
 *
 * \param[in] name fully qualified name, without the ROS prefix ("rt", "rq" or "rr")
 *   and, for a service, without the "Request" or "Reply" suffix
 * \return `true` if the name is valid, `false` otherwise
 */
RMW_DDS_COMMON_PUBLIC
bool
is_valid_ros_name(const std::string & name);

}  // namespace rmw_dds_common

#endif  // RMW_DDS_COMMON__NAME_UTILS_HPP_
