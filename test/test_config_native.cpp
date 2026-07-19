// MIT License
//
// Copyright (c) 2026 MoCap2Real contributors
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "rcl_yaml_param_parser/parser.h"
#include "rcutils/allocator.h"

namespace
{

using ParamsPointer = std::unique_ptr<rcl_params_t, decltype(&rcl_yaml_node_struct_fini)>;

ParamsPointer ParseConfig(const std::string & relative_path)
{
  ParamsPointer parameters(
    rcl_yaml_node_struct_init(rcutils_get_default_allocator()),
    &rcl_yaml_node_struct_fini);
  if (!parameters ||
    !rcl_parse_yaml_file(
      (std::string(VRPN_MOCAP_SOURCE_DIR) + "/" + relative_path).c_str(), parameters.get()))
  {
    return ParamsPointer(nullptr, &rcl_yaml_node_struct_fini);
  }
  return parameters;
}

TEST(ConfigSchemaNative, DefaultOmitsUntypedEmptyAllowlist)
{
  auto parameters = ParseConfig("config/client.yaml");
  ASSERT_TRUE(parameters);
  ASSERT_EQ(1u, parameters->num_nodes);
  bool found_allowlist = false;
  const rcl_node_params_t & node = parameters->params[0];
  for (size_t i = 0; i < node.num_params; ++i) {
    found_allowlist = found_allowlist ||
      std::string(node.parameter_names[i]) == "tracker_allowlist";
  }
  EXPECT_FALSE(found_allowlist);
}

TEST(ConfigSchemaNative, ContainmentAllowlistHasExactlyTwoStrings)
{
  auto parameters = ParseConfig("config/client_containment.yaml");
  ASSERT_TRUE(parameters);
  rcl_variant_t * allowlist = rcl_yaml_node_struct_get(
    "/vrpn_mocap/vrpn_mocap_client_node", "tracker_allowlist", parameters.get());
  ASSERT_NE(nullptr, allowlist);
  ASSERT_NE(nullptr, allowlist->string_array_value);
  ASSERT_EQ(2u, allowlist->string_array_value->size);
  EXPECT_STREQ("g1_body", allowlist->string_array_value->data[0]);
  EXPECT_STREQ("g1_pelvis_calib", allowlist->string_array_value->data[1]);
}

}  // namespace
