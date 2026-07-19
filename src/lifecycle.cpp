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

#include "vrpn_mocap/lifecycle.hpp"

#include <string>
#include <vector>

namespace vrpn_mocap
{

CallbackRegistrations::~CallbackRegistrations()
{
  Reset();
}

bool CallbackRegistrations::Register(
  const std::string & message_type, const Operation & register_operation,
  const Operation & unregister_operation)
{
  // Store cleanup before changing external state. If allocating/copying the
  // record throws, no callback has been registered and no cleanup can be lost.
  registrations_.push_back(Registration{message_type, unregister_operation});
  int result = -1;
  try {
    result = register_operation();
  } catch (...) {
    registrations_.pop_back();
    throw;
  }
  if (result != 0) {
    registrations_.pop_back();
    return false;
  }
  return true;
}

size_t CallbackRegistrations::Reset()
{
  size_t successful_unregistrations = 0;
  for (auto registration = registrations_.rbegin(); registration != registrations_.rend();
    ++registration)
  {
    if (registration->unregister_operation() == 0) {
      ++successful_unregistrations;
    }
  }
  registrations_.clear();
  return successful_unregistrations;
}

std::vector<std::string> CallbackRegistrations::message_types() const
{
  std::vector<std::string> result;
  result.reserve(registrations_.size());
  for (const auto & registration : registrations_) {
    result.push_back(registration.message_type);
  }
  return result;
}

}  // namespace vrpn_mocap
