// Copyright (c) 2026 Capella
// Licensed under the Apache License, Version 2.0.

// Test-only LD_PRELOAD shim: block the calling thread, not the whole process.
#include <dlfcn.h>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <thread>

#include "bond/msg/status.hpp"
#include "rcl/publisher.h"
#include "rcl/service.h"

namespace
{
void delay(const char * name, const char * target_env, const char * delay_env)
{
  const char * target = std::getenv(target_env);
  const char * seconds = std::getenv(delay_env);
  if (name && target && seconds && std::strcmp(name, target) == 0) {
    const double duration = std::atof(seconds);
    if (duration > 0.0) {
      std::fprintf(stderr, "[map_switch_fault] delaying %s by %.3f s\n", name, duration);
      std::this_thread::sleep_for(std::chrono::duration<double>(duration));
    }
  }
}
}  // namespace

extern "C" rcl_ret_t rcl_publish(
  const rcl_publisher_t * publisher, const void * message,
  rmw_publisher_allocation_t * allocation)
{
  using Function = decltype(&rcl_publish);
  static auto original = reinterpret_cast<Function>(dlsym(RTLD_NEXT, "rcl_publish"));
  const auto topic = rcl_publisher_get_topic_name(publisher);
  const char * bond_topic = std::getenv("MAP_SWITCH_TEST_BOND_TOPIC");
  const char * identity_file = std::getenv("MAP_SWITCH_TEST_IDENTITY_FILE");
  if (topic && bond_topic && identity_file && std::strcmp(topic, bond_topic) == 0) {
    // Only this server is preloaded. Record its identity so the receiver can
    // exclude the manager's heartbeats, including on older rclpy without GIDs.
    const auto status = static_cast<const bond::msg::Status *>(message);
    static std::string last_instance;
    if (status->instance_id != last_instance) {
      const auto temporary = std::string(identity_file) + ".tmp";
      std::ofstream(temporary) << status->instance_id;
      std::rename(temporary.c_str(), identity_file);
      last_instance = status->instance_id;
    }
  }
  delay(
    topic,
    "MAP_SWITCH_TEST_TOPIC", "MAP_SWITCH_TEST_PUBLISH_DELAY");
  return original(publisher, message, allocation);
}

extern "C" rcl_ret_t rcl_send_response(
  const rcl_service_t * service, rmw_request_id_t * header, void * response)
{
  using Function = decltype(&rcl_send_response);
  static auto original = reinterpret_cast<Function>(dlsym(RTLD_NEXT, "rcl_send_response"));
  delay(
    rcl_service_get_service_name(service),
    "MAP_SWITCH_TEST_SERVICE", "MAP_SWITCH_TEST_RESPONSE_DELAY");
  return original(service, header, response);
}
