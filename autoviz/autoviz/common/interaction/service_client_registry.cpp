/******************************************************************************
 * Copyright 2026 The Openbot Authors (duyongquan)
 *****************************************************************************/

#include "autoviz/common/interaction/service_client_registry.hpp"

#include <algorithm>
#include <future>
#include <utility>

#include <QThread>

#include "autoviz/bridge/remote_bridge_client.hpp"

namespace autoviz {
namespace integration {

ServiceClientRegistry& ServiceClientRegistry::instance() {
  static ServiceClientRegistry registry;
  return registry;
}

void ServiceClientRegistry::setNode(
    const std::shared_ptr<::autolink::Node>& node) {
  std::lock_guard<std::mutex> lock(mutex_);
  node_ = node;
  remote_.reset();
  clients_.clear();
}

void ServiceClientRegistry::setRemoteClient(
    const std::shared_ptr<bridge::RemoteBridgeClient>& client) {
  std::lock_guard<std::mutex> lock(mutex_);
  node_.reset();
  clients_.clear();
  remote_ = client;
}

std::shared_ptr<bridge::RemoteBridgeClient> ServiceClientRegistry::remoteClient() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return remote_.lock();
}

ServiceClientRegistry::RawClientPtr ServiceClientRegistry::ensureClientLocked(
    const std::string& service_name) {
  const auto found = clients_.find(service_name);
  if (found != clients_.end() && found->second != nullptr) {
    return found->second;
  }

  auto node = node_.lock();
  if (node == nullptr || service_name.empty()) {
    return nullptr;
  }

  RawClientPtr client =
      node->CreateClient<::autolink::message::RawMessage,
                         ::autolink::message::RawMessage>(service_name);
  if (client != nullptr) {
    clients_.emplace(service_name, client);
  }
  return client;
}

bool ServiceClientRegistry::serviceIsReady(const std::string& service_name) const {
  if (const auto remote = remoteClient()) {
    const auto services = remote->services();
    return std::any_of(services.begin(), services.end(), [&](const auto& service) {
      return service.name == service_name;
    });
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const auto found = clients_.find(service_name);
  if (found == clients_.end() || found->second == nullptr) {
    return false;
  }
  return found->second->ServiceIsReady();
}

ServiceCallResult ServiceClientRegistry::call(
    const std::string& service_name, const std::string& request_bytes,
    std::chrono::seconds timeout) {
  ServiceCallResult result;
  if (service_name.empty()) {
    result.error = "service name is empty";
    return result;
  }

  if (auto remote = remoteClient()) {
    if (QThread::currentThread() == remote->thread()) {
      return {false, {}, "Bridge service calls require a worker thread"};
    }
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    auto promise = std::make_shared<std::promise<ServiceCallResult>>();
    auto future = promise->get_future();
    remote->callService(service_name, request_bytes, deadline,
                        [promise](std::string bytes, std::string error) {
      promise->set_value({error.empty(), std::move(bytes), std::move(error)});
    });
    remote.reset();
    promise.reset();
    if (future.wait_until(deadline) != std::future_status::ready) {
      return {false, {}, "Bridge service call timed out"};
    }
    try {
      return future.get();
    } catch (const std::future_error&) {
      return {false, {}, "Bridge disconnected"};
    }
  }

  RawClientPtr client;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    client = ensureClientLocked(service_name);
  }
  if (client == nullptr) {
    result.error = "failed to create service client";
    return result;
  }

  auto request =
      std::make_shared<::autolink::message::RawMessage>(request_bytes);
  const auto response = client->SendRequest(request, timeout);
  if (response == nullptr) {
    result.error = "service call failed or timed out";
    return result;
  }

  result.response_bytes = response->message;
  result.ok = true;
  return result;
}

}  // namespace integration
}  // namespace autoviz
