/******************************************************************************
 * Copyright 2026 The Openbot Authors (duyongquan)
 *****************************************************************************/

#include "autoviz/common/interaction/topology_graph_builder.hpp"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

#include "autolink/common/types.hpp"
#include "autolink/proto/role_attributes.pb.h"
#include "autolink/service_discovery/topology_manager.hpp"
#include "autoviz/bridge/remote_bridge_client.hpp"

#include <QJsonArray>

namespace autoviz {
namespace integration {
namespace {

constexpr char kNodePrefix[] = "n:";
constexpr char kChannelPrefix[] = "c:";
constexpr char kServicePrefix[] = "s:";

std::string MakeNodeId(const std::string& node_name) {
  return kNodePrefix + node_name;
}

std::string MakeChannelId(const std::string& channel_name) {
  return kChannelPrefix + channel_name;
}

std::string MakeServiceId(const std::string& service_name) {
  return kServicePrefix + service_name;
}

bool IsInternalServiceChannel(const std::string& channel_name) {
  const std::size_t req_len = strlen(autolink::SRV_CHANNEL_REQ_SUFFIX);
  const std::size_t res_len = strlen(autolink::SRV_CHANNEL_RES_SUFFIX);
  if (channel_name.size() >= req_len &&
      channel_name.compare(channel_name.size() - req_len, req_len,
                           autolink::SRV_CHANNEL_REQ_SUFFIX) == 0) {
    return true;
  }
  if (channel_name.size() >= res_len &&
      channel_name.compare(channel_name.size() - res_len, res_len,
                           autolink::SRV_CHANNEL_RES_SUFFIX) == 0) {
    return true;
  }
  return false;
}

std::string ToLowerAscii(std::string value) {
  for (char& ch : value) {
    ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  }
  return value;
}

/**
 * @brief Comma-separated include/exclude filter (rqt-lite).
 *
 * Examples:
 * - @c "perception,camera" — match if any include term hits
 * - @c "-/tf,-parameter" — match unless any exclude term hits
 * - @c "sensing,-/tf" — include sensing, exclude /tf
 */
struct TokenFilter {
  std::vector<std::string> includes;
  std::vector<std::string> excludes;

  static TokenFilter Parse(const std::string& filter_text) {
    TokenFilter out;
    std::string token;
    auto flush = [&]() {
      std::size_t begin = 0;
      while (begin < token.size() &&
             std::isspace(static_cast<unsigned char>(token[begin]))) {
        ++begin;
      }
      std::size_t end = token.size();
      while (end > begin &&
             std::isspace(static_cast<unsigned char>(token[end - 1]))) {
        --end;
      }
      if (begin >= end) {
        token.clear();
        return;
      }
      std::string part = ToLowerAscii(token.substr(begin, end - begin));
      token.clear();
      if (part.empty()) {
        return;
      }
      if (part.front() == '-') {
        part.erase(part.begin());
        if (!part.empty()) {
          out.excludes.push_back(std::move(part));
        }
      } else {
        out.includes.push_back(std::move(part));
      }
    };
    for (char ch : filter_text) {
      if (ch == ',') {
        flush();
      } else {
        token.push_back(ch);
      }
    }
    flush();
    return out;
  }
};

std::string ExtractFirstPrefix(const std::string& channel_name) {
  if (channel_name.empty() || channel_name.front() != '/') {
    return channel_name;
  }
  const std::size_t second = channel_name.find('/', 1);
  if (second == std::string::npos) {
    return channel_name;
  }
  return channel_name.substr(0, second);
}

bool MatchesPrefixFilter(const std::string& channel_name,
                         const std::string& prefix_filter) {
  if (prefix_filter.empty()) {
    return true;
  }
  if (prefix_filter == channel_name) {
    return true;
  }
  if (prefix_filter.back() == '/') {
    return channel_name.rfind(prefix_filter, 0) == 0;
  }
  return channel_name.rfind(prefix_filter + "/", 0) == 0 ||
         channel_name == prefix_filter;
}

bool IsQuietChannel(const std::string& channel_name) {
  const std::string lower = ToLowerAscii(channel_name);
  if (lower == "/tf" || lower == "/tf_static") {
    return true;
  }
  if (lower.size() >= 3 &&
      (lower.compare(lower.size() - 3, 3, "/tf") == 0 ||
       (lower.size() >= 10 &&
        lower.compare(lower.size() - 10, 10, "/tf_static") == 0))) {
    return true;
  }
  if (lower.find("parameter_events") != std::string::npos ||
      lower.find("parameter_updates") != std::string::npos ||
      lower.find("parameter_descriptions") != std::string::npos) {
    return true;
  }
  if (lower.find("/rosout") != std::string::npos) {
    return true;
  }
  return false;
}

void AppendHash(std::ostringstream* stream, const std::string& value) {
  if (stream == nullptr) {
    return;
  }
  (*stream) << value << '\n';
}

void AppendRemoteRoles(const QJsonObject& snapshot, const char* field,
                       const char* endpoints, bool service,
                       std::vector<autolink::proto::RoleAttributes>* roles) {
  for (const auto value : snapshot.value(field).toArray()) {
    const auto row = value.toObject();
    const auto name = row.value("name").toString().toStdString();
    if (name.empty()) continue;
    for (const auto endpoint : row.value(endpoints).toArray()) {
      const auto node = endpoint.toString().toStdString();
      if (node.empty()) continue;
      auto& role = roles->emplace_back();
      role.set_node_name(node);
      if (service) {
        role.set_service_name(name);
      } else {
        role.set_channel_name(name);
      }
    }
  }
}

}  // namespace

TopologyGraph BuildTopologyGraph(const TopologyGraphBuildOptions& options,
                                 const bridge::RemoteBridgeClient* remote) {
  TopologyGraph graph;
  auto* topology = remote ? nullptr
                          : autolink::service_discovery::TopologyManager::Instance();
  if (!remote && !topology) {
    return graph;
  }

  const TokenFilter filter = TokenFilter::Parse(options.filter_text);
  std::unordered_map<std::string, GraphVertex> vertex_map;
  std::vector<GraphEdge> edges;
  std::ostringstream hash_stream;

  auto ensure_node = [&](const std::string& node_name) -> const std::string& {
    const std::string id = MakeNodeId(node_name);
    if (vertex_map.find(id) == vertex_map.end()) {
      GraphVertex vertex;
      vertex.id = id;
      vertex.kind = GraphVertexKind::kNode;
      vertex.label = node_name;
      vertex_map.emplace(id, std::move(vertex));
    }
    return vertex_map.find(id)->first;
  };

  auto ensure_channel = [&](const std::string& channel_name,
                            const std::string& message_type) -> const std::string& {
    const std::string id = MakeChannelId(channel_name);
    auto it = vertex_map.find(id);
    if (it == vertex_map.end()) {
      GraphVertex vertex;
      vertex.id = id;
      vertex.kind = GraphVertexKind::kChannel;
      vertex.label = channel_name;
      vertex.detail = message_type;
      it = vertex_map.emplace(id, std::move(vertex)).first;
    } else if (it->second.detail.empty() && !message_type.empty()) {
      it->second.detail = message_type;
    }
    return it->first;
  };

  auto ensure_service = [&](const std::string& service_name,
                            const std::string& message_type) -> const std::string& {
    const std::string id = MakeServiceId(service_name);
    auto it = vertex_map.find(id);
    if (it == vertex_map.end()) {
      GraphVertex vertex;
      vertex.id = id;
      vertex.kind = GraphVertexKind::kService;
      vertex.label = service_name;
      vertex.detail = message_type;
      it = vertex_map.emplace(id, std::move(vertex)).first;
    } else if (it->second.detail.empty() && !message_type.empty()) {
      it->second.detail = message_type;
    }
    return it->first;
  };

  auto name_excluded = [&](const std::string& name) -> bool {
    if (filter.excludes.empty()) {
      return false;
    }
    const std::string lower = ToLowerAscii(name);
    for (const std::string& exclude : filter.excludes) {
      if (lower.find(exclude) != std::string::npos) {
        return true;
      }
    }
    return false;
  };

  auto name_included = [&](const std::string& name) -> bool {
    if (filter.includes.empty()) {
      return true;
    }
    const std::string lower = ToLowerAscii(name);
    for (const std::string& include : filter.includes) {
      if (lower.find(include) != std::string::npos) {
        return true;
      }
    }
    return false;
  };

  auto channel_visible = [&](const std::string& channel_name) -> bool {
    if (IsInternalServiceChannel(channel_name)) {
      return false;
    }
    if (!MatchesPrefixFilter(channel_name, options.prefix_filter)) {
      return false;
    }
    // Exclude applies to the channel name itself.
    if (name_excluded(channel_name)) {
      return false;
    }
    return true;
  };

  if (remote || topology->channel_manager() != nullptr) {
    std::vector<std::string> channel_names;
    std::vector<autolink::proto::RoleAttributes> writers;
    std::vector<autolink::proto::RoleAttributes> readers;
    std::unordered_map<std::string, std::string> channel_types;
    if (remote) {
      const auto& snapshot = remote->connectionGraph();
      AppendRemoteRoles(snapshot, "publishedTopics", "publisherIds", false,
                        &writers);
      AppendRemoteRoles(snapshot, "subscribedTopics", "subscriberIds", false,
                        &readers);
      for (const auto& channel : remote->channels()) {
        channel_types.emplace(channel.topic, channel.type);
      }
    } else {
      const auto channel_manager = topology->channel_manager();
      channel_manager->GetChannelNames(&channel_names);
      channel_manager->GetWriters(&writers);
      channel_manager->GetReaders(&readers);
    }

    struct ChannelEndpoints {
      std::vector<std::string> writer_nodes;
      std::vector<std::string> reader_nodes;
      std::string message_type;
    };
    std::unordered_map<std::string, ChannelEndpoints> endpoints;

    for (const autolink::proto::RoleAttributes& writer : writers) {
      if (writer.channel_name().empty() || writer.node_name().empty()) {
        continue;
      }
      ChannelEndpoints& entry = endpoints[writer.channel_name()];
      entry.writer_nodes.push_back(writer.node_name());
      if (entry.message_type.empty() && !writer.message_type().empty()) {
        entry.message_type = writer.message_type();
      }
    }
    for (const autolink::proto::RoleAttributes& reader : readers) {
      if (reader.channel_name().empty() || reader.node_name().empty()) {
        continue;
      }
      ChannelEndpoints& entry = endpoints[reader.channel_name()];
      entry.reader_nodes.push_back(reader.node_name());
      if (entry.message_type.empty() && !reader.message_type().empty()) {
        entry.message_type = reader.message_type();
      }
    }

    if (remote) {
      for (auto& [name, entry] : endpoints) {
        channel_names.push_back(name);
        const auto type = channel_types.find(name);
        if (type != channel_types.end()) entry.message_type = type->second;
      }
    }
    std::sort(channel_names.begin(), channel_names.end());
    for (const std::string& channel_name : channel_names) {
      if (!channel_visible(channel_name)) {
        continue;
      }
      const auto it = endpoints.find(channel_name);
      if (it == endpoints.end()) {
        continue;
      }

      const ChannelEndpoints& entry = it->second;
      bool endpoint_matches = name_included(channel_name);
      if (!endpoint_matches) {
        for (const std::string& node_name : entry.writer_nodes) {
          if (name_included(node_name)) {
            endpoint_matches = true;
            break;
          }
        }
      }
      if (!endpoint_matches) {
        for (const std::string& node_name : entry.reader_nodes) {
          if (name_included(node_name)) {
            endpoint_matches = true;
            break;
          }
        }
      }
      if (!endpoint_matches) {
        continue;
      }

      std::unordered_set<std::string> writer_nodes(entry.writer_nodes.begin(),
                                                   entry.writer_nodes.end());
      std::unordered_set<std::string> reader_nodes(entry.reader_nodes.begin(),
                                                   entry.reader_nodes.end());

      if (options.quiet_mode && IsQuietChannel(channel_name)) {
        continue;
      }
      if (options.hide_dead_end_channels && reader_nodes.empty() &&
          !writer_nodes.empty()) {
        continue;
      }
      if (options.hide_leaf_channels &&
          (writer_nodes.size() + reader_nodes.size()) < 2) {
        continue;
      }

      if (options.show_channels) {
        const std::string& channel_id =
            ensure_channel(channel_name, entry.message_type);
        AppendHash(&hash_stream, channel_id);
        for (const std::string& node_name : writer_nodes) {
          const std::string& node_id = ensure_node(node_name);
          edges.push_back({node_id, channel_id, GraphEdgeKind::kPublish});
          AppendHash(&hash_stream, node_id + ">" + channel_id);
        }
        for (const std::string& node_name : reader_nodes) {
          const std::string& node_id = ensure_node(node_name);
          edges.push_back({channel_id, node_id, GraphEdgeKind::kSubscribe});
          AppendHash(&hash_stream, channel_id + ">" + node_id);
        }
      } else {
        for (const std::string& writer_node : writer_nodes) {
          const std::string& writer_id = ensure_node(writer_node);
          AppendHash(&hash_stream, writer_id);
          for (const std::string& reader_node : reader_nodes) {
            const std::string& reader_id = ensure_node(reader_node);
            edges.push_back({writer_id, reader_id, GraphEdgeKind::kRelay});
            AppendHash(&hash_stream, writer_id + "~>" + reader_id);
          }
        }
      }
    }
  }

  if (options.show_services && (remote || topology->service_manager() != nullptr)) {
    std::vector<autolink::proto::RoleAttributes> servers;
    std::unordered_map<std::string, std::vector<autolink::proto::RoleAttributes>>
        remote_clients;
    std::unordered_map<std::string, std::string> service_types;
    if (remote) {
      const auto& snapshot = remote->connectionGraph();
      AppendRemoteRoles(snapshot, "advertisedServices", "providerIds", true,
                        &servers);
      std::vector<autolink::proto::RoleAttributes> clients;
      AppendRemoteRoles(snapshot, "calledServices", "callerIds", true, &clients);
      std::unordered_set<std::string> service_names;
      for (const auto& server : servers) {
        service_names.insert(server.service_name());
      }
      for (auto& client : clients) {
        const auto name = client.service_name();
        if (service_names.insert(name).second) {
          servers.emplace_back().set_service_name(name);
        }
        remote_clients[name].push_back(std::move(client));
      }
      for (const auto& service : remote->services()) {
        service_types.emplace(service.name, service.request_type);
      }
    } else {
      topology->service_manager()->GetServers(&servers);
    }
    std::sort(servers.begin(), servers.end(),
              [](const autolink::proto::RoleAttributes& lhs,
                 const autolink::proto::RoleAttributes& rhs) {
                return lhs.service_name() < rhs.service_name();
              });

    std::unordered_set<std::string> service_client_edges;
    for (const autolink::proto::RoleAttributes& server : servers) {
      const std::string& service_name = server.service_name();
      if (service_name.empty()) {
        continue;
      }
      if (name_excluded(service_name)) {
        continue;
      }

      std::vector<autolink::proto::RoleAttributes> clients;
      const auto* endpoints = &clients;
      if (remote) {
        const auto it = remote_clients.find(service_name);
        if (it != remote_clients.end()) endpoints = &it->second;
      } else {
        topology->service_manager()->GetClients(service_name, &clients);
      }

      bool endpoint_matches =
          name_included(service_name) || name_included(server.node_name());
      if (!endpoint_matches) {
        for (const autolink::proto::RoleAttributes& client : *endpoints) {
          if (name_included(client.node_name())) {
            endpoint_matches = true;
            break;
          }
        }
      }
      if (!endpoint_matches) {
        continue;
      }

      const auto type = service_types.find(service_name);
      const std::string& service_id = ensure_service(
          service_name,
          type == service_types.end() ? server.message_type() : type->second);
      AppendHash(&hash_stream, service_id);

      if (!server.node_name().empty()) {
        const std::string& node_id = ensure_node(server.node_name());
        edges.push_back({node_id, service_id, GraphEdgeKind::kServiceServer});
        AppendHash(&hash_stream, node_id + "srv>" + service_id);
      }

      if (remote && !service_client_edges.insert(service_name).second) continue;
      std::unordered_set<std::string> client_nodes;
      for (const autolink::proto::RoleAttributes& client : *endpoints) {
        if (client.node_name().empty()) {
          continue;
        }
        client_nodes.insert(client.node_name());
      }
      for (const std::string& client_node : client_nodes) {
        const std::string& node_id = ensure_node(client_node);
        edges.push_back({node_id, service_id, GraphEdgeKind::kServiceClient});
        AppendHash(&hash_stream, node_id + "cli>" + service_id);
      }
    }
  }

  if (remote) {
    for (const auto value : remote->connectionGraph().value("nodes").toArray()) {
      const auto name = value.toString().toStdString();
      if (!name.empty() && !name_excluded(name) && name_included(name)) {
        ensure_node(name);
      }
    }
  } else if (topology->node_manager() != nullptr) {
    std::vector<autolink::proto::RoleAttributes> nodes;
    topology->node_manager()->GetNodes(&nodes);
    for (const autolink::proto::RoleAttributes& node : nodes) {
      if (node.node_name().empty()) {
        continue;
      }
      if (name_excluded(node.node_name()) || !name_included(node.node_name())) {
        continue;
      }
      ensure_node(node.node_name());
    }
  }

  graph.vertices.reserve(vertex_map.size());
  for (auto& entry : vertex_map) {
    graph.vertices.push_back(std::move(entry.second));
  }
  std::sort(graph.vertices.begin(), graph.vertices.end(),
            [](const GraphVertex& lhs, const GraphVertex& rhs) {
              if (lhs.kind != rhs.kind) {
                return static_cast<int>(lhs.kind) < static_cast<int>(rhs.kind);
              }
              return lhs.label < rhs.label;
            });
  graph.edges = std::move(edges);
  if (remote) {
    for (const auto& vertex : graph.vertices) {
      AppendHash(&hash_stream, vertex.id);
      AppendHash(&hash_stream, vertex.detail);
    }
  }
  graph.topology_hash = hash_stream.str();
  return graph;
}
std::vector<std::string> ListChannelPrefixGroups() {
  auto* topology = autolink::service_discovery::TopologyManager::Instance();
  if (topology == nullptr || topology->channel_manager() == nullptr) {
    return {};
  }

  std::vector<std::string> channel_names;
  topology->channel_manager()->GetChannelNames(&channel_names);

  std::unordered_set<std::string> prefixes;
  for (const std::string& channel_name : channel_names) {
    if (IsInternalServiceChannel(channel_name)) {
      continue;
    }
    prefixes.insert(ExtractFirstPrefix(channel_name));
  }

  std::vector<std::string> groups(prefixes.begin(), prefixes.end());
  std::sort(groups.begin(), groups.end());
  return groups;
}

}  // namespace integration
}  // namespace autoviz
