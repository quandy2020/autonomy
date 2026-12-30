#include "autoviz/bridge/remote_bridge_client.hpp"

#include <cstdint>
#include <google/protobuf/descriptor.pb.h>

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QHostAddress>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QList>
#include <QTemporaryDir>
#include <QThread>
#include <QWebSocketServer>
#include <QtEndian>
#include <algorithm>
#include <iostream>
#include <memory>
#include <optional>

#include "autoviz/common/interaction/topology_graph_builder.hpp"
#include "autoviz/ui/publish/publish_message_codec.hpp"

namespace {
bool WaitFor(const std::function<bool()>& ready) {
  QElapsedTimer timer;
  timer.start();
  while (!ready() && timer.elapsed() < 3000) {
    QCoreApplication::processEvents();
    QThread::msleep(1);
  }
  return ready();
}

bool CheckDownload(autoviz::bridge::RemoteBridgeClient& client,
                   QWebSocket& peer, QString& request, const QString& path,
                   bool change_version, bool size_limited = false) {
  constexpr auto chunk_size = 8 * 1024 * 1024;
  const QString uri = "asset://large.bin";
  const QByteArray original("original file");
  QFile target(path);
  if (!target.open(QIODevice::WriteOnly) ||
      target.write(original) != original.size())
    return false;
  target.close();

  request.clear();
  const auto result = std::make_shared<std::optional<QString>>();
  client.downloadAsset(
      uri, path, [result](QString error) { *result = std::move(error); },
      size_limited ? chunk_size : -1);
  if (!WaitFor([&] { return !request.isEmpty(); })) return false;
  const auto probe = QJsonDocument::fromJson(request.toUtf8()).object();
  const bool metadata_only = probe.value("metadataOnly").toBool();
  if (probe.value("op").toString() != "fetchAsset" ||
      probe.value("uri").toString() != uri ||
      probe.value("id").toString().isEmpty() ||
      probe.value("encoding").toString() == "binary" ||
      probe.contains("requestId"))
    return false;
  if (metadata_only) {
    if (probe.contains("offset") || probe.contains("length")) return false;
  } else if (probe.value("offset").toInteger(-1) != 0 ||
             probe.value("length").toInteger() != 1) {
    return false;
  }

  request.clear();
  QJsonObject metadata{{"op", "fetchAssetResponse"},
                       {"id", probe.value("id")},
                       {"uri", uri},
                       {"ok", true},
                       {"version", "version-one"},
                       {"totalSize", chunk_size + 2}};
  if (!metadata_only) metadata["offset"] = 0;
  peer.sendTextMessage(QString::fromUtf8(QJsonDocument(metadata).toJson()));
  if (size_limited) {
    return WaitFor([&] { return result->has_value(); }) &&
           **result == "Bridge resource exceeds the download size limit" &&
           request.isEmpty() && target.open(QIODevice::ReadOnly) &&
           target.readAll() == original;
  }
  const auto chunk_id = [&](qint64 offset, qint64 length) {
    if (!WaitFor([&] { return !request.isEmpty(); })) return uint32_t{0};
    const auto chunk = QJsonDocument::fromJson(request.toUtf8()).object();
    request.clear();
    if (chunk.value("op").toString() != "fetchAsset" ||
        chunk.value("uri").toString() != uri ||
        chunk.value("encoding").toString() != "binary" ||
        chunk.value("offset").toInteger(-1) != offset ||
        chunk.value("length").toInteger() != length ||
        chunk.value("ifVersion").toString() != "version-one")
      return uint32_t{0};
    return static_cast<uint32_t>(chunk.value("requestId").toInteger());
  };
  const auto first = chunk_id(0, chunk_size);
  if (!first) return false;
  QByteArray frame(10, '\0');
  frame[0] = 4;
  qToLittleEndian<uint32_t>(first, frame.data() + 1);
  const QByteArray body(chunk_size, '\x6a');
  frame.append(body);
  peer.sendBinaryMessage(frame);
  const auto second = chunk_id(chunk_size, 2);
  if (!second || second == first || *result) return false;
  if (!target.open(QIODevice::ReadOnly) || target.readAll() != original)
    return false;
  target.close();

  const QByteArray tail("\0\xff", 2);
  const QByteArray error("Asset version changed");
  frame.resize(10);
  qToLittleEndian<uint32_t>(second, frame.data() + 1);
  if (change_version) {
    frame[5] = 1;
    qToLittleEndian<uint32_t>(static_cast<uint32_t>(error.size()),
                              frame.data() + 6);
    frame.append(error);
  } else {
    frame.append(tail);
  }
  peer.sendBinaryMessage(frame);
  if (!WaitFor([&] { return result->has_value(); }) ||
      !target.open(QIODevice::ReadOnly))
    return false;
  if (change_version) {
    return **result == QString::fromLatin1(error) &&
           target.readAll() == original;
  }
  return (**result).isEmpty() && target.size() == chunk_size + 2 &&
         target.read(chunk_size) == body && target.readAll() == tail;
}
}  // namespace

int main(int argc, char** argv) {
  QCoreApplication app(argc, argv);
  QWebSocketServer server("bridge fixture", QWebSocketServer::NonSecureMode);
#if QT_VERSION >= QT_VERSION_CHECK(6, 4, 0)
  server.setSupportedSubprotocols({"autolink.websocket.v1"});
#endif
  if (!server.listen(QHostAddress::LocalHost)) {
    return 1;
  }

  std::string data;
  std::string alternate_data;
  autoviz::bridge::RemoteBridgeClient client(
      [&](const auto& topic, const auto& bytes) {
        if (topic == "/status") {
          data = bytes;
        } else if (topic == "/other") {
          alternate_data = bytes;
        }
      },
      {"/status"});
  client.setWanted("/status", true);
  client.addGraphViewer();
  client.addGraphViewer();
  client.start(server.serverUrl(), {});
  const auto updates = std::make_shared<QList<QJsonObject>>();
  const QJsonObject param{{"name", "node/counter"},
                          {"type", "int64"},
                          {"value", "9007199254740993"}};
  for (int pass = 0; pass < 2; ++pass) {
    if (!WaitFor([&] { return server.hasPendingConnections(); })) {
      std::cerr << "Client did not connect or reconnect\n";
      return 1;
    }
    std::unique_ptr<QWebSocket> peer(server.nextPendingConnection());
#if QT_VERSION >= QT_VERSION_CHECK(6, 4, 0)
    if (peer->subprotocol() != "autolink.websocket.v1") {
      return 1;
    }
#endif
    QString request;
    QJsonObject watch_request;
    QList<QJsonObject> graph_subscriptions;
    QList<QJsonObject> service_lists;
    QList<QJsonObject> service_call_event_subs;
    QList<QJsonObject> channel_diagnostics;
    int graph_unsubscriptions = 0;
    QObject::connect(peer.get(), &QWebSocket::textMessageReceived, &app,
                     [&](const QString& message) {
                       auto json =
                           QJsonDocument::fromJson(message.toUtf8()).object();
                       const auto op = json.value("op").toString();
                       if (op == "subscribeParameterUpdates" ||
                           op == "unsubscribeParameterUpdates") {
                         watch_request = std::move(json);
                       } else if (op == "subscribeConnectionGraph") {
                         graph_subscriptions.append(std::move(json));
                       } else if (op == "unsubscribeConnectionGraph") {
                         ++graph_unsubscriptions;
                       } else if (op == "listServices") {
                         service_lists.append(std::move(json));
                       } else if (op == "subscribeServiceCallEvents" ||
                                  op == "unsubscribeServiceCallEvents") {
                         service_call_event_subs.append(std::move(json));
                       } else if (op == "getChannelDiagnostics") {
                         channel_diagnostics.append(std::move(json));
                       } else if (op == "getConnectionGraph") {
                         // Paged graph fetches must not look like subscribe.
                       } else {
                         request = message;
                       }
                     });
    QJsonArray capabilities{"clientPublish",  "parameters",
                            "parameterWrite", "parametersSubscribe",
                            "assets",         "connectionGraph"};
    if (pass == 0) {
      capabilities.append("parameterUnset");
      capabilities.append("connectionGraphDelta");
      capabilities.append("connectionGraphResync");
      capabilities.append("connectionGraphPages");
      capabilities.append("clientPublishAck");
      capabilities.append("clientPublishDeadline");
      capabilities.append("clientPublishSchema");
      capabilities.append("clientPublishRaw");
      capabilities.append("assetRanges");
      capabilities.append("assetVersions");
      capabilities.append("assetMetadata");
      capabilities.append("subscriptionLatestOnly");
      capabilities.append("diagnostics");
      capabilities.append("subscriptionProtobuf");
      capabilities.append("subscriptionMaxPayload");
      capabilities.append("subscriptionRateLimit");
      capabilities.append("subscriptionUpdateLimits");
      capabilities.append("time");
      capabilities.append("services");
      capabilities.append("serviceCallEvents");
    }
    peer->sendTextMessage(QString::fromUtf8(
        QJsonDocument(QJsonObject{{"op", "serverInfo"},
                                  {"sessionId", "sess-autolink"},
                                  {"capabilities", capabilities}})
            .toJson(QJsonDocument::Compact)));
    if (pass == 0) {
      if (!WaitFor([&] { return !service_lists.isEmpty(); }) ||
          client.sessionId() != "sess-autolink" || !client.canCallServices() ||
          !client.canWatchServiceCalls() ||
          !client.canRateLimitSubscriptions() ||
          !client.canPageConnectionGraph() || !client.canPublishRaw() ||
          !client.canFetchAssetMetadata()) {
        std::cerr << "Client did not page the remote service catalog\n";
        return 1;
      }
      peer->sendTextMessage(QString::fromUtf8(
          QJsonDocument(
              QJsonObject{{"op", "serviceCatalog"},
                          {"id", service_lists.front().value("id")},
                          {"services", QJsonArray{}}})
              .toJson(QJsonDocument::Compact)));
    }
    peer->sendTextMessage(QStringLiteral(
        R"({"op":"advertise","channels":[{"id":9,"topic":"/status","encoding":"raw","schemaName":"raw"}]})"));
    if (!WaitFor([&] { return !request.isEmpty(); })) {
      return 1;
    }
    const auto message = QJsonDocument::fromJson(request.toUtf8()).object();
    const auto subscription =
        message.value("subscriptions").toArray().at(0).toObject();
    if (message.value("op").toString() != "subscribe" ||
        !client.sessionReady() || !client.canFetchAssets() ||
        subscription.value("channelId").toInt() != 9 ||
        subscription.value("id").toInt() != 1 ||
        (pass == 0 ? subscription.value("latestOnly") != QJsonValue(true)
                   : subscription.contains("latestOnly")) ||
        (pass == 0 ? subscription.value("maxPayloadBytes").toInteger() !=
                         32 * 1024 * 1024 - 13
                   : subscription.contains("maxPayloadBytes")) ||
        (pass == 0 && subscription.contains("minIntervalMs")) ||
        client.channels().size() != 1 ||
        client.sessionId() != "sess-autolink" ||
        (pass == 0) != client.canCallServices() ||
        (pass == 0) != client.canPageConnectionGraph() ||
        (pass == 0) != client.canPublishRaw() ||
        (pass == 0) != client.canFetchAssetMetadata()) {
      std::cerr << "Client did not subscribe to the advertised channel\n";
      return 1;
    }
    if (pass == 0) {
      request.clear();
      client.setMinIntervalMs("/status", 50);
      if (!WaitFor([&] { return !request.isEmpty(); })) {
        std::cerr << "Client did not update the subscription rate limit\n";
        return 1;
      }
      const auto limit_update =
          QJsonDocument::fromJson(request.toUtf8()).object();
      const auto limit_entry =
          limit_update.value("subscriptions").toArray().at(0).toObject();
      if (limit_update.value("op").toString() != "subscribe" ||
          limit_entry.value("id").toInt() != 1 ||
          limit_entry.value("channelId").toInt() != 9 ||
          limit_entry.value("minIntervalMs").toInt() != 50) {
        std::cerr << "Rate-limit update did not reuse the live subscription\n";
        return 1;
      }

      const auto channel_diag =
          std::make_shared<std::pair<QJsonObject, QString>>();
      client.readChannelDiagnostics(9, [channel_diag](QJsonObject values,
                                                      QString error) {
        *channel_diag = {std::move(values), std::move(error)};
      });
      if (!WaitFor([&] { return !channel_diagnostics.isEmpty(); })) {
        std::cerr << "Client did not request channel diagnostics\n";
        return 1;
      }
      const auto probe = channel_diagnostics.front();
      if (probe.value("op").toString() != "getChannelDiagnostics" ||
          probe.value("channelId").toInt() != 9 ||
          probe.value("id").toString().isEmpty()) {
        std::cerr << "Channel diagnostics request was malformed\n";
        return 1;
      }
      peer->sendTextMessage(QString::fromUtf8(
          QJsonDocument(
              QJsonObject{{"op", "channelDiagnostics"},
                          {"id", probe.value("id")},
                          {"channelId", 9},
                          {"subscribers", 1},
                          {"reader", QJsonObject{{"state", "active"}}}})
              .toJson(QJsonDocument::Compact)));
      if (!WaitFor([&] { return !channel_diag->first.isEmpty(); }) ||
          !channel_diag->second.isEmpty() ||
          channel_diag->first.value("subscribers").toInt() != 1 ||
          channel_diag->first.value("reader").toObject().value("state") !=
              "active") {
        std::cerr << "Client did not ingest channel diagnostics\n";
        return 1;
      }

      const auto events = std::make_shared<QList<QJsonObject>>();
      client.setServiceCallEventsWanted(
          true, [events](const QJsonObject& event) { events->append(event); });
      if (!WaitFor([&] { return !service_call_event_subs.isEmpty(); }) ||
          service_call_event_subs.front().value("op").toString() !=
              "subscribeServiceCallEvents") {
        std::cerr << "Client did not subscribe to service-call events\n";
        return 1;
      }
      peer->sendTextMessage(QStringLiteral(
          R"({"op":"serviceCallEvent","serviceId":17,"callId":1,"outcome":"ok","queueMs":2,"executionMs":4})"));
      if (!WaitFor([&] { return !events->isEmpty(); }) ||
          events->front().value("outcome").toString() != "ok") {
        std::cerr << "Client did not route a service-call event\n";
        return 1;
      }
    }
    constexpr uint64_t remote_time = 1'783'123'456'987'654'321;
    QByteArray clock(9, '\0');
    clock[0] = 2;
    if (pass == 0) {
      peer->sendBinaryMessage(clock);
      if (!WaitFor([&] { return client.serverTimeNanoseconds() == 0; })) {
        std::cerr << "Zero is a valid remote simulation time\n";
        return 1;
      }
    }
    qToLittleEndian<uint64_t>(remote_time, clock.data() + 1);
    peer->sendBinaryMessage(clock);
    if (pass == 0 && !WaitFor([&] {
          return client.serverTimeNanoseconds() == remote_time;
        })) {
      return 1;
    }
    peer->sendBinaryMessage(QByteArray(1, '\x02'));
    QByteArray frame(13, '\0');
    frame[0] = 1;
    qToLittleEndian<uint32_t>(1, frame.data() + 1);
    frame.append("\0\xff", 2);
    data.clear();
    peer->sendBinaryMessage(frame);
    if (!WaitFor([&] { return data == std::string("\0\xff", 2); })) {
      std::cerr << "Client did not route the binary sample\n";
      return 1;
    }
    if (pass == 0 ? client.serverTimeNanoseconds() != remote_time
                  : client.serverTimeNanoseconds().has_value()) {
      std::cerr << "Malformed or unnegotiated clock frame changed the clock\n";
      return 1;
    }
    if (pass == 0) {
      request.clear();
      client.setWanted("/other", true);
      google::protobuf::FileDescriptorSet descriptors;
      auto* file = descriptors.add_file();
      file->set_name("bridge_protocol_test.proto");
      file->set_package("autoviz.test");
      file->set_syntax("proto3");
      auto* type = file->add_message_type();
      type->set_name("Alternative");
      auto* field = type->add_field();
      field->set_name("sequence");
      field->set_number(1);
      field->set_label(google::protobuf::FieldDescriptorProto::LABEL_OPTIONAL);
      field->set_type(google::protobuf::FieldDescriptorProto::TYPE_UINT32);
      const auto schema =
          QByteArray::fromStdString(descriptors.SerializeAsString());
      const QJsonObject channel{
          {"id", 10},
          {"topic", "/other"},
          {"encoding", "json"},
          {"schemaEncoding", "jsonschema"},
          {"schemaName", "autoviz.test.Alternative"},
          {"protobufSchema", QString::fromLatin1(schema.toBase64())}};
      peer->sendTextMessage(QString::fromUtf8(
          QJsonDocument(QJsonObject{{"op", "advertise"},
                                    {"channels", QJsonArray{channel}}})
              .toJson()));
      if (!WaitFor([&] { return !request.isEmpty(); })) return 1;
      const auto other = QJsonDocument::fromJson(request.toUtf8()).object();
      const auto entry =
          other.value("subscriptions").toArray().at(0).toObject();
      if (entry.value("channelId").toInt() != 10 ||
          entry.contains("latestOnly") ||
          entry.value("encoding").toString() != "protobuf") {
        std::cerr << "Client did not request Protobuf for the JSON channel\n";
        return 1;
      }
      const auto reply_to_subscription = [&](const QJsonObject& request,
                                             uint32_t id, bool ok) {
        QJsonObject result{{"subscriptionId", static_cast<qint64>(id)},
                           {"ok", ok}};
        if (!ok) result["message"] = "Topic unavailable";
        peer->sendTextMessage(QString::fromUtf8(
            QJsonDocument(QJsonObject{{"op", "subscribeResult"},
                                      {"id", request.value("id")},
                                      {"ok", ok},
                                      {"results", QJsonArray{result}}})
                .toJson()));
      };
      const auto rejected_id =
          static_cast<uint32_t>(entry.value("id").toInteger());
      if (!other.value("id").isString() || rejected_id == 0) return 1;
      reply_to_subscription(other, rejected_id, false);
      if (!WaitFor([&] {
            return client.latestSubscriptionError() ==
                   "/other: Topic unavailable";
          }))
        return 1;

      frame.resize(13);
      qToLittleEndian<uint32_t>(rejected_id, frame.data() + 1);
      const std::string encoded("\x08\x2a", 2);
      frame.append(encoded.data(), encoded.size());
      peer->sendBinaryMessage(frame);
      request.clear();
      client.setWanted("/other", true);
      if (!WaitFor([&] { return !request.isEmpty(); })) return 1;
      const auto retry = QJsonDocument::fromJson(request.toUtf8()).object();
      const auto retry_id = static_cast<uint32_t>(retry.value("subscriptions")
                                                      .toArray()
                                                      .at(0)
                                                      .toObject()
                                                      .value("id")
                                                      .toInteger());
      if (!retry_id || retry_id == rejected_id) return 1;
      reply_to_subscription(retry, retry_id, true);
      if (!WaitFor(
              [&] { return client.latestSubscriptionError().isEmpty(); }) ||
          !alternate_data.empty()) {
        std::cerr
            << "A rejected subscription must stop routing and allow a retry\n";
        return 1;
      }
      qToLittleEndian<uint32_t>(retry_id, frame.data() + 1);
      peer->sendBinaryMessage(frame);
      if (!WaitFor([&] { return alternate_data == encoded; })) return 1;
    }

    if (graph_subscriptions.size() != 1 || !client.canViewGraph() ||
        graph_subscriptions.front().value("delta").toBool() != (pass == 0) ||
        graph_subscriptions.front().value("resync").toBool()) {
      std::cerr
          << "Graph panels did not share or restore a single subscription\n";
      return 1;
    }
    if (pass == 0) client.removeGraphViewer();
    peer->sendTextMessage(QStringLiteral(
        R"({"op":"connectionGraphUpdate","snapshot":true,"revision":10,"nodes":["source","view","isolated"],"publishedTopics":[{"name":"/status","publisherIds":["source"]}],"subscribedTopics":[{"name":"/status","subscriberIds":["view"]}],"advertisedServices":[{"name":"check","providerIds":["source","isolated"]}],"calledServices":[{"name":"check","callerIds":["view"]},{"name":"missing","callerIds":["view"]}]})"));
    if (!WaitFor([&] { return !client.connectionGraph().isEmpty(); })) return 1;
    using namespace autoviz::integration;
    const auto graph = BuildTopologyGraph({}, &client);
    const auto count_edges = [&graph](GraphEdgeKind kind) {
      return std::count_if(
          graph.edges.begin(), graph.edges.end(),
          [kind](const auto& edge) { return edge.kind == kind; });
    };
    if (graph.vertices.size() != 6 ||
        count_edges(GraphEdgeKind::kPublish) != 1 ||
        count_edges(GraphEdgeKind::kSubscribe) != 1 ||
        count_edges(GraphEdgeKind::kServiceServer) != 2 ||
        count_edges(GraphEdgeKind::kServiceClient) != 2 ||
        graph_unsubscriptions != 0) {
      std::cerr << "Remote graph lost topology or duplicated service callers\n";
      return 1;
    }
    if (pass == 0) {
      peer->sendTextMessage(QStringLiteral(
          R"({"op":"connectionGraphUpdate","snapshot":false,"baseRevision":10,"revision":11,"nodes":["next"],"removedNodes":["isolated"],"publishedTopics":[{"name":"/status","publisherIds":[]},{"name":"/next","publisherIds":["next"]}],"removedServices":["check"],"calledServices":[{"name":"missing","callerIds":[]}]})"));
      if (!WaitFor([&] {
            return client.connectionGraph().value("revision").toInteger() == 11;
          }))
        return 1;
      const auto& merged = client.connectionGraph();
      if (merged.value("nodes").toArray() !=
              QJsonArray{"next", "source", "view"} ||
          merged.value("publishedTopics").toArray().size() != 1 ||
          merged.value("subscribedTopics").toArray().size() != 1 ||
          !merged.value("advertisedServices").toArray().isEmpty() ||
          merged.value("calledServices").toArray() !=
              QJsonArray{QJsonObject{{"name", "check"},
                                     {"callerIds", QJsonArray{"view"}}}}) {
        std::cerr << "Graph delta did not preserve independent relationships\n";
        return 1;
      }
      peer->sendTextMessage(QStringLiteral(
          R"({"op":"connectionGraphUpdate","snapshot":false,"baseRevision":11,"revision":12,"removedTopics":["/next","/status"]})"));
      if (!WaitFor([&] {
            return client.connectionGraph().value("revision").toInteger() == 12;
          }) ||
          !client.connectionGraph()
               .value("publishedTopics")
               .toArray()
               .isEmpty() ||
          !client.connectionGraph()
               .value("subscribedTopics")
               .toArray()
               .isEmpty()) {
        std::cerr << "Graph delta did not remove vanished topics\n";
        return 1;
      }
      for (int i = 0; i < 2; ++i) {
        peer->sendTextMessage(QStringLiteral(
            R"({"op":"connectionGraphUpdate","snapshot":false,"baseRevision":50,"revision":51,"nodes":["stale"]})"));
      }
      if (!WaitFor([&] { return graph_subscriptions.size() == 2; }) ||
          !graph_subscriptions.back().value("delta").toBool() ||
          !graph_subscriptions.back().value("resync").toBool() ||
          !client.connectionGraph().isEmpty()) {
        std::cerr << "Graph revision gap did not prompt one full resync\n";
        return 1;
      }
    }
    peer->sendTextMessage(QStringLiteral(
        R"({"op":"connectionGraphUpdate","snapshot":true,"revision":52,"nodes":["standalone"],"publishedTopics":[],"subscribedTopics":[],"advertisedServices":[],"calledServices":[]})"));
    if (!WaitFor([&] {
          return client.connectionGraph().value("nodes").toArray() ==
                 QJsonArray{"standalone"};
        })) {
      return 1;
    }
    const auto replaced = BuildTopologyGraph({}, &client);
    if (replaced.vertices.size() != 1 || !replaced.edges.empty() ||
        replaced.topology_hash == graph.topology_hash ||
        graph_subscriptions.size() != (pass == 0 ? 2 : 1))
      return 1;
    if (pass == 0) {
      peer->sendTextMessage(QStringLiteral(
          R"({"op":"connectionGraphUpdate","snapshot":false,"baseRevision":52,"revision":53,"nodes":["after-resync"]})"));
      if (!WaitFor([&] {
            return client.connectionGraph().value("nodes").toArray() ==
                   QJsonArray{"after-resync", "standalone"};
          })) {
        std::cerr << "Graph did not resume applying deltas after resync\n";
        return 1;
      }
    }
    if (pass == 1) {
      client.removeGraphViewer();
      if (!WaitFor([&] { return graph_unsubscriptions == 1; }) ||
          !client.connectionGraph().isEmpty()) {
        std::cerr
            << "Last graph panel did not release the graph subscription\n";
        return 1;
      }
    }

    if (pass == 0) {
      client.setParameterWatch("node/counter",
                               [updates](const QJsonObject& parameter) {
                                 updates->append(parameter);
                               });
    }
    if (!WaitFor([&] { return !watch_request.isEmpty(); }) ||
        watch_request.value("op").toString() != "subscribeParameterUpdates" ||
        watch_request.value("parameterNames").toArray() !=
            QJsonArray{"node/counter"}) {
      std::cerr << "Client did not establish or restore the parameter watch\n";
      return 1;
    }
    updates->clear();
    auto other = param;
    other["name"] = "node/other";
    peer->sendTextMessage(QString::fromUtf8(
        QJsonDocument(QJsonObject{{"op", "parameterValues"},
                                  {"parameters", QJsonArray{other, param}}})
            .toJson()));
    if (!WaitFor([&] { return !updates->isEmpty(); }) ||
        *updates != QList<QJsonObject>{param}) {
      std::cerr << "Client did not route only the watched parameter\n";
      return 1;
    }
    if (pass == 0) {
      watch_request = {};
      updates->clear();
      client.setParameterWatchAll([updates](const QJsonObject& parameter) {
        updates->append(parameter);
      });
      if (!WaitFor([&] { return !watch_request.isEmpty(); }) ||
          watch_request.value("op").toString() != "subscribeParameterUpdates" ||
          watch_request.value("parameterNames").toArray() != QJsonArray{}) {
        std::cerr << "Client did not watch every discovered parameter\n";
        return 1;
      }
      peer->sendTextMessage(QString::fromUtf8(
          QJsonDocument(QJsonObject{{"op", "parameterValues"},
                                    {"parameters", QJsonArray{other, param}}})
              .toJson()));
      if (!WaitFor([&] { return updates->size() == 2; }) ||
          *updates != QList<QJsonObject>{other, param}) {
        std::cerr << "Watch-all did not route every parameter update\n";
        return 1;
      }
      watch_request = {};
      client.setParameterWatch("node/counter",
                               [updates](const QJsonObject& parameter) {
                                 updates->append(parameter);
                               });
      if (!WaitFor([&] {
            return watch_request.value("op").toString() ==
                       "subscribeParameterUpdates" &&
                   watch_request.value("parameterNames").toArray() ==
                       QJsonArray{"node/counter"};
          })) {
        std::cerr << "Client did not restore the named parameter watch\n";
        return 1;
      }
      *updates = {param};
    }
    if (pass == 1) {
      watch_request = {};
      client.setParameterWatch({});
      if (!WaitFor([&] { return !watch_request.isEmpty(); }) ||
          watch_request.value("op").toString() !=
              "unsubscribeParameterUpdates" ||
          watch_request.value("parameterNames").toArray() !=
              QJsonArray{"node/counter"}) {
        std::cerr << "Client did not cancel the parameter watch\n";
        return 1;
      }
    }

    request.clear();
    QByteArray rpc;
    QObject::connect(peer.get(), &QWebSocket::binaryMessageReceived, &app,
                     [&](const QByteArray& message) { rpc = message; });
    auto publish = std::make_shared<std::pair<bool, std::string>>();
    const std::string payload =
        pass == 0 ? std::string(300 * 1024, '\xff') : std::string("\0\xff", 2);
    std::string schema;
    std::string message_type = "Request";
    if (pass == 0) {
      const auto encoded =
          autoviz::publish_panel::PublishMessageCodec::instance().encodeJson(
              "autoviz.test.Alternative", R"({"sequence":42})", true);
      if (!encoded.ok || encoded.payload != std::string("\x08\x2a", 2) ||
          encoded.descriptor_set.empty() ||
          encoded.schema_name != "autoviz.test.Alternative" ||
          !client.wantsPublicationSchema("/command") ||
          client.wantsPublicationSchema("other"))
        return 1;
      schema = encoded.descriptor_set;
      message_type = encoded.schema_name;
    }
    client.publishOnce(
        "/command", message_type, payload,
        [publish](auto error) { *publish = {true, std::move(error)}; }, schema);
    if (!WaitFor([&] { return !request.isEmpty(); })) return 1;
    const auto advertisement =
        QJsonDocument::fromJson(request.toUtf8()).object();
    const auto publish_id = advertisement.value("id");
    if (advertisement.value("op").toString() != "advertise" ||
        advertisement.value("topic").toString() != "/command" ||
        advertisement.value("schemaName").toString().toStdString() !=
            message_type ||
        !publish_id.isDouble() || publish->first)
      return 1;
    if (pass == 0) {
      const auto bytes = QByteArray::fromBase64(
          advertisement.value("schema").toString().toLatin1());
      if (advertisement.value("schemaEncoding").toString() != "protobuf" ||
          bytes.toStdString() != schema)
        return 1;
    } else if (advertisement.contains("schemaEncoding") ||
               advertisement.contains("schema")) {
      return 1;
    }
    const auto acknowledge = [&](const char* op, const QJsonValue& id) {
      peer->sendTextMessage(QString::fromUtf8(
          QJsonDocument(
              QJsonObject{
                  {"op", op}, {"id", id}, {"channelId", id}, {"ok", true}})
              .toJson(QJsonDocument::Compact)));
    };
    request.clear();
    acknowledge("clientAdvertiseResult", publish_id);
    const auto advertised_id = static_cast<uint32_t>(publish_id.toInteger());
    if (pass == 0) {
      if (!WaitFor([&] { return !rpc.isEmpty(); }) || rpc.size() < 9 ||
          rpc[0] != 3 ||
          qFromLittleEndian<uint32_t>(rpc.constData() + 1) != advertised_id ||
          qFromLittleEndian<uint32_t>(rpc.constData() + 5) != advertised_id ||
          rpc.mid(9) != QByteArray(payload.data(), payload.size()) ||
          !request.isEmpty() || publish->first) {
        std::cerr
            << "Large publication did not use the negotiated binary frame\n";
        return 1;
      }
      rpc.clear();
      request.clear();
      acknowledge("publishResult", publish_id);
      if (!WaitFor([&] { return publish->first && !request.isEmpty(); }) ||
          !publish->second.empty() ||
          QJsonDocument::fromJson(request.toUtf8())
                  .object()
                  .value("op")
                  .toString() != "unadvertise")
        return 1;
    } else {
      if (!WaitFor([&] {
            return !rpc.isEmpty() && publish->first && !request.isEmpty();
          }) ||
          rpc.size() < 5 || rpc[0] != 1 ||
          qFromLittleEndian<uint32_t>(rpc.constData() + 1) != advertised_id ||
          rpc.mid(5) != QByteArray(payload.data(), payload.size()) ||
          !publish->second.empty() ||
          QJsonDocument::fromJson(request.toUtf8())
                  .object()
                  .value("op")
                  .toString() != "unadvertise") {
        std::cerr << "Unacked publication did not use client opcode 0x01\n";
        return 1;
      }
    }

    request.clear();
    rpc.clear();
    *publish = {};
    if (pass == 0) {
      client.publishOnce(
          "/raw-bytes", "autolink.message.RawMessage", "raw-payload",
          [publish](auto error) { *publish = {true, std::move(error)}; });
      if (!WaitFor([&] { return !request.isEmpty(); })) return 1;
      const auto raw_advertise =
          QJsonDocument::fromJson(request.toUtf8()).object();
      const auto raw_id = raw_advertise.value("id");
      if (raw_advertise.value("op").toString() != "advertise" ||
          raw_advertise.value("encoding").toString() != "raw" ||
          raw_advertise.value("schemaName").toString() !=
              "autolink.message.RawMessage" ||
          raw_advertise.contains("schema") ||
          raw_advertise.contains("schemaEncoding")) {
        std::cerr << "Raw publication did not advertise encoding=raw\n";
        return 1;
      }
      request.clear();
      acknowledge("clientAdvertiseResult", raw_id);
      if (!WaitFor([&] { return !rpc.isEmpty(); }) || rpc[0] != 3 ||
          rpc.mid(9) != "raw-payload") {
        std::cerr << "Raw publication did not send the payload bytes\n";
        return 1;
      }
      rpc.clear();
      request.clear();
      acknowledge("publishResult", raw_id);
      if (!WaitFor([&] { return publish->first && !request.isEmpty(); }) ||
          !publish->second.empty())
        return 1;
    } else {
      client.publishOnce(
          "/raw-bytes", "autolink.message.RawMessage", "x",
          [publish](auto error) { *publish = {true, std::move(error)}; });
      if (!WaitFor([&] { return publish->first; }) || publish->second.empty()) {
        std::cerr << "Client did not reject raw publishing without capability\n";
        return 1;
      }
    }

    request.clear();
    const auto loop_error = std::make_shared<std::string>();
    const auto loop_id = client.startLoopPublisher(
        "/loop", message_type, "first",
        [loop_error](std::string error) { *loop_error = std::move(error); },
        schema, pass == 0 ? 125 : 0);
    if (!loop_id || !WaitFor([&] { return !request.isEmpty(); })) return 1;
    const auto loop_advertise =
        QJsonDocument::fromJson(request.toUtf8()).object();
    const QJsonValue loop_wire_id(static_cast<qint64>(loop_id));
    if (loop_advertise.value("op").toString() != "advertise" ||
        loop_advertise.value("channelId") != loop_wire_id)
      return 1;
    request.clear();
    if (pass == 0) {
      acknowledge("clientAdvertiseResult", loop_wire_id);
      if (!WaitFor([&] { return !rpc.isEmpty(); }) || rpc.size() < 13 ||
          rpc[0] != 4 ||
          qFromLittleEndian<uint32_t>(rpc.constData() + 1) != loop_id ||
          qFromLittleEndian<uint32_t>(rpc.constData() + 9) != 125 ||
          rpc.mid(13) != "first")
        return 1;
      rpc.clear();
      client.publishLoopSample(loop_id, "skipped");
      acknowledge("publishResult", loop_wire_id);
      QByteArray barrier(13, '\0');
      barrier[0] = 1;
      qToLittleEndian<uint32_t>(1, barrier.data() + 1);
      barrier.append("loop-ack");
      peer->sendBinaryMessage(barrier);
      if (!WaitFor([&] { return data == "loop-ack"; }) || !rpc.isEmpty() ||
          !request.isEmpty())
        return 1;

      client.publishLoopSample(loop_id, "second");
      if (!WaitFor([&] { return !rpc.isEmpty(); }) || rpc.size() < 13 ||
          qFromLittleEndian<uint32_t>(rpc.constData() + 1) != loop_id ||
          qFromLittleEndian<uint32_t>(rpc.constData() + 9) != 125 ||
          rpc.mid(13) != "second" || !request.isEmpty()) {
        std::cerr << "Loop publish did not reuse the acknowledged endpoint\n";
        return 1;
      }
      rpc.clear();
      const auto final_reply = std::make_shared<std::optional<std::string>>();
      client.finishLoopPublisher(loop_id, "final",
                                 [final_reply](std::string error) {
                                   *final_reply = std::move(error);
                                 });
      client.publishLoopSample(loop_id, "must be ignored");
      peer->sendTextMessage(QString::fromUtf8(
          QJsonDocument(QJsonObject{{"op", "status"},
                                    {"id", loop_wire_id},
                                    {"channelId", loop_wire_id},
                                    {"message", "Prior sample expired"}})
              .toJson()));
      if (!WaitFor([&] { return !rpc.isEmpty(); }) || rpc.size() < 13 ||
          rpc[0] != 4 ||
          qFromLittleEndian<uint32_t>(rpc.constData() + 1) != loop_id ||
          rpc.mid(13) != "final" || !request.isEmpty() || *final_reply) {
        std::cerr << "Final sample was lost after the previous sample failed\n";
        return 1;
      }
      rpc.clear();
      acknowledge("publishResult", loop_wire_id);
      if (!WaitFor([&] { return !request.isEmpty(); })) return 1;
      const auto stopped = QJsonDocument::fromJson(request.toUtf8()).object();
      if (stopped.value("op").toString() != "unadvertise" ||
          stopped.value("channelId") != loop_wire_id || !loop_error->empty() ||
          !final_reply->has_value() || !(**final_reply).empty())
        return 1;

      request.clear();
      const auto waiting = client.startLoopPublisher(
          "/loop", message_type, "must not be sent", [](auto) {}, schema, 125);
      if (!waiting || !WaitFor([&] { return !request.isEmpty(); })) return 1;
      request.clear();
      final_reply->reset();
      client.finishLoopPublisher(waiting, "finish before ready",
                                 [final_reply](std::string error) {
                                   *final_reply = std::move(error);
                                 });
      const QJsonValue waiting_id(static_cast<qint64>(waiting));
      acknowledge("clientAdvertiseResult", waiting_id);
      if (!WaitFor([&] { return !rpc.isEmpty(); }) || rpc.size() < 13 ||
          qFromLittleEndian<uint32_t>(rpc.constData() + 1) != waiting ||
          rpc.mid(13) != "finish before ready" || *final_reply) {
        std::cerr << "A final sample must replace the unsent initial sample\n";
        return 1;
      }
      rpc.clear();
      acknowledge("publishResult", waiting_id);
      if (!WaitFor(
              [&] { return final_reply->has_value() && !request.isEmpty(); }) ||
          !(**final_reply).empty())
        return 1;
    }

    peer->sendTextMessage(QStringLiteral(
        R"({"op":"advertiseServices","services":[{"id":17,"name":"convert","request":{"schemaName":"Request"},"response":{"schemaName":"Response"}}]})"));
    if (!WaitFor([&] { return client.services().size() == 1; }) ||
        client.services().front().response_type != "Response") {
      return 1;
    }
    auto reply = std::make_shared<std::pair<std::string, std::string>>();
    client.callService(
        "convert", "request",
        std::chrono::steady_clock::now() + std::chrono::seconds(3),
        [reply](auto bytes, auto error) {
          *reply = {std::move(bytes), std::move(error)};
        });
    if (!WaitFor([&] { return rpc.size() >= 21; }) || rpc[0] != 2 ||
        qFromLittleEndian<uint32_t>(rpc.constData() + 1) != 17 ||
        rpc.mid(13) != "protobufrequest") {
      return 1;
    }
    rpc[0] = 3;
    rpc.resize(21);
    rpc.append("response");
    peer->sendBinaryMessage(rpc);
    if (!WaitFor([&] { return reply->first == "response"; }) ||
        !reply->second.empty()) {
      return 1;
    }
    if (pass == 0) {
      request.clear();
      auto json_call = std::make_shared<std::pair<QJsonObject, QString>>();
      client.callServiceJson(
          "convert", QJsonObject{{"n", 1}},
          std::chrono::steady_clock::now() + std::chrono::seconds(3),
          [json_call](QJsonObject result, QString error) {
            *json_call = {std::move(result), std::move(error)};
          });
      if (!WaitFor([&] { return !request.isEmpty(); })) return 1;
      const auto json_req = QJsonDocument::fromJson(request.toUtf8()).object();
      if (json_req.value("op").toString() != "callService" ||
          json_req.value("service").toString() != "convert" ||
          json_req.value("encoding").toString() != "json" ||
          json_req.value("value").toObject() != QJsonObject{{"n", 1}} ||
          json_req.value("id").toString().isEmpty()) {
        std::cerr << "JSON service call request was malformed\n";
        return 1;
      }
      peer->sendTextMessage(QString::fromUtf8(
          QJsonDocument(
              QJsonObject{{"op", "serviceCallResponse"},
                          {"id", json_req.value("id")},
                          {"service", "convert"},
                          {"encoding", "json"},
                          {"value", QJsonObject{{"ok", true}}}})
              .toJson(QJsonDocument::Compact)));
      if (!WaitFor([&] { return !json_call->first.isEmpty(); }) ||
          !json_call->second.isEmpty() ||
          json_call->first.value("value").toObject() !=
              QJsonObject{{"ok", true}}) {
        std::cerr << "Client did not ingest the JSON service response\n";
        return 1;
      }
      request.clear();
      *json_call = {};
      client.callServiceJson(
          "missing", QJsonObject{{"n", 1}},
          std::chrono::steady_clock::now() + std::chrono::seconds(3),
          [json_call](QJsonObject result, QString error) {
            *json_call = {std::move(result), std::move(error)};
          });
      if (!WaitFor([&] { return !request.isEmpty(); })) return 1;
      const auto failed_req =
          QJsonDocument::fromJson(request.toUtf8()).object();
      peer->sendTextMessage(QString::fromUtf8(
          QJsonDocument(QJsonObject{{"op", "serviceCallFailure"},
                                    {"id", failed_req.value("id")},
                                    {"service", "missing"},
                                    {"message", "Service is not allowed"}})
              .toJson(QJsonDocument::Compact)));
      if (!WaitFor([&] { return !json_call->second.isEmpty(); }) ||
          json_call->second != "Service is not allowed") {
        std::cerr << "Client did not surface JSON service-call failure\n";
        return 1;
      }
    }
    if (pass == 0) {
      service_lists.clear();
      client.refreshServiceCatalog();
      if (!WaitFor([&] { return service_lists.size() == 1; }) ||
          service_lists.front().value("op").toString() != "listServices" ||
          service_lists.front().contains("afterServiceId")) {
        std::cerr << "Client did not restart the service catalog\n";
        return 1;
      }
      const auto page = [](const QJsonValue& id, qint64 service_id,
                           const char* name, const char* request_type,
                           const char* response_type, qint64 next) {
        QJsonObject service{
            {"id", service_id},
            {"name", name},
            {"request", QJsonObject{{"schemaName", request_type}}},
            {"response", QJsonObject{{"schemaName", response_type}}}};
        QJsonObject catalog{{"op", "serviceCatalog"},
                            {"id", id},
                            {"services", QJsonArray{service}}};
        if (next != 0) catalog["nextAfterServiceId"] = next;
        return catalog;
      };
      peer->sendTextMessage(QString::fromUtf8(
          QJsonDocument(page(service_lists.front().value("id"), 17, "convert",
                             "Request", "Response", 17))
              .toJson(QJsonDocument::Compact)));
      if (!WaitFor([&] { return service_lists.size() == 2; }) ||
          service_lists.back().value("afterServiceId").toInteger() != 17) {
        std::cerr << "Client did not continue the service catalog page\n";
        return 1;
      }
      peer->sendTextMessage(QString::fromUtf8(
          QJsonDocument(page(service_lists.back().value("id"), 18, "ping",
                             "Ping", "Pong", 0))
              .toJson(QJsonDocument::Compact)));
      if (!WaitFor([&] { return client.services().size() == 2; })) {
        std::cerr << "Client did not merge paged service catalogs\n";
        return 1;
      }
    }

    rpc.clear();
    client.callService(
        "convert", "pending",
        std::chrono::steady_clock::now() + std::chrono::seconds(3),
        [reply](auto bytes, auto error) {
          *reply = {std::move(bytes), std::move(error)};
        });
    if (!WaitFor([&] { return !rpc.isEmpty(); })) {
      return 1;
    }
    request.clear();
    auto observed = std::make_shared<QJsonObject>();
    client.readParameters([observed](auto result, auto error) {
      if (error.isEmpty()) *observed = result;
    });
    if (!WaitFor([&] { return !request.isEmpty(); })) return 1;
    auto read = QJsonDocument::fromJson(request.toUtf8()).object();
    if (read.value("op").toString() != "getParameters") return 1;
    peer->sendTextMessage(QString::fromUtf8(
        QJsonDocument(QJsonObject{{"op", "parameterValues"},
                                  {"id", read.value("id")},
                                  {"parameters", QJsonArray{param}},
                                  {"partial", false}})
            .toJson()));
    if (!WaitFor([&] { return !observed->isEmpty(); }) ||
        observed->value("parameters").toArray().at(0).toObject() != param ||
        updates->size() != 1)
      return 1;

    request.clear();
    auto named = std::make_shared<QJsonObject>();
    client.readParameters(
        [named](auto result, auto error) {
          if (error.isEmpty()) *named = result;
        },
        {"node/counter"});
    if (!WaitFor([&] { return !request.isEmpty(); })) return 1;
    const auto filtered = QJsonDocument::fromJson(request.toUtf8()).object();
    if (filtered.value("op").toString() != "getParameters" ||
        filtered.value("parameterNames").toArray() !=
            QJsonArray{"node/counter"}) {
      std::cerr << "Named parameter read did not send parameterNames\n";
      return 1;
    }
    peer->sendTextMessage(QString::fromUtf8(
        QJsonDocument(QJsonObject{{"op", "parameterValues"},
                                  {"id", filtered.value("id")},
                                  {"parameters", QJsonArray{param}},
                                  {"partial", false}})
            .toJson()));
    if (!WaitFor([&] { return !named->isEmpty(); }) ||
        named->value("parameters").toArray().at(0).toObject() != param)
      return 1;

    request.clear();
    client.writeParameter(param, [](auto, auto) {});
    if (!WaitFor([&] { return !request.isEmpty(); })) return 1;
    const auto write = QJsonDocument::fromJson(request.toUtf8()).object();
    if (write.value("op").toString() != "setParameters" ||
        write.value("parameters").toArray().at(0).toObject() != param)
      return 1;

    request.clear();
    const QJsonObject name_only{{"name", "node/counter"}};
    auto write_error = std::make_shared<QString>();
    client.writeParameter(name_only, [write_error](auto, auto error) {
      *write_error = std::move(error);
    });
    if (write_error->isEmpty()) {
      std::cerr << "A parameter write without a value must never delete it\n";
      return 1;
    }
    auto deletion = std::make_shared<std::pair<QJsonObject, QString>>();
    client.unsetParameter("node/counter", [deletion](auto result, auto error) {
      *deletion = {std::move(result), std::move(error)};
    });
    if (pass == 0) {
      if (!WaitFor([&] { return !request.isEmpty(); })) return 1;
      const auto req = QJsonDocument::fromJson(request.toUtf8()).object();
      if (req.value("op").toString() != "setParameters" ||
          req.value("parameters").toArray() != QJsonArray{name_only} ||
          req.value("id") == write.value("id") || !deletion->first.isEmpty()) {
        std::cerr << "Deletion must target exactly the confirmed parameter\n";
        return 1;
      }
      const QJsonArray results{
          QJsonObject{{"name", "node/counter"}, {"ok", true}}};
      peer->sendTextMessage(QString::fromUtf8(
          QJsonDocument(QJsonObject{{"op", "setParametersResult"},
                                    {"id", req.value("id")},
                                    {"results", results}})
              .toJson()));
      if (!WaitFor([&] { return !deletion->first.isEmpty(); }) ||
          !deletion->second.isEmpty() ||
          deletion->first.value("results").toArray() != results)
        return 1;
    } else if (deletion->second.isEmpty()) {
      std::cerr
          << "Client did not reject deletion on a server without support\n";
      return 1;
    }

    auto asset = std::make_shared<std::pair<QByteArray, QString>>();
    const auto fetch = [&](const QString& uri) {
      request.clear();
      client.fetchAsset(uri, [asset](QByteArray bytes, QString error) {
        *asset = {std::move(bytes), std::move(error)};
      });
      if (!WaitFor([&] { return !request.isEmpty(); })) return uint32_t{0};
      const auto req = QJsonDocument::fromJson(request.toUtf8()).object();
      if (req.value("op") != "fetchAsset" || req.value("uri") != uri ||
          req.value("encoding") != "binary") {
        return uint32_t{0};
      }
      return static_cast<uint32_t>(req.value("requestId").toInteger());
    };
    const auto asset_id = fetch("package://robot/mesh.bin");
    if (!asset_id) return 1;
    QByteArray asset_frame(10, '\0');
    asset_frame[0] = 4;
    qToLittleEndian<uint32_t>(asset_id, asset_frame.data() + 1);
    asset_frame.append("\0\xff", 2);
    peer->sendBinaryMessage(asset_frame);
    if (!WaitFor([&] { return asset->first == QByteArray("\0\xff", 2); }) ||
        !asset->second.isEmpty()) {
      std::cerr << "Client did not decode the binary resource response\n";
      return 1;
    }
    const auto denied_id = fetch("asset://denied.bin");
    if (!denied_id || denied_id == asset_id) return 1;
    asset_frame.resize(10);
    asset_frame[5] = 1;
    qToLittleEndian<uint32_t>(denied_id, asset_frame.data() + 1);
    qToLittleEndian<uint32_t>(6, asset_frame.data() + 6);
    asset_frame.append("denied");
    peer->sendBinaryMessage(asset_frame);
    if (!WaitFor([&] { return asset->second == "denied"; }) ||
        !asset->first.isEmpty()) {
      std::cerr << "Client did not report the remote resource failure\n";
      return 1;
    }
    const auto malformed_id = fetch("asset://malformed.bin");
    if (!malformed_id) return 1;
    qToLittleEndian<uint32_t>(malformed_id, asset_frame.data() + 1);
    qToLittleEndian<uint32_t>(7, asset_frame.data() + 6);
    peer->sendBinaryMessage(asset_frame);
    if (!WaitFor([&] {
          return asset->second == "Invalid Bridge resource response";
        }) ||
        !asset->first.isEmpty()) {
        std::cerr << "Client accepted an incomplete resource error frame\n";
        return 1;
      }
    if (pass == 0) {
      request.clear();
      auto probe = std::make_shared<std::pair<QJsonObject, QString>>();
      client.probeAsset("asset://large.bin",
                        [probe](QJsonObject values, QString error) {
                          *probe = {std::move(values), std::move(error)};
                        });
      if (!WaitFor([&] { return !request.isEmpty(); })) return 1;
      const auto meta_req = QJsonDocument::fromJson(request.toUtf8()).object();
      if (meta_req.value("op") != "fetchAsset" ||
          !meta_req.value("metadataOnly").toBool() ||
          meta_req.contains("offset") || meta_req.contains("length") ||
          meta_req.contains("requestId") ||
          meta_req.value("encoding").toString() == "binary") {
        std::cerr << "Asset metadata probe was malformed\n";
        return 1;
      }
      peer->sendTextMessage(QString::fromUtf8(
          QJsonDocument(QJsonObject{{"op", "fetchAssetResponse"},
                                    {"id", meta_req.value("id")},
                                    {"uri", "asset://large.bin"},
                                    {"ok", true},
                                    {"version", "version-one"},
                                    {"totalSize", 13}})
              .toJson(QJsonDocument::Compact)));
      if (!WaitFor([&] { return !probe->first.isEmpty(); }) ||
          !probe->second.isEmpty() ||
          probe->first.value("totalSize").toInteger() != 13) {
        std::cerr << "Client did not ingest asset metadata\n";
        return 1;
      }
      request.clear();
      auto json_asset = std::make_shared<std::pair<QByteArray, QString>>();
      client.fetchAssetJson(
          "package://robot/mesh.bin",
          [json_asset](QByteArray bytes, QString error) {
            *json_asset = {std::move(bytes), std::move(error)};
          });
      if (!WaitFor([&] { return !request.isEmpty(); })) return 1;
      const auto json_asset_req =
          QJsonDocument::fromJson(request.toUtf8()).object();
      if (json_asset_req.value("op") != "fetchAsset" ||
          json_asset_req.value("encoding") != "base64" ||
          json_asset_req.contains("requestId")) {
        std::cerr << "JSON asset fetch was malformed\n";
        return 1;
      }
      peer->sendTextMessage(QString::fromUtf8(
          QJsonDocument(
              QJsonObject{{"op", "fetchAssetResponse"},
                          {"id", json_asset_req.value("id")},
                          {"uri", "package://robot/mesh.bin"},
                          {"ok", true},
                          {"data", QString::fromLatin1(QByteArray("ok").toBase64())}})
              .toJson(QJsonDocument::Compact)));
      if (!WaitFor([&] { return json_asset->first == "ok"; }) ||
          !json_asset->second.isEmpty()) {
        std::cerr << "Client did not decode the JSON resource payload\n";
        return 1;
      }
    } else {
      auto probe_error = std::make_shared<QString>();
      client.probeAsset("asset://large.bin",
                        [probe_error](QJsonObject, QString error) {
                          *probe_error = std::move(error);
                        });
      if (!WaitFor([&] { return !probe_error->isEmpty(); })) {
        std::cerr << "Client did not reject metadata probes without capability\n";
        return 1;
      }
    }
    if (pass == 0) {
      const QTemporaryDir downloads;
      if (!downloads.isValid() ||
          !CheckDownload(client, *peer, request,
                         downloads.filePath("large.bin"), false) ||
          !CheckDownload(client, *peer, request,
                         downloads.filePath("changed.bin"), true) ||
          !CheckDownload(client, *peer, request,
                         downloads.filePath("large-rejected.bin"), false,
                         true)) {
        std::cerr
            << "Versioned resource download did not preserve file integrity\n";
        return 1;
      }
    }
    request.clear();
    const auto diagnostics =
        std::make_shared<std::pair<QJsonObject, QString>>();
    client.readDiagnostics([diagnostics](QJsonObject values, QString error) {
      *diagnostics = {std::move(values), std::move(error)};
    });
    if (pass == 0) {
      if (!WaitFor([&] { return !request.isEmpty(); })) return 1;
      const auto probe = QJsonDocument::fromJson(request.toUtf8()).object();
      const auto id = probe.value("id").toString();
      if (probe.value("op").toString() != "getDiagnostics" || id.isEmpty())
        return 1;
      const auto send_diagnostics = [&](const QString& reply_id,
                                        qint64 dropped) {
        peer->sendTextMessage(QString::fromUtf8(
            QJsonDocument(QJsonObject{{"op", "diagnostics"},
                                      {"id", reply_id},
                                      {"dataDropped", dropped},
                                      {"pendingAssetRequests", 2}})
                .toJson(QJsonDocument::Compact)));
      };
      send_diagnostics(id + "-unrelated", 99);
      send_diagnostics(id, 7);
      if (!WaitFor([&] { return !diagnostics->first.isEmpty(); }) ||
          !diagnostics->second.isEmpty() ||
          diagnostics->first.value("dataDropped").toInteger() != 7 ||
          diagnostics->first.value("pendingAssetRequests").toInteger() != 2) {
        std::cerr
            << "Client did not match the remote diagnostics to its request\n";
        return 1;
      }
    } else if (diagnostics->second.isEmpty()) {
      std::cerr << "Client did not report unavailable diagnostics\n";
      return 1;
    }
    if (!fetch("asset://pending.bin")) return 1;
    if (pass == 0) {
      peer->sendBinaryMessage(clock);
      if (!WaitFor(
              [&] { return client.serverTimeNanoseconds() == remote_time; }))
        return 1;
    }
    const auto session = client.sessionGeneration();
    peer->close();
    if (!WaitFor([&] {
          return client.channels().empty() && client.services().empty() &&
                 !client.sessionReady() && !client.canFetchAssets() &&
                 client.connectionGraph().isEmpty() &&
                 !client.serverTimeNanoseconds().has_value() &&
                 client.sessionGeneration() != session &&
                 !client.canUnsetParameters() &&
                 (pass == 0 ? loop_error->empty()
                            : *loop_error == "Bridge disconnected") &&
                 reply->second == "Bridge disconnected" &&
                 asset->second == "Bridge disconnected";
        })) {
      return 1;
    }
  }
  client.stop();
  return 0;
}
