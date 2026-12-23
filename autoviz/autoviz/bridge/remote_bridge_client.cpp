#include "autoviz/bridge/remote_bridge_client.hpp"

#include <google/protobuf/descriptor.pb.h>

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMap>
#include <QSaveFile>
#include <QSet>
#include <QtEndian>
#include <QtGlobal>
#if QT_VERSION >= QT_VERSION_CHECK(6, 4, 0)
#include <QWebSocketHandshakeOptions>
#endif
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "autolink/message/protobuf_factory.hpp"
#include "autolink/common/global_data.hpp"

namespace autoviz::bridge {
namespace {
const auto kProtocol = QStringLiteral("autolink.websocket.v1");
const auto kRawMessageType = std::string("autolink.message.RawMessage");
constexpr qint64 kMaxIncomingMessageBytes = 32 * 1024 * 1024;
constexpr qint64 kTopicHeaderBytes = 13;
constexpr qsizetype kMaxPublishText = 256 * 1024;
constexpr qsizetype kMaxPublishBuffer = 16 * 1024 * 1024;
constexpr qsizetype kAssetChunkBytes = 8 * 1024 * 1024;
constexpr qint64 kMaxAssetSize = 9'007'199'254'740'991;

uint32_t ReadId(const QJsonValue& value) {
  const auto number = value.toDouble(0);
  return number >= 1 && number <= std::numeric_limits<uint32_t>::max() &&
                 std::floor(number) == number
             ? static_cast<uint32_t>(number)
             : 0;
}

void Send(QWebSocket& socket, const QJsonObject& request) {
  socket.sendTextMessage(
      QString::fromUtf8(QJsonDocument(request).toJson(QJsonDocument::Compact)));
}

QJsonArray MergeNodes(const QJsonArray& current, const QJsonObject& update) {
  const auto removed = update.value("removedNodes").toArray();
  const auto added = update.value("nodes").toArray();
  if (removed.isEmpty() && added.isEmpty()) return current;
  QSet<QString> nodes;
  for (const auto value : current) nodes.insert(value.toString());
  for (const auto value : removed) nodes.remove(value.toString());
  for (const auto value : added) {
    if (value.isString()) nodes.insert(value.toString());
  }
  auto names = nodes.values();
  std::sort(names.begin(), names.end());
  QJsonArray merged;
  for (const auto& name : names) merged.append(name);
  return merged;
}

QJsonArray MergeGraphRows(const QJsonArray& current, const QJsonArray& changes,
                          const QJsonArray& removed, const char* endpoint_key) {
  if (changes.isEmpty() && removed.isEmpty()) return current;
  QMap<QString, QJsonObject> rows;
  for (const auto value : current) {
    const auto row = value.toObject();
    rows.insert(row.value("name").toString(), row);
  }
  for (const auto value : removed) rows.remove(value.toString());
  for (const auto value : changes) {
    const auto row = value.toObject();
    const auto name = row.value("name").toString();
    const auto endpoints = row.value(endpoint_key);
    if (name.isEmpty() || !endpoints.isArray()) continue;
    if (endpoints.toArray().isEmpty()) {
      rows.remove(name);
    } else {
      rows.insert(name, row);
    }
  }
  QJsonArray merged;
  for (const auto& row : rows) merged.append(row);
  return merged;
}

bool RegisterDescriptorSet(const QString& encoded) {
  const auto bytes =
      QByteArray::fromBase64(encoded.toLatin1(),
                             QByteArray::AbortOnBase64DecodingErrors);
  google::protobuf::FileDescriptorSet schema;
  if (!schema.ParseFromArray(bytes.constData(), bytes.size()) ||
      schema.file().empty()) {
    return false;
  }
  auto* factory = ::autolink::message::ProtobufFactory::Instance();
  bool registered = true;
  for (const auto& file : schema.file()) {
    if (!factory->RegisterMessage(file)) registered = false;
  }
  return registered;
}

void RegisterSchema(const QJsonObject& row) {
  if (row.value("schemaEncoding").toString() == "protobuf") {
    RegisterDescriptorSet(row.value("schema").toString());
  }
}
}  // namespace

struct RemoteBridgeClient::AssetDownload {
  AssetDownload(QString resource, const QString& path, DownloadReply completion)
      : uri(std::move(resource)), file(path), reply(std::move(completion)) {}

  QString uri;
  QString version;
  QSaveFile file;
  DownloadReply reply;
  qint64 offset = 0;
  qint64 total = 0;

  void finish(QString error) {
    if (error.isEmpty()) {
      if (!file.commit()) error = file.errorString();
    } else {
      file.cancelWriting();
    }
    reply(std::move(error));
  }
};

RemoteBridgeClient::RemoteBridgeClient(
    Receive receive, std::unordered_set<std::string> latest_topics)
    : receive_(std::move(receive)), latest_topics_(std::move(latest_topics)) {
  retry_.setSingleShot(true);
  retry_.setInterval(1000);
  socket_.setMaxAllowedIncomingMessageSize(kMaxIncomingMessageBytes);
  connect(&retry_, &QTimer::timeout, this, &RemoteBridgeClient::open);
  connect(&socket_, &QWebSocket::connected, this, [this] {
#if QT_VERSION >= QT_VERSION_CHECK(6, 4, 0)
    if (socket_.subprotocol() != kProtocol) {
      socket_.close(QWebSocketProtocol::CloseCodeProtocolError);
    }
#endif
  });
  connect(&socket_, &QWebSocket::stateChanged, this,
          [this](QAbstractSocket::SocketState state) {
            if (state == QAbstractSocket::UnconnectedState) {
              resetSession();
              if (running_) {
                retry_.start();
              }
            }
          });
  connect(&socket_, &QWebSocket::textMessageReceived, this,
          &RemoteBridgeClient::onText);
  connect(&socket_, &QWebSocket::binaryMessageReceived, this,
          &RemoteBridgeClient::onBinary);
}

RemoteBridgeClient::~RemoteBridgeClient() {
  disconnect(&socket_, nullptr, this, nullptr);
  stop();
}

void RemoteBridgeClient::start(const QUrl& url, const QByteArray& token) {
  stop();
  request_ = QNetworkRequest(url);
  if (!token.isEmpty()) {
    request_.setRawHeader("Authorization", "Bearer " + token);
  }
  running_ = true;
  open();
}

void RemoteBridgeClient::stop() {
  running_ = false;
  retry_.stop();
  socket_.abort();
  resetSession();
}

void RemoteBridgeClient::open() {
#if QT_VERSION >= QT_VERSION_CHECK(6, 4, 0)
  QWebSocketHandshakeOptions handshake;
  handshake.setSubprotocols({kProtocol});
  socket_.open(request_, handshake);
#else
  QNetworkRequest request = request_;
  request.setRawHeader("Sec-WebSocket-Protocol", kProtocol.toUtf8());
  socket_.open(request);
#endif
}

void RemoteBridgeClient::resetSession() {
  ++session_generation_;
  ready_ = false;
  session_id_.clear();
  can_publish_ = false;
  can_publish_ack_ = false;
  can_publish_deadline_ = false;
  can_publish_schema_ = false;
  can_publish_raw_ = false;
  can_subscribe_latest_ = false;
  can_subscribe_protobuf_ = false;
  can_limit_payload_ = false;
  can_rate_limit_ = false;
  can_update_limits_ = false;
  can_call_services_ = false;
  can_service_call_events_ = false;
  can_read_parameters_ = false;
  can_write_parameters_ = false;
  can_unset_parameters_ = false;
  can_watch_parameters_ = false;
  can_read_diagnostics_ = false;
  can_read_time_ = false;
  server_clock_.reset();
  can_fetch_assets_ = false;
  can_download_ranges_ = false;
  can_fetch_metadata_ = false;
  can_view_graph_ = false;
  can_page_graph_ = false;
  graph_delta_ = false;
  graph_paged_ = false;
  graph_resync_pending_ = false;
  graph_page_pending_ = false;
  connection_graph_ = {};
  graph_building_ = {};
  graph_page_sections_.clear();
  graph_page_section_ = 0;
  graph_page_after_ = {};
  graph_page_revision_ = -1;
  service_catalog_pending_ = false;
  next_subscription_ = 1;
  subscribed_.clear();
  protobuf_alternatives_.clear();
  routes_.clear();
  failed_subscription_channel_ = 0;
  subscription_error_.clear();
  {
    std::lock_guard<std::mutex> lock(catalog_mutex_);
    catalog_.clear();
    services_.clear();
  }
  auto calls = std::move(pending_calls_);
  pending_calls_.clear();
  for (auto& [_, call] : calls) {
    call.reply({}, "Bridge disconnected");
  }
  auto publishes = std::move(pending_publishes_);
  pending_publishes_.clear();
  for (auto& [_, publish] : publishes) {
    publish.timer->stop();
    publish.timer->deleteLater();
    publish.reply(publish.sent ? "Bridge disconnected; delivery unknown"
                               : "Bridge disconnected");
  }
  auto control = std::move(pending_control_);
  pending_control_.clear();
  for (auto& pending : control) {
    pending.second({}, tr("Bridge disconnected"));
  }
  auto assets = std::move(pending_assets_);
  pending_assets_.clear();
  for (auto& reply : assets) {
    reply({}, tr("Bridge disconnected"));
  }
}

std::vector<RemoteBridgeClient::Channel> RemoteBridgeClient::channels() const {
  std::lock_guard<std::mutex> lock(catalog_mutex_);
  std::vector<Channel> result;
  result.reserve(catalog_.size());
  for (const auto& [_, channel] : catalog_) {
    result.push_back(channel);
  }
  return result;
}

std::vector<RemoteBridgeClient::Service> RemoteBridgeClient::services() const {
  std::lock_guard<std::mutex> lock(catalog_mutex_);
  std::vector<Service> result;
  result.reserve(services_.size());
  for (const auto& [_, service] : services_) {
    result.push_back(service);
  }
  return result;
}

void RemoteBridgeClient::callService(
    std::string name, std::string payload,
    std::chrono::steady_clock::time_point deadline, Reply reply) {
  QMetaObject::invokeMethod(
      this,
      [this, name = std::move(name), payload = std::move(payload), deadline,
       reply = std::move(reply)]() mutable {
        const auto remaining = deadline - std::chrono::steady_clock::now();
        if (remaining <= std::chrono::steady_clock::duration::zero()) {
          reply({}, "Bridge service call timed out");
          return;
        }
        uint32_t service = 0;
        {
          std::lock_guard<std::mutex> lock(catalog_mutex_);
          for (const auto& [id, entry] : services_) {
            if (entry.name == name) {
              service = id;
              break;
            }
          }
        }
        if (!ready_ || !service || pending_calls_.size() >= 64 ||
            next_call_ == 0) {
          reply({}, "Bridge service is unavailable or busy");
          return;
        }
        constexpr auto encoding = "protobuf";
        constexpr qsizetype encoding_size = 8;
        constexpr qsizetype header_size = 13;
        if (payload.size() > 16 * 1024 * 1024 - header_size - encoding_size) {
          reply({}, "Bridge service request exceeds 16 MiB");
          return;
        }
        const auto id = next_call_++;
        QByteArray frame(header_size, '\0');
        frame[0] = 2;
        qToLittleEndian<uint32_t>(service, frame.data() + 1);
        qToLittleEndian<uint32_t>(id, frame.data() + 5);
        qToLittleEndian<uint32_t>(encoding_size, frame.data() + 9);
        frame.append(encoding, encoding_size);
        frame.append(payload.data(), payload.size());
        pending_calls_.emplace(id, PendingCall{service, std::move(reply)});
        QTimer::singleShot(
            std::chrono::ceil<std::chrono::milliseconds>(remaining), this,
            [this, id, service] {
              finishCall(id, service, {}, "Bridge service call timed out");
            });
        if (socket_.sendBinaryMessage(frame) != frame.size()) {
          finishCall(id, service, {}, "Failed to send Bridge service request");
        }
      },
      Qt::QueuedConnection);
}

void RemoteBridgeClient::callServiceJson(
    std::string name, QJsonValue value,
    std::chrono::steady_clock::time_point deadline, ControlReply reply) {
  QMetaObject::invokeMethod(
      this,
      [this, name = std::move(name), value = std::move(value), deadline,
       reply = std::move(reply)]() mutable {
        const auto remaining = deadline - std::chrono::steady_clock::now();
        if (remaining <= std::chrono::steady_clock::duration::zero()) {
          reply({}, tr("Bridge service call timed out"));
          return;
        }
        if (!ready_ || !can_call_services_ || name.empty() ||
            value.isUndefined() || value.isNull()) {
          reply({}, tr("Bridge service is unavailable or busy"));
          return;
        }
        requestControl({{"op", "callService"},
                        {"service", QString::fromStdString(name)},
                        {"encoding", "json"},
                        {"value", value}},
                       "serviceCallResponse", std::move(reply));
      },
      Qt::QueuedConnection);
}

void RemoteBridgeClient::finishCall(uint32_t call, uint32_t service,
                                    std::string payload, std::string error) {
  const auto pending = pending_calls_.find(call);
  if (pending == pending_calls_.end() || pending->second.service != service) {
    return;
  }
  auto reply = std::move(pending->second.reply);
  pending_calls_.erase(pending);
  reply(std::move(payload), std::move(error));
}

bool RemoteBridgeClient::wantsPublicationSchema(const std::string& topic) const {
  if (!can_publish_schema_) return false;
  const auto name = ::autolink::common::GlobalData::CanonicalChannelName(topic);
  std::lock_guard<std::mutex> lock(catalog_mutex_);
  return std::none_of(catalog_.begin(), catalog_.end(), [&](const auto& channel) {
    return channel.second.topic == name;
  });
}

void RemoteBridgeClient::publishOnce(std::string topic, std::string type,
                                     std::string payload, PublishReply reply,
                                     std::string descriptor_set) {
  startPublish(std::move(topic), std::move(type), std::move(payload),
               std::move(reply), std::move(descriptor_set), false, 0);
}

uint32_t RemoteBridgeClient::startLoopPublisher(std::string topic,
                                                std::string type,
                                                std::string payload,
                                                PublishReply reply,
                                                std::string descriptor_set,
                                                uint32_t max_queue_ms) {
  return startPublish(std::move(topic), std::move(type), std::move(payload),
                      std::move(reply), std::move(descriptor_set), true,
                      max_queue_ms);
}

QByteArray RemoteBridgeClient::makePublishRequest(
    uint32_t id, const std::string& payload, uint32_t max_queue_ms) const {
  const qsizetype binary_header =
      can_publish_ack_ ? (max_queue_ms ? 13 : 9) : 5;
  if (payload.size() > static_cast<size_t>(kMaxPublishBuffer - binary_header)) {
    return {};
  }
  QByteArray request;
  request.reserve(binary_header + static_cast<qsizetype>(payload.size()));
  request.resize(binary_header);
  if (can_publish_ack_) {
    request[0] = max_queue_ms ? 4 : 3;
    qToLittleEndian<uint32_t>(id, request.data() + 1);
    qToLittleEndian<uint32_t>(id, request.data() + 5);
    if (max_queue_ms) {
      qToLittleEndian<uint32_t>(max_queue_ms, request.data() + 9);
    }
  } else {
    request[0] = 1;
    qToLittleEndian<uint32_t>(id, request.data() + 1);
  }
  request.append(payload.data(), payload.size());
  return request;
}

uint32_t RemoteBridgeClient::startPublish(std::string topic, std::string type,
                                          std::string payload,
                                          PublishReply reply,
                                          std::string descriptor_set,
                                          bool loop, uint32_t max_queue_ms) {
  if (!ready_ || !can_publish_ || pending_publishes_.size() >= 8 ||
      next_publish_ == 0) {
    reply("Bridge publishing is unavailable or busy");
    return 0;
  }
  if (topic.empty() || type.empty()) {
    reply("Bridge publishing requires a topic and message type");
    return 0;
  }
  if (max_queue_ms && (!can_publish_deadline_ || max_queue_ms > 3000)) {
    reply("Bridge publication queue deadline is unavailable or invalid");
    return 0;
  }
  const bool raw = type == kRawMessageType;
  if (raw && !can_publish_raw_) {
    reply("Bridge raw publishing is unavailable");
    return 0;
  }
  if (raw && !descriptor_set.empty()) {
    reply("Raw publishing does not accept a schema");
    return 0;
  }
  const auto id = next_publish_++;
  const auto wire_id = static_cast<qint64>(id);
  auto request = makePublishRequest(id, payload, max_queue_ms);
  if (request.isEmpty()) {
    reply("Bridge publication exceeds the negotiated request size limit");
    return 0;
  }
  QJsonObject announcement{{"op", "advertise"},
                           {"id", wire_id},
                           {"channelId", wire_id},
                           {"topic", QString::fromStdString(topic)},
                           {"schemaName", QString::fromStdString(type)},
                           {"encoding", raw ? "raw" : "protobuf"}};
  if (!raw && can_publish_schema_ && !descriptor_set.empty()) {
    if (descriptor_set.size() > 64 * 1024) {
      reply("Bridge publication descriptor exceeds 64 KiB");
      return 0;
    }
    announcement["schemaEncoding"] = "protobuf";
    announcement["schema"] = QString::fromLatin1(
        QByteArray::fromStdString(descriptor_set).toBase64());
  }
  const auto advertise =
      QJsonDocument(announcement).toJson(QJsonDocument::Compact);
  if (advertise.size() > kMaxPublishText) {
    reply("Bridge publication advertisement exceeds 256 KiB after encoding");
    return 0;
  }
  const auto request_size = request.size();
  if (request_size > availablePublishBytes()) {
    reply("Bridge publish buffer is busy");
    return 0;
  }
  auto* timer = new QTimer(this);
  timer->setSingleShot(true);
  connect(timer, &QTimer::timeout, this, [this, id] {
    const auto pending = pending_publishes_.find(id);
    if (pending != pending_publishes_.end()) {
      finishPublish(id, pending->second.sent
                            ? "Bridge publish timed out; delivery unknown"
                            : "Bridge advertisement timed out");
    }
  });
  pending_publishes_.emplace(
      id, PendingPublish{std::move(request), request_size, std::move(reply),
                         false, false, loop, timer, max_queue_ms});
  timer->start(7000);
  if (socket_.sendTextMessage(QString::fromUtf8(advertise)) <= 0) {
    finishPublish(id, "Failed to send Bridge advertisement");
    return 0;
  }
  return id;
}

qsizetype RemoteBridgeClient::availablePublishBytes() const {
  auto available = kMaxPublishBuffer;
  for (const auto& [_, pending] : pending_publishes_) {
    available -= pending.request_size;
  }
  return available;
}

void RemoteBridgeClient::sendPublication(uint32_t id) {
  auto& pending = pending_publishes_.at(id);
  pending.sent = true;
  auto request = std::exchange(pending.publish_request, QByteArray{});
  if (can_publish_ack_) {
    pending.timer->start(7000);
    if (socket_.sendBinaryMessage(request) != request.size()) {
      finishPublish(id, "Failed to send Bridge publication");
    }
    return;
  }
  if (socket_.sendBinaryMessage(request) != request.size()) {
    finishPublish(id, "Failed to send Bridge publication");
    return;
  }
  if (pending.loop && !pending.closing) {
    pending.sent = false;
    pending.request_size = 0;
    pending.timer->stop();
    return;
  }
  finishPublish(id, {});
}

void RemoteBridgeClient::publishLoopSample(uint32_t id,
                                           const std::string& payload) {
  const auto found = pending_publishes_.find(id);
  if (found == pending_publishes_.end() || !found->second.loop ||
      !found->second.advertised || found->second.sent || found->second.closing) {
    return;
  }
  auto request = makePublishRequest(id, payload, found->second.max_queue_ms);
  if (request.isEmpty()) {
    finishPublish(
        id, "Bridge publication exceeds the negotiated request size limit");
    return;
  }
  if (request.size() > availablePublishBytes()) return;
  found->second.request_size = request.size();
  found->second.publish_request = std::move(request);
  sendPublication(id);
}

void RemoteBridgeClient::finishLoopPublisher(uint32_t id,
                                            const std::string& final_payload,
                                            PublishReply reply) {
  const auto found = pending_publishes_.find(id);
  if (found == pending_publishes_.end() || !found->second.loop ||
      found->second.closing) {
    reply("Bridge loop publisher is unavailable or already finishing");
    return;
  }
  auto& publisher = found->second;
  auto request = makePublishRequest(id, final_payload, publisher.max_queue_ms);
  publisher.reply = std::move(reply);
  if (request.isEmpty()) {
    finishPublish(id, "Final Bridge publication exceeds the request size limit");
    return;
  }
  const auto in_flight = publisher.sent ? publisher.request_size : 0;
  if (request.size() > availablePublishBytes() + publisher.request_size -
                           in_flight) {
    finishPublish(id, "Bridge publish buffer is busy");
    return;
  }
  publisher.closing = true;
  publisher.request_size = in_flight + request.size();
  publisher.publish_request = std::move(request);
  if (publisher.advertised && !publisher.sent) sendPublication(id);
}

void RemoteBridgeClient::stopLoopPublisher(uint32_t id) {
  const auto found = pending_publishes_.find(id);
  if (found == pending_publishes_.end() || !found->second.loop) return;
  found->second.reply = {};
  finishPublish(id, {});
}

void RemoteBridgeClient::finishPublish(uint32_t id, std::string error) {
  const auto pending = pending_publishes_.find(id);
  if (pending == pending_publishes_.end()) {
    return;
  }
  pending->second.timer->stop();
  pending->second.timer->deleteLater();
  auto reply = std::move(pending->second.reply);
  pending_publishes_.erase(pending);
  if (ready_) {
    Send(socket_,
         {{"op", "unadvertise"}, {"channelId", static_cast<qint64>(id)}});
  }
  if (reply) reply(std::move(error));
}

void RemoteBridgeClient::setWanted(std::string topic, bool wanted) {
  QMetaObject::invokeMethod(
      this,
      [this, topic = std::move(topic), wanted] {
        if (wanted) {
          wanted_.insert(topic);
        } else {
          wanted_.erase(topic);
        }
        std::vector<uint32_t> matches;
        {
          std::lock_guard<std::mutex> lock(catalog_mutex_);
          for (const auto& [id, channel] : catalog_) {
            if (channel.topic == topic) {
              matches.push_back(id);
            }
          }
        }
        for (const auto id : matches) {
          if (wanted) {
            subscribe(id, topic);
          } else {
            removeSubscription(id);
          }
        }
      },
      Qt::QueuedConnection);
}

void RemoteBridgeClient::subscribe(uint32_t id, const std::string& topic) {
  if (!ready_ || subscribed_.count(id) || next_subscription_ == 0) {
    return;
  }
  const auto subscription = next_subscription_++;
  subscribed_.emplace(id, subscription);
  routes_.emplace(subscription, Route{id, topic});
  QJsonObject entry{{"id", static_cast<qint64>(subscription)},
                    {"channelId", static_cast<qint64>(id)}};
  if (can_subscribe_latest_ && latest_topics_.count(topic)) {
    entry["latestOnly"] = true;
  }
  if (protobuf_alternatives_.count(id)) {
    entry["encoding"] = "protobuf";
  }
  if (can_limit_payload_) {
    entry["maxPayloadBytes"] = kMaxIncomingMessageBytes - kTopicHeaderBytes;
  }
  if (can_rate_limit_) {
    const auto interval = min_interval_ms_.find(topic);
    if (interval != min_interval_ms_.end() && interval->second > 0) {
      entry["minIntervalMs"] = static_cast<qint64>(interval->second);
    }
  }
  Send(socket_, {{"op", "subscribe"},
                 {"id", QStringLiteral("subscribe-") +
                            QString::number(subscription)},
                 {"subscriptions", QJsonArray{entry}}});
}

void RemoteBridgeClient::removeSubscription(uint32_t id) {
  clearSubscriptionError(id);
  const auto found = subscribed_.find(id);
  if (found == subscribed_.end()) {
    return;
  }
  const auto subscription = found->second;
  routes_.erase(subscription);
  subscribed_.erase(found);
  Send(socket_,
       {{"op", "unsubscribe"},
        {"id", QStringLiteral("subscribe-") + QString::number(subscription)},
        {"subscriptionIds", QJsonArray{static_cast<qint64>(subscription)}}});
}

void RemoteBridgeClient::clearSubscriptionError(uint32_t channel) {
  if (failed_subscription_channel_ == channel) {
    failed_subscription_channel_ = 0;
    subscription_error_.clear();
  }
}

void RemoteBridgeClient::handleSubscriptionReply(const QJsonObject& message) {
  const auto request_id = message.value("id").toString();
  const auto prefix = QStringLiteral("subscribe-");
  if (!request_id.startsWith(prefix)) return;
  bool numeric = false;
  const auto subscription = request_id.mid(prefix.size()).toUInt(&numeric);
  if (!numeric) return;
  const auto route = routes_.find(subscription);
  if (route == routes_.end()) return;

  const auto channel = route->second.channel;
  QString error;
  const auto op = message.value("op").toString();
  if (op == "unsubscribeResult") {
    return;
  }
  if (op == "subscribeResult") {
    const auto results = message.value("results").toArray();
    if (results.size() != 1) return;
    const auto result = results.at(0).toObject();
    if (ReadId(result.value("subscriptionId")) != subscription) return;
    if (result.value("ok").toBool()) {
      clearSubscriptionError(channel);
      return;
    }
    error = result.value("message").toString();
  } else {
    error = message.value("message").toString();
  }
  if (error.isEmpty()) error = tr("Bridge refused the subscription");
  failed_subscription_channel_ = channel;
  subscription_error_ =
      tr("%1: %2").arg(QString::fromStdString(route->second.topic), error.left(1024));
  subscribed_.erase(channel);
  routes_.erase(route);
}

void RemoteBridgeClient::readParameters(ParameterReply reply,
                                        const QStringList& names) {
  if (!can_read_parameters_) {
    reply({}, tr("Bridge parameter reading is unavailable"));
    return;
  }
  QJsonObject request{{"op", "getParameters"}};
  if (!names.isEmpty()) {
    if (names.size() > 64) {
      reply({}, tr("Too many parameters in one request"));
      return;
    }
    QJsonArray listed;
    for (const auto& name : names) listed.append(name);
    request["parameterNames"] = listed;
  }
  requestControl(std::move(request), "parameterValues", std::move(reply));
}

void RemoteBridgeClient::writeParameter(QJsonObject parameter,
                                        ParameterReply reply) {
  if (!can_write_parameters_) {
    reply({}, tr("Bridge parameter writing is unavailable"));
    return;
  }
  const auto value = parameter.value("value");
  if (value.isUndefined() || value.isNull()) {
    reply({}, tr("A Bridge parameter update requires a value"));
    return;
  }
  requestControl(
      {{"op", "setParameters"}, {"parameters", QJsonArray{parameter}}},
      "setParametersResult", std::move(reply));
}

void RemoteBridgeClient::unsetParameter(const QString& name,
                                       ParameterReply reply) {
  if (!can_unset_parameters_) {
    reply({}, tr("Bridge parameter deletion is unavailable"));
    return;
  }
  if (name.isEmpty()) {
    reply({}, tr("Select a Bridge parameter to delete"));
    return;
  }
  requestControl({{"op", "setParameters"},
                     {"parameters", QJsonArray{QJsonObject{{"name", name}}}}},
                    "setParametersResult", std::move(reply));
}

void RemoteBridgeClient::setParameterWatch(QString name,
                                           ParameterUpdate update) {
  parameter_update_ = std::move(update);
  const bool was_all = std::exchange(watch_all_parameters_, false);
  if (!was_all && watched_parameter_ == name) {
    return;
  }
  const auto previous = std::exchange(watched_parameter_, std::move(name));
  if (!can_watch_parameters_) {
    return;
  }
  if (was_all) {
    Send(socket_, {{"op", "unsubscribeParameterUpdates"},
                   {"parameterNames", QJsonArray{}}});
  } else if (!previous.isEmpty()) {
    Send(socket_, {{"op", "unsubscribeParameterUpdates"},
                   {"parameterNames", QJsonArray{previous}}});
  }
  if (!watched_parameter_.isEmpty()) {
    Send(socket_, {{"op", "subscribeParameterUpdates"},
                   {"parameterNames", QJsonArray{watched_parameter_}}});
  }
}

void RemoteBridgeClient::setParameterWatchAll(ParameterUpdate update) {
  parameter_update_ = std::move(update);
  if (watch_all_parameters_) {
    return;
  }
  const auto previous = std::exchange(watched_parameter_, QString{});
  watch_all_parameters_ = true;
  if (!can_watch_parameters_) {
    return;
  }
  if (!previous.isEmpty()) {
    Send(socket_, {{"op", "unsubscribeParameterUpdates"},
                   {"parameterNames", QJsonArray{previous}}});
  }
  Send(socket_, {{"op", "subscribeParameterUpdates"},
                 {"parameterNames", QJsonArray{}}});
}

std::optional<uint64_t> RemoteBridgeClient::serverTimeNanoseconds() const {
  if (!server_clock_ ||
      std::chrono::steady_clock::now() - server_clock_->received >=
          std::chrono::seconds(2)) {
    return std::nullopt;
  }
  return server_clock_->timestamp_ns;
}

void RemoteBridgeClient::readDiagnostics(ControlReply reply) {
  if (!can_read_diagnostics_) {
    reply({}, tr("Bridge diagnostics are unavailable"));
    return;
  }
  requestControl({{"op", "getDiagnostics"}}, "diagnostics", std::move(reply));
}

void RemoteBridgeClient::readChannelDiagnostics(uint32_t channel_id,
                                                ControlReply reply) {
  if (!can_read_diagnostics_) {
    reply({}, tr("Bridge diagnostics are unavailable"));
    return;
  }
  if (channel_id == 0) {
    reply({}, tr("Unknown Bridge channel"));
    return;
  }
  requestControl({{"op", "getChannelDiagnostics"},
                  {"channelId", static_cast<qint64>(channel_id)}},
                 "channelDiagnostics", std::move(reply));
}

void RemoteBridgeClient::refreshServiceCatalog() {
  QMetaObject::invokeMethod(
      this,
      [this] {
        if (!ready_ || !can_call_services_ || service_catalog_pending_) {
          return;
        }
        requestServiceCatalog(0);
      },
      Qt::QueuedConnection);
}

void RemoteBridgeClient::ingestAdvertisedService(const QJsonObject& row) {
  const auto id = ReadId(row.value("id"));
  const auto request = row.value("request").toObject();
  const auto response = row.value("response").toObject();
  Service service{row.value("name").toString().toStdString(),
                  request.value("schemaName").toString().toStdString(),
                  response.value("schemaName").toString().toStdString()};
  if (!id || service.name.empty() || service.request_type.empty() ||
      service.response_type.empty()) {
    return;
  }
  RegisterSchema(request);
  RegisterSchema(response);
  std::lock_guard<std::mutex> lock(catalog_mutex_);
  services_.insert_or_assign(id, std::move(service));
}

void RemoteBridgeClient::requestServiceCatalog(uint32_t after_service_id) {
  service_catalog_pending_ = true;
  if (after_service_id == 0) {
    std::lock_guard<std::mutex> lock(catalog_mutex_);
    services_.clear();
  }
  QJsonObject request{{"op", "listServices"}};
  if (after_service_id != 0) {
    request["afterServiceId"] = static_cast<qint64>(after_service_id);
  }
  requestControl(std::move(request), "serviceCatalog",
                 [this](QJsonObject catalog, QString error) {
                   service_catalog_pending_ = false;
                   if (!error.isEmpty() || !ready_) {
                     return;
                   }
                   for (const auto value :
                        catalog.value("services").toArray()) {
                     ingestAdvertisedService(value.toObject());
                   }
                   const auto next = ReadId(catalog.value("nextAfterServiceId"));
                   if (next != 0) {
                     requestServiceCatalog(next);
                   }
                 });
}

void RemoteBridgeClient::setMinIntervalMs(std::string topic,
                                          uint32_t milliseconds) {
  QMetaObject::invokeMethod(
      this,
      [this, topic = std::move(topic), milliseconds] {
        if (milliseconds > 60000) {
          return;
        }
        if (milliseconds == 0) {
          min_interval_ms_.erase(topic);
        } else {
          min_interval_ms_[topic] = milliseconds;
        }
        if (!ready_ || !can_rate_limit_ || !can_update_limits_) {
          return;
        }
        std::vector<std::pair<uint32_t, uint32_t>> matches;
        {
          std::lock_guard<std::mutex> lock(catalog_mutex_);
          for (const auto& [channel, entry] : catalog_) {
            if (entry.topic != topic) {
              continue;
            }
            const auto found = subscribed_.find(channel);
            if (found != subscribed_.end()) {
              matches.emplace_back(channel, found->second);
            }
          }
        }
        for (const auto& [channel, subscription] : matches) {
          updateSubscriptionLimits(channel, subscription, topic);
        }
      },
      Qt::QueuedConnection);
}

void RemoteBridgeClient::updateSubscriptionLimits(uint32_t channel,
                                                  uint32_t subscription,
                                                  const std::string& topic) {
  QJsonObject entry{{"id", static_cast<qint64>(subscription)},
                    {"channelId", static_cast<qint64>(channel)}};
  const auto interval = min_interval_ms_.find(topic);
  entry["minIntervalMs"] = interval == min_interval_ms_.end()
                               ? 0
                               : static_cast<qint64>(interval->second);
  Send(socket_, {{"op", "subscribe"},
                 {"subscriptions", QJsonArray{entry}}});
}

void RemoteBridgeClient::setServiceCallEventsWanted(bool wanted,
                                                    ServiceCallEvent on_event) {
  QMetaObject::invokeMethod(
      this,
      [this, wanted, on_event = std::move(on_event)]() mutable {
        service_call_event_ = std::move(on_event);
        if (service_call_events_wanted_ == wanted) {
          return;
        }
        service_call_events_wanted_ = wanted;
        if (!ready_ || !can_service_call_events_) {
          return;
        }
        Send(socket_,
             {{"op", wanted ? "subscribeServiceCallEvents"
                            : "unsubscribeServiceCallEvents"}});
      },
      Qt::QueuedConnection);
}

void RemoteBridgeClient::requestControl(QJsonObject request, QString expected,
                                        ControlReply reply) {
  if (pending_control_.size() >= 8) {
    reply({}, tr("Bridge control requests are busy"));
    return;
  }
  const auto id =
      QStringLiteral("control-") +
      QString::number(static_cast<qulonglong>(next_control_request_++));
  request["id"] = id;
  const auto wire = QJsonDocument(request).toJson(QJsonDocument::Compact);
  if (wire.size() > 256 * 1024) {
    reply({}, tr("Bridge control request exceeds 256 KiB"));
    return;
  }
  pending_control_.insert(id, {std::move(expected), std::move(reply)});
  QTimer::singleShot(5500, this, [this, id] {
    auto pending = pending_control_.take(id);
    if (pending.second) {
      pending.second({}, tr("Bridge control request timed out"));
    }
  });
  if (socket_.sendTextMessage(QString::fromUtf8(wire)) <= 0) {
    auto pending = pending_control_.take(id);
    if (pending.second) {
      pending.second({}, tr("Failed to send Bridge control request"));
    }
  }
}

bool RemoteBridgeClient::handleControlReply(const QJsonObject& message) {
  const auto id = message.value("id").toString();
  if (!id.startsWith(QStringLiteral("control-"))) {
    return false;
  }
  const auto pending = pending_control_.constFind(id);
  const auto op = message.value("op").toString();
  const bool service_failure =
      pending != pending_control_.cend() &&
      pending->first == QLatin1String("serviceCallResponse") &&
      op == QLatin1String("serviceCallFailure");
  if (pending != pending_control_.cend() &&
      (op == pending->first || op == "status" || service_failure)) {
    auto callback = pending_control_.take(id).second;
    auto error = message.value("message").toString();
    const bool failed = op == "status" || service_failure;
    if (failed && error.isEmpty()) {
      error = tr("Bridge control request failed");
    }
    callback(message, failed ? error : QString{});
  }
  return true;
}

QString RemoteBridgeClient::assetError(const QString& uri) const {
  if (!can_fetch_assets_) {
    return tr("Bridge resource access is unavailable");
  }
  if ((!uri.startsWith("asset://") && !uri.startsWith("package://")) ||
      uri.size() > 4096) {
    return tr("Enter an asset:// or package:// resource URI");
  }
  return {};
}

void RemoteBridgeClient::fetchAsset(const QString& uri, AssetReply reply) {
  const auto error = assetError(uri);
  if (!error.isEmpty()) {
    reply({}, error);
    return;
  }
  requestAssetBytes({{"op", "fetchAsset"}, {"uri", uri}}, std::move(reply));
}

void RemoteBridgeClient::fetchAssetJson(const QString& uri, AssetReply reply) {
  const auto error = assetError(uri);
  if (!error.isEmpty()) {
    reply({}, error);
    return;
  }
  requestControl(
      {{"op", "fetchAsset"}, {"uri", uri}, {"encoding", "base64"}},
      "fetchAssetResponse",
      [reply = std::move(reply)](QJsonObject response, QString error) {
        if (error.isEmpty() && !response.value("ok").toBool()) {
          error = response.value("message").toString();
          if (error.isEmpty()) error = tr("Bridge refused the resource");
        }
        QByteArray bytes;
        if (error.isEmpty()) {
          bytes = QByteArray::fromBase64(
              response.value("data").toString().toLatin1());
        }
        reply(std::move(bytes), std::move(error));
      });
}

void RemoteBridgeClient::probeAsset(const QString& uri, ControlReply reply) {
  if (!can_fetch_metadata_) {
    reply({}, tr("Bridge resource metadata is unavailable"));
    return;
  }
  const auto error = assetError(uri);
  if (!error.isEmpty()) {
    reply({}, error);
    return;
  }
  requestControl(
      {{"op", "fetchAsset"}, {"uri", uri}, {"metadataOnly", true}},
      "fetchAssetResponse",
      [reply = std::move(reply)](QJsonObject response, QString error) {
        if (error.isEmpty() && !response.value("ok").toBool()) {
          error = response.value("message").toString();
          if (error.isEmpty()) error = tr("Bridge refused the resource");
        }
        reply(std::move(response), std::move(error));
      });
}

void RemoteBridgeClient::requestAssetBytes(QJsonObject request, AssetReply reply) {
  if (pending_assets_.size() >= 4) {
    reply({}, tr("Bridge resource requests are busy"));
    return;
  }
  auto id = next_asset_id_++;
  if (id == 0) {
    id = next_asset_id_++;
  }
  request["encoding"] = "binary";
  request["requestId"] = static_cast<qint64>(id);
  pending_assets_.insert(id, std::move(reply));
  QTimer::singleShot(10000, this, [this, id] {
    finishAsset(id, {}, tr("Bridge resource request timed out"));
  });
  if (socket_.sendTextMessage(QString::fromUtf8(
          QJsonDocument(request).toJson(QJsonDocument::Compact))) <= 0) {
    finishAsset(id, {}, tr("Failed to send Bridge resource request"));
  }
}

void RemoteBridgeClient::downloadAsset(const QString& uri, const QString& path,
                                       DownloadReply reply, qint64 max_bytes) {
  const auto error = assetError(uri);
  if (!error.isEmpty()) {
    reply(error);
    return;
  }
  auto download = std::make_shared<AssetDownload>(uri, path, std::move(reply));
  if (!download->file.open(QIODevice::WriteOnly)) {
    download->reply(download->file.errorString());
    return;
  }
  if (!can_download_ranges_) {
    fetchAsset(uri, [download, max_bytes](QByteArray bytes, QString error) {
      if (error.isEmpty() && max_bytes >= 0 && bytes.size() > max_bytes) {
        error = tr("Bridge resource exceeds the download size limit");
      }
      if (error.isEmpty() && download->file.write(bytes) != bytes.size()) {
        error = download->file.errorString();
      }
      download->finish(std::move(error));
    });
    return;
  }
  // Only the JSON response exposes the asset's size and version.
  QJsonObject probe{{"op", "fetchAsset"}, {"uri", uri}};
  if (can_fetch_metadata_) {
    probe["metadataOnly"] = true;
  } else {
    probe["offset"] = 0;
    probe["length"] = 1;
  }
  requestControl(
      std::move(probe), "fetchAssetResponse",
      [this, download, max_bytes](QJsonObject response, QString error) {
        if (!error.isEmpty() || !response.value("ok").toBool()) {
          if (error.isEmpty()) error = response.value("message").toString();
          download->finish(error.isEmpty() ? tr("Bridge refused the resource")
                                           : error);
          return;
        }
        download->version = response.value("version").toString();
        download->total = response.value("totalSize").toInteger(-1);
        if (response.value("uri").toString() != download->uri ||
            (!can_fetch_metadata_ &&
             response.value("offset").toInteger(-1) != 0) ||
            download->total < 0 || download->total > kMaxAssetSize ||
            download->version.isEmpty() || download->version.size() > 256) {
          download->finish(tr("Invalid Bridge resource metadata"));
          return;
        }
        if (max_bytes >= 0 && download->total > max_bytes) {
          download->finish(tr("Bridge resource exceeds the download size limit"));
          return;
        }
        downloadNextChunk(download);
      });
}

void RemoteBridgeClient::downloadNextChunk(
    std::shared_ptr<AssetDownload> download) {
  if (download->offset == download->total) {
    download->finish({});
    return;
  }
  const auto count =
      std::min<qint64>(kAssetChunkBytes, download->total - download->offset);
  requestAssetBytes(
      {{"op", "fetchAsset"},
       {"uri", download->uri},
       {"offset", download->offset},
       {"length", count},
       {"ifVersion", download->version}},
      [this, download, count](QByteArray bytes, QString error) {
        if (error.isEmpty() && bytes.size() != count) {
          error = tr("Bridge resource segment has an unexpected length");
        }
        if (error.isEmpty() && download->file.write(bytes) != count) {
          error = download->file.errorString();
        }
        if (!error.isEmpty()) {
          download->finish(std::move(error));
          return;
        }
        download->offset += count;
        downloadNextChunk(download);
      });
}

void RemoteBridgeClient::finishAsset(uint32_t id, QByteArray bytes,
                                     QString error) {
  auto reply = pending_assets_.take(id);
  if (reply) {
    reply(std::move(bytes), std::move(error));
  }
}

void RemoteBridgeClient::handleAssetFrame(const QByteArray& frame) {
  constexpr qsizetype kHeaderSize = 10;
  if (frame.size() < 5) return;
  const auto id = qFromLittleEndian<uint32_t>(frame.constData() + 1);
  if (!pending_assets_.contains(id)) return;
  if (frame.size() >= kHeaderSize) {
    const auto status = frame[5];
    const auto length = qFromLittleEndian<uint32_t>(frame.constData() + 6);
    const auto payload_size = frame.size() - kHeaderSize;
    if (status == 0 && length == 0 && payload_size <= kAssetChunkBytes) {
      finishAsset(id, frame.mid(kHeaderSize), {});
      return;
    }
    if (status == 1 && length > 0 && length == payload_size && length <= 4096) {
      finishAsset(id, {}, QString::fromUtf8(frame.constData() + kHeaderSize,
                                             length));
      return;
    }
  }
  finishAsset(id, {}, tr("Invalid Bridge resource response"));
}

void RemoteBridgeClient::addGraphViewer() {
  if (++graph_viewers_ == 1 && can_view_graph_) {
    subscribeGraph();
  }
}

void RemoteBridgeClient::removeGraphViewer() {
  if (graph_viewers_ == 0 || --graph_viewers_ != 0) {
    return;
  }
  connection_graph_ = {};
  graph_resync_pending_ = false;
  if (can_view_graph_) {
    Send(socket_, {{"op", "unsubscribeConnectionGraph"}});
  }
}

void RemoteBridgeClient::subscribeGraph(bool resync) {
  QJsonObject request{{"op", "subscribeConnectionGraph"}};
  if (graph_paged_) {
    request["paged"] = true;
  } else if (graph_delta_) {
    request["delta"] = true;
  }
  if (resync) request["resync"] = true;
  Send(socket_, request);
  if (graph_paged_) {
    startPagedGraph();
  }
}

void RemoteBridgeClient::handleGraphUpdate(const QJsonObject& update) {
  if (update.value("snapshot").toBool(true)) {
    if (!graph_delta_ || update.value("revision").toInteger(-1) >= 0) {
      connection_graph_ = update;
      graph_resync_pending_ = false;
      return;
    }
  }
  if (!graph_delta_ || graph_resync_pending_) return;

  const auto base = update.value("baseRevision").toInteger(-1);
  const auto revision = update.value("revision").toInteger(-1);
  if (base < 0 || revision <= 0 || revision - 1 != base ||
      connection_graph_.value("revision").toInteger(-1) != base) {
    connection_graph_ = {};
    graph_resync_pending_ = true;
    subscribeGraph(true);
    return;
  }

  const auto apply_rows = [&](const char* field, const char* endpoint_key,
                              const QJsonArray& removed) {
    connection_graph_[field] = MergeGraphRows(
        connection_graph_.value(field).toArray(), update.value(field).toArray(),
        removed, endpoint_key);
  };
  connection_graph_["nodes"] = MergeNodes(
      connection_graph_.value("nodes").toArray(), update);
  const auto topics = update.value("removedTopics").toArray();
  apply_rows("publishedTopics", "publisherIds", topics);
  apply_rows("subscribedTopics", "subscriberIds", topics);
  apply_rows("advertisedServices", "providerIds",
             update.value("removedServices").toArray());
  // A provider can disappear while clients still call the same service.
  apply_rows("calledServices", "callerIds", {});
  connection_graph_["revision"] = revision;
}

void RemoteBridgeClient::startPagedGraph() {
  graph_building_ = QJsonObject{
      {"snapshot", true},
      {"nodes", QJsonArray{}},
      {"publishedTopics", QJsonArray{}},
      {"subscribedTopics", QJsonArray{}},
      {"advertisedServices", QJsonArray{}},
      {"calledServices", QJsonArray{}},
  };
  graph_page_sections_ = QStringList{
      QStringLiteral("nodes"), QStringLiteral("publishedTopics"),
      QStringLiteral("subscribedTopics"), QStringLiteral("advertisedServices"),
      QStringLiteral("calledServices")};
  graph_page_section_ = 0;
  graph_page_after_ = {};
  graph_page_revision_ = -1;
  requestGraphPage();
}

void RemoteBridgeClient::requestGraphPage() {
  if (!ready_ || !graph_paged_ || graph_viewers_ == 0 ||
      graph_page_section_ >= graph_page_sections_.size() ||
      graph_page_pending_) {
    return;
  }
  graph_page_pending_ = true;
  QJsonObject request{{"op", "getConnectionGraph"},
                      {"section", graph_page_sections_.at(graph_page_section_)}};
  if (graph_page_revision_ >= 0) {
    request["revision"] = graph_page_revision_;
  }
  if (!graph_page_after_.isEmpty()) {
    request["after"] = graph_page_after_;
  }
  requestControl(std::move(request), "connectionGraphPage",
                 [this](QJsonObject page, QString error) {
                   graph_page_pending_ = false;
                   if (!ready_ || !graph_paged_ || graph_viewers_ == 0) {
                     return;
                   }
                   if (!error.isEmpty()) {
                     connection_graph_ = {};
                     graph_resync_pending_ = true;
                     QTimer::singleShot(250, this, [this] {
                       if (ready_ && graph_paged_ && graph_viewers_ != 0) {
                         startPagedGraph();
                       }
                     });
                     return;
                   }
                   applyGraphPage(page);
                 });
}

void RemoteBridgeClient::applyGraphPage(const QJsonObject& page) {
  const auto section = page.value("section").toString();
  if (section != graph_page_sections_.value(graph_page_section_)) {
    return;
  }
  const auto revision = page.value("revision").toInteger(-1);
  if (graph_page_revision_ >= 0 && revision != graph_page_revision_) {
    startPagedGraph();
    return;
  }
  graph_page_revision_ = revision;
  const auto rows = page.value("rows").toArray();
  if (section == QLatin1String("nodes")) {
    auto nodes = graph_building_.value("nodes").toArray();
    for (const auto value : rows) {
      const auto row = value.toArray();
      if (!row.isEmpty()) {
        nodes.append(row.at(0).toString());
      }
    }
    graph_building_["nodes"] = nodes;
  } else {
    const char* endpoint_key =
        section == QLatin1String("publishedTopics")     ? "publisherIds"
        : section == QLatin1String("subscribedTopics")  ? "subscriberIds"
        : section == QLatin1String("advertisedServices") ? "providerIds"
                                                        : "callerIds";
    QMap<QString, QJsonArray> ids;
    for (const auto value : graph_building_.value(section).toArray()) {
      const auto row = value.toObject();
      ids.insert(row.value("name").toString(),
                 row.value(endpoint_key).toArray());
    }
    for (const auto value : rows) {
      const auto row = value.toArray();
      if (row.size() < 2) {
        continue;
      }
      ids[row.at(0).toString()].append(row.at(1).toString());
    }
    QJsonArray out;
    for (auto it = ids.cbegin(); it != ids.cend(); ++it) {
      out.append(QJsonObject{{"name", it.key()}, {endpoint_key, it.value()}});
    }
    graph_building_[section] = out;
  }
  graph_page_after_ = page.value("nextAfter").toArray();
  if (graph_page_after_.isEmpty()) {
    ++graph_page_section_;
  }
  if (graph_page_section_ >= graph_page_sections_.size()) {
    graph_building_["revision"] = graph_page_revision_;
    connection_graph_ = graph_building_;
    graph_resync_pending_ = false;
    return;
  }
  requestGraphPage();
}

void RemoteBridgeClient::onText(const QString& text) {
#if QT_VERSION >= QT_VERSION_CHECK(6, 4, 0)
  if (!running_ || socket_.subprotocol() != kProtocol) {
    return;
  }
#else
  if (!running_) {
    return;
  }
#endif
  const auto message = QJsonDocument::fromJson(text.toUtf8()).object();
  const auto op = message.value("op").toString();
  if (op == "serverInfo") {
    ready_ = true;
    session_id_ = message.value("sessionId").toString();
    const auto capabilities = message.value("capabilities").toArray();
    can_publish_ = capabilities.contains("clientPublish");
    can_publish_ack_ = can_publish_ && capabilities.contains("clientPublishAck");
    can_publish_deadline_ =
        can_publish_ack_ && capabilities.contains("clientPublishDeadline");
    can_publish_schema_ = can_publish_ && capabilities.contains("clientPublishSchema");
    can_publish_raw_ = can_publish_ && capabilities.contains("clientPublishRaw");
    can_subscribe_latest_ = capabilities.contains("subscriptionLatestOnly");
    can_subscribe_protobuf_ = capabilities.contains("subscriptionProtobuf");
    can_limit_payload_ = capabilities.contains("subscriptionMaxPayload");
    can_rate_limit_ = capabilities.contains("subscriptionRateLimit");
    can_update_limits_ = can_rate_limit_ &&
                         capabilities.contains("subscriptionUpdateLimits");
    can_call_services_ = capabilities.contains("services");
    can_service_call_events_ = can_call_services_ &&
                               capabilities.contains("serviceCallEvents");
    can_read_parameters_ = capabilities.contains("parameters");
    can_write_parameters_ = capabilities.contains("parameterWrite");
    can_unset_parameters_ =
        can_write_parameters_ && capabilities.contains("parameterUnset");
    can_watch_parameters_ = capabilities.contains("parametersSubscribe");
    can_read_diagnostics_ = capabilities.contains("diagnostics");
    can_read_time_ = capabilities.contains("time");
    can_fetch_assets_ = capabilities.contains("assets");
    can_download_ranges_ = can_fetch_assets_ &&
                           capabilities.contains("assetRanges") &&
                           capabilities.contains("assetVersions");
    can_fetch_metadata_ = can_fetch_assets_ &&
                          capabilities.contains("assetMetadata");
    can_view_graph_ = capabilities.contains("connectionGraph");
    can_page_graph_ = can_view_graph_ &&
                      capabilities.contains("connectionGraphPages");
    graph_delta_ = can_view_graph_ &&
                   capabilities.contains("connectionGraphDelta") &&
                   capabilities.contains("connectionGraphResync");
    graph_paged_ = can_page_graph_ && !graph_delta_;
    if (can_view_graph_ && graph_viewers_ != 0) {
      subscribeGraph();
    }
    if (can_watch_parameters_ && watch_all_parameters_) {
      Send(socket_, {{"op", "subscribeParameterUpdates"},
                     {"parameterNames", QJsonArray{}}});
    } else if (can_watch_parameters_ && !watched_parameter_.isEmpty()) {
      Send(socket_, {{"op", "subscribeParameterUpdates"},
                     {"parameterNames", QJsonArray{watched_parameter_}}});
    }
    if (can_service_call_events_ && service_call_events_wanted_) {
      Send(socket_, {{"op", "subscribeServiceCallEvents"}});
    }
    if (can_call_services_) {
      requestServiceCatalog(0);
    }
    return;
  }
  if (!ready_ || handleControlReply(message)) {
    return;
  }
  if (op == "connectionGraphUpdate" && can_view_graph_ && graph_viewers_ != 0 &&
      !graph_paged_) {
    handleGraphUpdate(message);
  } else if (op == "status" && can_page_graph_ && graph_viewers_ != 0 &&
             !graph_paged_ &&
             message.value("message")
                 .toString()
                 .contains(QLatin1String("Connection graph snapshot exceeds"))) {
    graph_paged_ = true;
    graph_delta_ = false;
    subscribeGraph(true);
  } else if (op == "serviceCallEvent" && service_call_event_) {
    service_call_event_(message);
  } else if (op == "parameterValues" && !message.contains("id")) {
    for (const auto value : message.value("parameters").toArray()) {
      const auto parameter = value.toObject();
      const auto name = parameter.value("name").toString();
      if (!parameter_update_ || name.isEmpty()) continue;
      if (watch_all_parameters_ || name == watched_parameter_) {
        auto update = parameter_update_;
        update(parameter);
      }
    }
  } else if (op == "advertise") {
    for (const auto value : message.value("channels").toArray()) {
      const auto row = value.toObject();
      const auto id = ReadId(row.value("id"));
      const auto encoding = row.value("encoding").toString();
      Channel channel{row.value("topic").toString().toStdString(),
                      row.value("schemaName").toString().toStdString(), id};
      if (!id || channel.topic.empty()) {
        continue;
      }
      const bool alternate = encoding == "json" && can_subscribe_protobuf_;
      if (alternate) {
        if (channel.type.empty() ||
            !RegisterDescriptorSet(row.value("protobufSchema").toString()) ||
            !::autolink::message::ProtobufFactory::Instance()
                 ->FindMessageTypeByName(channel.type)) {
          continue;
        }
      } else if (encoding == "protobuf" || encoding == "raw") {
        RegisterSchema(row);
      } else {
        continue;
      }
      {
        std::lock_guard<std::mutex> lock(catalog_mutex_);
        if (!catalog_.emplace(id, channel).second) {
          continue;
        }
      }
      if (alternate) protobuf_alternatives_.insert(id);
      if (wanted_.count(channel.topic)) {
        subscribe(id, channel.topic);
      }
    }
  } else if (op == "unadvertise") {
    std::lock_guard<std::mutex> lock(catalog_mutex_);
    for (const auto value : message.value("channelIds").toArray()) {
      const auto id = ReadId(value);
      clearSubscriptionError(id);
      protobuf_alternatives_.erase(id);
      if (const auto found = subscribed_.find(id); found != subscribed_.end()) {
        routes_.erase(found->second);
        subscribed_.erase(found);
      }
      catalog_.erase(id);
    }
  } else if (op == "advertiseServices") {
    for (const auto value : message.value("services").toArray()) {
      ingestAdvertisedService(value.toObject());
    }
  } else if (op == "unadvertiseServices") {
    std::lock_guard<std::mutex> lock(catalog_mutex_);
    for (const auto value : message.value("serviceIds").toArray()) {
      services_.erase(ReadId(value));
    }
  } else if (op == "serviceCallFailure") {
    auto error = message.value("message").toString().toStdString();
    if (error.empty()) {
      error = "Bridge service call failed";
    }
    finishCall(ReadId(message.value("callId")),
               ReadId(message.value("serviceId")), {}, std::move(error));
  } else if (op == "subscribeResult" || op == "unsubscribeResult" ||
             (op == "status" && message.value("id").isString())) {
    handleSubscriptionReply(message);
  } else if (op == "clientAdvertiseResult" || op == "clientUnadvertiseResult" ||
             op == "publishResult" || op == "status") {
    const auto id = ReadId(message.value("id"));
    const auto pending = pending_publishes_.find(id);
    if (pending == pending_publishes_.end()) {
      return;
    }
    auto& publisher = pending->second;
    const bool failed = op == "status" || !message.value("ok").toBool();
    const bool result = op == "publishResult" && publisher.sent &&
                        ReadId(message.value("channelId")) == id;
    const bool can_finish = publisher.closing && publisher.sent &&
                            !publisher.publish_request.isEmpty();
    const bool prior_sample_failed =
        failed && (op == "status" || op == "publishResult");
    if (can_finish && (prior_sample_failed || result)) {
      // The earlier sample has a terminal reply. Send the final sample next.
      publisher.request_size = publisher.publish_request.size();
      sendPublication(id);
    } else if (failed) {
      const auto error = message.value("message").toString();
      finishPublish(
          id, error.isEmpty() ? "Bridge publish failed" : error.toStdString());
    } else if (op == "clientAdvertiseResult" && !publisher.advertised &&
               ReadId(message.value("channelId")) == id) {
      publisher.advertised = true;
      sendPublication(id);
    } else if (result) {
      if (publisher.loop && !publisher.closing) {
        publisher.sent = false;
        publisher.request_size = 0;
        publisher.timer->stop();
      } else {
        finishPublish(id, {});
      }
    }
  }
}

void RemoteBridgeClient::onBinary(const QByteArray& frame) {
  constexpr qsizetype kHeaderSize = 13;
  if (!ready_ || frame.isEmpty()) {
    return;
  }
  if (frame[0] == 4) {
    handleAssetFrame(frame);
    return;
  }
  if (frame[0] == 2) {
    if (can_read_time_ && frame.size() == 9) {
      server_clock_ = ClockSample{
          qFromLittleEndian<uint64_t>(frame.constData() + 1),
          std::chrono::steady_clock::now()};
    }
    return;
  }
  if (frame.size() < kHeaderSize) {
    return;
  }
  if (frame[0] == 3) {
    const auto service = qFromLittleEndian<uint32_t>(frame.constData() + 1);
    const auto call = qFromLittleEndian<uint32_t>(frame.constData() + 5);
    const auto length = qFromLittleEndian<uint32_t>(frame.constData() + 9);
    if (length != 8 || frame.size() < kHeaderSize + length ||
        frame.mid(kHeaderSize, length) != "protobuf") {
      finishCall(call, service, {}, "Invalid Bridge service response encoding");
    } else {
      finishCall(call, service, frame.mid(kHeaderSize + length).toStdString(),
                 {});
    }
    return;
  }
  if (frame[0] != 1) {
    return;
  }
  const auto route =
      routes_.find(qFromLittleEndian<uint32_t>(frame.constData() + 1));
  if (route != routes_.end()) {
    receive_(route->second.topic,
             std::string(frame.constData() + kHeaderSize,
                         frame.size() - kHeaderSize));
  }
}

}  // namespace autoviz::bridge
