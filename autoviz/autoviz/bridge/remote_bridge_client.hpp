#pragma once

#include <QHash>
#include <QJsonArray>
#include <QJsonObject>
#include <QJsonValue>
#include <QNetworkRequest>
#include <QStringList>
#include <QTimer>
#include <QUrl>
#include <QWebSocket>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace autoviz::bridge {

class RemoteBridgeClient : public QObject {
 public:
  struct Channel {
    std::string topic;
    std::string type;
    uint32_t id = 0;
  };
  struct Service {
    std::string name;
    std::string request_type;
    std::string response_type;
  };
  using Receive = std::function<void(const std::string&, const std::string&)>;
  using Reply = std::function<void(std::string payload, std::string error)>;
  using PublishReply = std::function<void(std::string error)>;
  using ControlReply = std::function<void(QJsonObject, QString error)>;
  using ParameterReply = ControlReply;
  using ParameterUpdate = std::function<void(const QJsonObject&)>;
  using ServiceCallEvent = std::function<void(const QJsonObject&)>;
  using AssetReply = std::function<void(QByteArray, QString error)>;
  using DownloadReply = std::function<void(QString error)>;

  explicit RemoteBridgeClient(
      Receive receive, std::unordered_set<std::string> latest_topics = {});
  ~RemoteBridgeClient() override;
  void start(const QUrl& url, const QByteArray& token);
  void stop();
  void setWanted(std::string topic, bool wanted);
  std::vector<Channel> channels() const;
  std::vector<Service> services() const;
  void callService(std::string name, std::string payload,
                   std::chrono::steady_clock::time_point deadline, Reply reply);
  void callServiceJson(std::string name, QJsonValue value,
                       std::chrono::steady_clock::time_point deadline,
                       ControlReply reply);
  void publishOnce(std::string topic, std::string type, std::string payload,
                   PublishReply reply, std::string descriptor_set = {});
  uint32_t startLoopPublisher(std::string topic, std::string type,
                              std::string payload, PublishReply on_error,
                              std::string descriptor_set = {},
                              uint32_t max_queue_ms = 0);
  void publishLoopSample(uint32_t id, const std::string& payload);
  // Stop accepting loop samples and retire the endpoint after the final reply.
  void finishLoopPublisher(uint32_t id, const std::string& final_payload,
                           PublishReply reply);
  void stopLoopPublisher(uint32_t id);
  bool wantsPublicationSchema(const std::string& topic) const;
  bool canWriteParameters() const { return can_write_parameters_; }
  bool canUnsetParameters() const { return can_unset_parameters_; }
  bool canWatchParameters() const { return can_watch_parameters_; }
  uint64_t sessionGeneration() const { return session_generation_; }
  bool sessionReady() const { return ready_; }
  QString sessionId() const { return session_id_; }
  bool canCallServices() const { return can_call_services_; }
  bool canPublishRaw() const { return can_publish_raw_; }
  bool canFetchAssets() const { return can_fetch_assets_; }
  bool canFetchAssetMetadata() const { return can_fetch_metadata_; }
  bool canPageConnectionGraph() const { return can_page_graph_; }
  bool canRateLimitSubscriptions() const { return can_rate_limit_; }
  bool canWatchServiceCalls() const { return can_service_call_events_; }
  std::optional<uint64_t> serverTimeNanoseconds() const;
  void readParameters(ParameterReply reply, const QStringList& names = {});
  void writeParameter(QJsonObject parameter, ParameterReply reply);
  void unsetParameter(const QString& name, ParameterReply reply);
  void readDiagnostics(ControlReply reply);
  void readChannelDiagnostics(uint32_t channel_id, ControlReply reply);
  void refreshServiceCatalog();
  void setMinIntervalMs(std::string topic, uint32_t milliseconds);
  void setServiceCallEventsWanted(bool wanted, ServiceCallEvent on_event = {});
  QString latestSubscriptionError() const { return subscription_error_; }
  void setParameterWatch(QString name, ParameterUpdate update = {});
  void setParameterWatchAll(ParameterUpdate update = {});
  void fetchAsset(const QString& uri, AssetReply reply);
  void fetchAssetJson(const QString& uri, AssetReply reply);
  void probeAsset(const QString& uri, ControlReply reply);
  void downloadAsset(const QString& uri, const QString& path,
                     DownloadReply reply, qint64 max_bytes = -1);
  void addGraphViewer();
  void removeGraphViewer();
  bool canViewGraph() const { return can_view_graph_; }
  const QJsonObject& connectionGraph() const { return connection_graph_; }

 private:
  void open();
  void onText(const QString& text);
  void onBinary(const QByteArray& frame);
  void subscribe(uint32_t id, const std::string& topic);
  void removeSubscription(uint32_t id);
  void handleSubscriptionReply(const QJsonObject& message);
  void clearSubscriptionError(uint32_t channel);
  void resetSession();
  void finishCall(uint32_t call, uint32_t service, std::string payload,
                  std::string error);
  void finishPublish(uint32_t id, std::string error);
  uint32_t startPublish(std::string topic, std::string type, std::string payload,
                        PublishReply reply, std::string descriptor_set, bool loop,
                        uint32_t max_queue_ms);
  QByteArray makePublishRequest(uint32_t id, const std::string& payload,
                                uint32_t max_queue_ms) const;
  qsizetype availablePublishBytes() const;
  void sendPublication(uint32_t id);
  void requestControl(QJsonObject request, QString expected,
                      ControlReply reply);
  bool handleControlReply(const QJsonObject& message);
  struct AssetDownload;
  QString assetError(const QString& uri) const;
  void requestAssetBytes(QJsonObject request, AssetReply reply);
  void downloadNextChunk(std::shared_ptr<AssetDownload> download);
  void finishAsset(uint32_t id, QByteArray bytes, QString error);
  void handleAssetFrame(const QByteArray& frame);
  void subscribeGraph(bool resync = false);
  void handleGraphUpdate(const QJsonObject& update);
  void ingestAdvertisedService(const QJsonObject& row);
  void requestServiceCatalog(uint32_t after_service_id);
  void startPagedGraph();
  void requestGraphPage();
  void applyGraphPage(const QJsonObject& page);
  void updateSubscriptionLimits(uint32_t channel, uint32_t subscription,
                                const std::string& topic);

  struct PendingCall {
    uint32_t service;
    Reply reply;
  };

  struct PendingPublish {
    QByteArray publish_request;
    qsizetype request_size;
    PublishReply reply;
    bool sent = false;
    bool advertised = false;
    bool loop = false;
    QTimer* timer = nullptr;
    uint32_t max_queue_ms = 0;
    bool closing = false;
  };

  struct ClockSample {
    uint64_t timestamp_ns;
    std::chrono::steady_clock::time_point received;
  };

  QWebSocket socket_;
  QTimer retry_;
  QNetworkRequest request_;
  Receive receive_;
  const std::unordered_set<std::string> latest_topics_;
  bool running_ = false;
  bool ready_ = false;
  uint64_t session_generation_ = 0;
  QString session_id_;
  bool can_publish_ = false;
  bool can_publish_ack_ = false;
  bool can_publish_deadline_ = false;
  bool can_publish_schema_ = false;
  bool can_publish_raw_ = false;
  bool can_subscribe_latest_ = false;
  bool can_subscribe_protobuf_ = false;
  bool can_limit_payload_ = false;
  bool can_rate_limit_ = false;
  bool can_update_limits_ = false;
  bool can_call_services_ = false;
  bool can_service_call_events_ = false;
  bool can_read_parameters_ = false;
  bool can_write_parameters_ = false;
  bool can_unset_parameters_ = false;
  bool can_watch_parameters_ = false;
  bool can_read_diagnostics_ = false;
  bool can_read_time_ = false;
  std::optional<ClockSample> server_clock_;
  bool can_fetch_assets_ = false;
  bool can_download_ranges_ = false;
  bool can_fetch_metadata_ = false;
  bool can_view_graph_ = false;
  bool can_page_graph_ = false;
  bool graph_delta_ = false;
  bool graph_paged_ = false;
  bool graph_resync_pending_ = false;
  bool graph_page_pending_ = false;
  size_t graph_viewers_ = 0;
  QJsonObject connection_graph_;
  QJsonObject graph_building_;
  QStringList graph_page_sections_;
  int graph_page_section_ = 0;
  QJsonArray graph_page_after_;
  qint64 graph_page_revision_ = -1;
  bool service_catalog_pending_ = false;
  bool service_call_events_wanted_ = false;
  ServiceCallEvent service_call_event_;
  std::unordered_map<std::string, uint32_t> min_interval_ms_;
  uint32_t next_asset_id_ = 1;
  QHash<uint32_t, AssetReply> pending_assets_;
  QString watched_parameter_;
  bool watch_all_parameters_ = false;
  ParameterUpdate parameter_update_;
  uint64_t next_control_request_ = 1;
  QHash<QString, std::pair<QString, ControlReply>> pending_control_;
  uint32_t next_subscription_ = 1;
  uint32_t next_call_ = 1;
  std::unordered_map<uint32_t, PendingCall> pending_calls_;
  uint32_t next_publish_ = 1;
  std::unordered_map<uint32_t, PendingPublish> pending_publishes_;
  std::unordered_set<std::string> wanted_;
  std::unordered_map<uint32_t, uint32_t>
      subscribed_;  // Channel ID to subscription ID.
  std::unordered_set<uint32_t> protobuf_alternatives_;
  struct Route {
    uint32_t channel;
    std::string topic;
  };
  std::unordered_map<uint32_t, Route> routes_;
  uint32_t failed_subscription_channel_ = 0;
  QString subscription_error_;
  mutable std::mutex catalog_mutex_;
  std::unordered_map<uint32_t, Channel> catalog_;
  std::unordered_map<uint32_t, Service> services_;
};

}  // namespace autoviz::bridge
