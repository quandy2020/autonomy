/******************************************************************************
 * Copyright 2026 The Openbot Authors (duyongquan)
 *
 * Adapted from rviz_default_plugins RobotModelDisplay
 * (Willow Garage / Open Source Robotics Foundation).
 *****************************************************************************/

#include "autoviz/plugins/displays/robot_model/robot_model_display.hpp"

#include <cmath>
#include <utility>

#include <QDir>
#include <QDomDocument>
#include <QFile>
#include <QFileInfo>
#include <QHash>
#include <QList>
#include <QPointer>
#include <QSaveFile>
#include <QTemporaryDir>
#include <QTextStream>
#include <QUrl>
#include <QXmlStreamReader>

#include "autolink/common/log.hpp"
#include <automsgs/msgs/std_msgs/string.pb.h>
#include "autoviz/bridge/remote_bridge_client.hpp"
#include "autoviz/plugins/robot/tf_link_updater.hpp"
#include "autoviz/common/interaction/channel_payload.hpp"

namespace autoviz {
namespace display {
namespace {

enum class DescriptionSource { kTopic, kFile };

DescriptionSource ParseDescriptionSource(const std::string& value) {
  return (value == "File") ? DescriptionSource::kFile
                           : DescriptionSource::kTopic;
}

bool IsBridgeResource(const QString& uri) {
  return uri.startsWith("asset://") || uri.startsWith("package://");
}

QString ResolveBridgeReference(const QString& base, const QString& reference) {
  if (IsBridgeResource(reference)) return reference;
  if (!IsBridgeResource(base) || reference.isEmpty() ||
      reference.startsWith('/') || reference.contains('\\') ||
      reference.contains(':'))
    return {};
  const auto path_begin = base.indexOf("://") + 3;
  auto root = path_begin;
  if (base.startsWith("package://")) {
    const auto package_end = base.indexOf('/', path_begin);
    if (package_end < 0) return {};
    root = package_end + 1;
  }
  const auto directory = base.left(base.lastIndexOf('/') + 1).mid(root);
  const auto relative = QDir::cleanPath(directory + reference);
  if (relative == "." || relative == ".." || relative.startsWith("../")) {
    return {};
  }
  return base.left(root) + relative;
}

}  // namespace

struct RobotModelDisplay::RemoteLoad
    : std::enable_shared_from_this<RobotModelDisplay::RemoteLoad> {
  std::string source;
  QString uri;
  QPointer<bridge::RemoteBridgeClient> bridge;
  QTemporaryDir directory;
  QDomDocument document;
  QList<std::pair<QString, QString>> dependencies;
  QHash<QString, QString> paths;
  qsizetype next = 0;
  qint64 remaining_bytes = 256 * 1024 * 1024;
  QString error;
  uint64_t session = 0;
  bool started = false;
  bool done = false;
  bool applied = false;

  void fail(QString details) {
    error = std::move(details);
    done = true;
    directory.remove();
  }

  QString addDependency(const QString& base, const QString& reference) {
    const auto remote = ResolveBridgeReference(base, reference);
    if (remote.isEmpty()) {
      fail(QStringLiteral("Unsupported remote model resource: %1")
               .arg(reference));
      return {};
    }
    auto path = paths.value(remote);
    if (!path.isEmpty()) return path;
    if (dependencies.size() >= 256) {
      fail(QStringLiteral("Remote URDF contains too many resources"));
      return {};
    }
    path = directory.filePath(QString::number(dependencies.size()) + "." +
                              QFileInfo(remote).suffix());
    paths.insert(remote, path);
    dependencies.append({remote, path});
    return path;
  }

  void start() {
    started = true;
    session = bridge->sessionGeneration();
    if (!bridge->canFetchAssets()) {
      fail(QStringLiteral("Bridge resource access is unavailable"));
      return;
    }
    if (uri.isEmpty()) {
      if (source.size() > 8 * 1024 * 1024) {
        fail(QStringLiteral("Remote URDF exceeds 8 MiB"));
      } else {
        stage(QByteArray::fromStdString(source), {});
      }
      return;
    }
    bridge->fetchAsset(
        uri, [weak = weak_from_this()](QByteArray bytes, QString error) {
          if (const auto load = weak.lock()) {
            load->stage(std::move(bytes), std::move(error));
          }
        });
  }

  void stage(QByteArray data, QString error) {
    if (!error.isEmpty()) {
      fail(std::move(error));
      return;
    }
    if (data.contains("<!DOCTYPE") ||
        !document.setContent(QString::fromUtf8(data)) ||
        document.documentElement().tagName() != "robot") {
      fail(QStringLiteral("Invalid remote URDF document"));
      return;
    }
    for (const auto* tag : {"mesh", "texture"}) {
      const auto elements =
          document.elementsByTagName(QString::fromLatin1(tag));
      for (int i = 0; i < elements.size(); ++i) {
        auto element = elements.item(i).toElement();
        const auto reference = element.attribute("filename");
        if (reference.isEmpty()) continue;
        const auto path = addDependency(uri, reference);
        if (path.isEmpty()) return;
        element.setAttribute("filename", path);
      }
    }
    fetchNext();
  }

  bool stageMaterialReferences(const QString& resource, const QString& path) {
    const auto suffix = QFileInfo(path).suffix().toLower();
    if (suffix == "dae") return stageColladaImages(resource, path);
    const bool obj = suffix == "obj";
    if (!obj && suffix != "mtl") return true;

    QFile original(path);
    QSaveFile rewritten(path);
    if (!original.open(QIODevice::ReadOnly | QIODevice::Text) ||
        !rewritten.open(QIODevice::WriteOnly | QIODevice::Text)) {
      fail(QStringLiteral("Cannot open staged material resource: %1")
               .arg(resource));
      return false;
    }
    QTextStream input(&original);
    QTextStream output(&rewritten);
    bool material_library = false;
    while (!input.atEnd()) {
      auto line = input.readLine();
      const auto comment = line.indexOf('#');
      const auto directive =
          (comment < 0 ? line : line.left(comment)).trimmed();
      if (obj && !material_library && directive.startsWith("mtllib")) {
        const auto reference = directive.mid(6).trimmed();
        if (!reference.isEmpty()) {
          const auto target = addDependency(resource, reference);
          if (target.isEmpty()) return false;
          line = QStringLiteral("mtllib ") + QFileInfo(target).fileName();
        }
        material_library = true;
      } else if (!obj && directive.startsWith("map_Kd")) {
        const auto arguments = directive.mid(6).simplified();
        if (!arguments.isEmpty()) {
          const auto target =
              addDependency(resource, arguments.section(' ', -1));
          if (target.isEmpty()) return false;
          line = QStringLiteral("map_Kd ") + QFileInfo(target).fileName();
        }
      }
      output << line << '\n';
    }
    output.flush();
    original.close();
    if (input.status() != QTextStream::Ok ||
        output.status() != QTextStream::Ok || !rewritten.commit()) {
      fail(QStringLiteral("Cannot stage material resource: %1").arg(resource));
      return false;
    }
    return true;
  }

  bool stageColladaImages(const QString& resource, const QString& path) {
    const auto invalid = [&] {
      fail(QStringLiteral("Invalid staged COLLADA document: %1").arg(resource));
      return false;
    };
    QFile original(path);
    if (!original.open(QIODevice::ReadOnly)) return invalid();
    // Check the prolog before passing a remote XML document to the DOM parser.
    {
      QXmlStreamReader prolog(&original);
      while (!prolog.atEnd() && !prolog.isStartElement()) {
        if (prolog.readNext() == QXmlStreamReader::DTD) return invalid();
      }
      if (prolog.hasError() || prolog.name() != QLatin1String("COLLADA")) {
        return invalid();
      }
    }
    QDomDocument model;
    if (!original.seek(0) || !model.setContent(&original)) return invalid();
    original.close();

    bool changed = false;
    const auto root = model.documentElement();
    for (auto library = root.firstChildElement("library_images");
         !library.isNull();
         library = library.nextSiblingElement("library_images")) {
      for (auto image = library.firstChildElement("image"); !image.isNull();
           image = image.nextSiblingElement("image")) {
        auto init = image.firstChildElement("init_from");
        if (init.isNull()) continue;
        auto location = init.firstChildElement("ref");
        if (location.isNull()) {
          if (!init.firstChildElement().isNull()) continue;
          location = init;
        }
        const auto reference = location.text().trimmed();
        if (reference.isEmpty() || reference.startsWith("data:")) continue;
        const auto target = addDependency(
            resource, IsBridgeResource(reference)
                          ? reference
                          : QUrl::fromPercentEncoding(reference.toUtf8()));
        if (target.isEmpty()) return false;
        while (!location.firstChild().isNull()) {
          location.removeChild(location.firstChild());
        }
        location.appendChild(
            model.createTextNode(QFileInfo(target).fileName()));
        changed = true;
      }
    }
    if (!changed) return true;
    QSaveFile rewritten(path);
    if (!rewritten.open(QIODevice::WriteOnly)) {
      fail(QStringLiteral("Cannot stage COLLADA images: %1").arg(resource));
      return false;
    }
    QTextStream output(&rewritten);
    model.save(output, -1, QDomNode::EncodingFromTextStream);
    output.flush();
    if (output.status() != QTextStream::Ok || !rewritten.commit()) {
      fail(QStringLiteral("Cannot stage COLLADA images: %1").arg(resource));
      return false;
    }
    return true;
  }

  void fetchNext() {
    if (next == dependencies.size()) {
      done = true;
      return;
    }
    if (!bridge) {
      fail(QStringLiteral("Bridge disconnected while loading the model"));
      return;
    }
    const auto& [resource, path] = dependencies.at(next);
    bridge->downloadAsset(
        resource, path,
        [weak = weak_from_this(), resource, path](QString error) {
          if (const auto state = weak.lock()) {
            if (!error.isEmpty()) {
              state->fail(QStringLiteral("%1: %2").arg(resource, error));
              return;
            }
            state->remaining_bytes -= QFileInfo(path).size();
            if (!state->stageMaterialReferences(resource, path)) return;
            ++state->next;
            state->fetchNext();
          }
        },
        remaining_bytes);
  }
};

RobotModelDisplay::RobotModelDisplay(std::string joint_channel)
    : joint_channel_(std::move(joint_channel)),
      robot_(std::make_unique<robot::Robot>()),
      transformer_guard_(std::make_unique<transformation::TransformerGuard<
                             transformation::TFFrameTransformer>>(this, "TF")) {
  setProperties({});
  description_channel_ =
      propertyValue("description_channel", "/robot_description");
  updateVisualVisible();
  updateCollisionVisible();
  updateAlpha();
  updateMassVisible();
  updateInertiaVisible();
}

void RobotModelDisplay::setChannel(const std::string& channel) {
  if (joint_channel_ == channel) {
    return;
  }
  const bool active = enabled();
  if (active) {
    onDisable();
  }
  joint_channel_ = channel;
  if (active) {
    onEnable();
  }
}

std::vector<common::DisplayPropertySpec> RobotModelDisplay::propertySpecs()
    const {
  // Property names aligned with RViz RobotModelDisplay where possible.
  return {{"description_source", "Description Source", "Topic",
           {"Topic", "File"}},
          {"urdf_path", "Description File", "", {},
           common::DisplayPropertyKind::kPath},
          {"description_channel", "Description Topic", "/robot_description", {},
           common::DisplayPropertyKind::kChannel},
          {"tf_prefix", "TF Prefix", "", {}},
          {"update_interval", "Update Interval", "0"},
          {"root_link", "Root Link", "", {}},
          {"alpha", "Alpha", "1.0"},
          {"visual_enabled", "Visual Enabled", "true", {"true", "false"}},
          {"collision_enabled", "Collision Enabled", "false",
           {"true", "false"}},
          {"show_collision", "Show Collision", "false", {"true", "false"}},
          {"collision_alpha", "Collision Alpha", "0.35"},
          {"mass_enabled", "Mass", "false", {"true", "false"}},
          {"inertia_enabled", "Inertia", "false", {"true", "false"}},
          {"color", "Color", "180;180;180", {},
           common::DisplayPropertyKind::kColor},
          {"visual_style", "Visual Style", "solid", {"solid", "wireframe"}},
          {"show_axes", "Show Axes", "true", {"true", "false"}},
          {"use_urdf_materials", "Use URDF Materials", "true",
           {"true", "false"}}};
}

void RobotModelDisplay::updateVisualVisible() {
  if (robot_ != nullptr) {
    robot_->setVisualVisible(
        common::ParseBoolProperty(propertyValue("visual_enabled", "true"),
                                  true));
  }
}

void RobotModelDisplay::updateCollisionVisible() {
  if (robot_ == nullptr) {
    return;
  }
  const bool enabled =
      common::ParseBoolProperty(propertyValue("collision_enabled", "false"),
                                false) ||
      common::ParseBoolProperty(propertyValue("show_collision", "false"),
                                false);
  robot_->setCollisionVisible(enabled);
}

void RobotModelDisplay::updateAlpha() {
  if (robot_ != nullptr) {
    robot_->setAlpha(
        common::ParseFloatProperty(propertyValue("alpha", "1.0"), 1.0f));
  }
}

void RobotModelDisplay::updateMassVisible() {
  if (robot_ != nullptr) {
    robot_->setMassVisible(
        common::ParseBoolProperty(propertyValue("mass_enabled", "false"),
                                  false));
  }
}

void RobotModelDisplay::updateInertiaVisible() {
  if (robot_ != nullptr) {
    robot_->setInertiaVisible(
        common::ParseBoolProperty(propertyValue("inertia_enabled", "false"),
                                  false));
  }
}

void RobotModelDisplay::onPropertyChanged(const std::string& key) {
  if (key == "visual_enabled") {
    updateVisualVisible();
    return;
  }
  if (key == "collision_enabled" || key == "show_collision") {
    updateCollisionVisible();
    return;
  }
  if (key == "alpha") {
    updateAlpha();
    return;
  }
  if (key == "mass_enabled") {
    updateMassVisible();
    return;
  }
  if (key == "inertia_enabled") {
    updateInertiaVisible();
    return;
  }
  if (key == "urdf_path" || key == "description_source") {
    if (enabled()) {
      load_urdf();
    }
    return;
  }
  if (key != "description_channel") {
    return;
  }
  const std::string next =
      propertyValue("description_channel", "/robot_description");
  if (next == description_channel_) {
    return;
  }
  description_channel_ = next;
  if (enabled()) {
    onDisable();
    onEnable();
  }
}

void RobotModelDisplay::clear() {
  if (robot_ != nullptr) {
    robot_->clear();
  }
  robot_description_.clear();
  remote_load_.reset();
}

void RobotModelDisplay::load_urdf() {
  const auto source =
      ParseDescriptionSource(propertyValue("description_source", "Topic"));
  if (source == DescriptionSource::kFile) {
    const std::string path = propertyValue("urdf_path", "");
    if (!path.empty()) {
      load_urdf_from_file(path);
    } else {
      clear();
    }
    return;
  }
  // Topic: keep last description; file path in topic payload handled in
  // processDescription. If a file is also set, use it as a warm start.
  const std::string path = propertyValue("urdf_path", "");
  if (!path.empty() && robot_description_.empty()) {
    load_urdf_from_file(path);
  }
}

void RobotModelDisplay::load_urdf_from_file(const std::string& filepath) {
  if (robot_ == nullptr) {
    return;
  }
  if (IsBridgeResource(QString::fromStdString(filepath))) {
    loadRemoteUrdf(filepath);
    return;
  }
  if (!robot_->loadFromFile(filepath)) {
    clear();
    setStatusError("URDF is empty or failed to parse");
    return;
  }
  remote_load_.reset();
  robot_description_ = filepath;
  display_urdf_content();
}

void RobotModelDisplay::load_urdf_from_string(
    const std::string& robot_description) {
  const auto uri = QString::fromStdString(robot_description).trimmed();
  if (IsBridgeResource(uri)) {
    loadRemoteUrdf(uri.toStdString());
    return;
  }
  if (context_ && context_->remote_bridge &&
      context_->remote_bridge->canFetchAssets() &&
      (robot_description.find("package://") != std::string::npos ||
       robot_description.find("asset://") != std::string::npos)) {
    loadRemoteUrdf(robot_description, true);
    return;
  }
  if (robot_description.empty()) {
    clear();
    setStatusError("URDF is empty");
    return;
  }
  if (robot_description == robot_description_) {
    return;
  }
  if (robot_ == nullptr || !robot_->loadFromString(robot_description)) {
    clear();
    setStatusError("URDF failed Model parse");
    return;
  }
  remote_load_.reset();
  robot_description_ = robot_description;
  display_urdf_content();
}

void RobotModelDisplay::loadRemoteUrdf(const std::string& source,
                                       bool inline_document) {
  if (remote_load_ && remote_load_->source == source) return;
  clear();
  auto* bridge = context_ ? context_->remote_bridge : nullptr;
  if (!bridge) {
    setStatusError("Remote URDF requires an Autolink Bridge connection");
    return;
  }
  auto load = std::make_shared<RemoteLoad>();
  if (!load->directory.isValid()) {
    setStatusError("Cannot create a local model cache");
    return;
  }
  load->source = source;
  if (!inline_document) load->uri = QString::fromStdString(source);
  load->bridge = bridge;
  remote_load_ = load;
  setStatusWarn("Waiting for remote model resources");
}

void RobotModelDisplay::applyRemoteUrdf() {
  if (!remote_load_) return;
  auto* bridge = remote_load_->bridge.data();
  if (bridge && bridge->sessionReady()) {
    if (remote_load_->done && !remote_load_->error.isEmpty() &&
        remote_load_->session != bridge->sessionGeneration()) {
      const auto source = remote_load_->source;
      const bool inline_document = remote_load_->uri.isEmpty();
      remote_load_.reset();
      loadRemoteUrdf(source, inline_document);
    }
    if (remote_load_ && !remote_load_->started) {
      setStatusWarn("Loading remote model resources");
      remote_load_->start();
    }
  }
  if (!remote_load_ || !remote_load_->done || remote_load_->applied) return;
  remote_load_->applied = true;
  if (!remote_load_->error.isEmpty()) {
    setStatusError(remote_load_->error.toStdString());
    return;
  }
  if (!robot_ || !robot_->loadFromString(
                     remote_load_->document.toString().toStdString())) {
    setStatusError("Remote URDF failed Model parse");
    return;
  }
  robot_description_ = remote_load_->source;
  display_urdf_content();
}

void RobotModelDisplay::display_urdf_content() {
  if (robot_ == nullptr || robot_->empty()) {
    return;
  }
  setStatusOk("URDF parsed OK");
  if (!robot_->geometryErrors().empty()) {
    AWARN << "robot model geometry errors:" << robot_->geometryErrors();
    setStatusWarn(std::string("Errors loading geometries:") +
                  robot_->geometryErrors());
  } else {
    std::size_t mesh_visuals = 0;
    for (const auto& link : robot_->model().links()) {
      for (const auto& visual : link.visuals) {
        if (visual.type == UrdfGeometry::Type::kMesh) {
          ++mesh_visuals;
        }
      }
      if (link.visuals.empty() && link.has_visual &&
          link.visual.type == UrdfGeometry::Type::kMesh) {
        ++mesh_visuals;
      }
    }
    AINFO << "robot model loaded, links=" << robot_->model().links().size()
          << " mesh_visuals=" << mesh_visuals;
    setStatusOk("Model loaded");
  }
  updateVisualVisible();
  updateCollisionVisible();
  updateAlpha();
  updateRobot();
  if (context_ != nullptr && context_->request_redraw) {
    context_->request_redraw();
  }
}

bool RobotModelDisplay::updateRobot() {
  if (robot_ == nullptr || context_ == nullptr) {
    return false;
  }
  // RViz RobotModelDisplay::updateRobot — TFLinkUpdater + Robot::update.
  // Per-link status is not mirrored (Autoviz has a single status line); failed
  // lookups clear the link pose so draw falls back to JointState FK.
  const std::string tf_prefix = propertyValue("tf_prefix", "");
  robot::TFLinkUpdater updater(context_, {}, tf_prefix);
  return robot_->update(updater);
}

void RobotModelDisplay::subscribeChannels() {
  if (context_ == nullptr || context_->autolink == nullptr ||
      context_->autolink->node() == nullptr) {
    return;
  }
  const bool shared_channel =
      !description_channel_.empty() && description_channel_ == joint_channel_;
  auto& registry = integration::ChannelReaderRegistry::instance();
  if (joint_subscription_ == 0 && !joint_channel_.empty()) {
    joint_subscription_ = registry.subscribe(
        joint_channel_,
        [this, shared_channel](const std::string& payload) {
          if (shared_channel) {
            description_queue_.push(payload);
          }
          joint_queue_.push(payload);
        });
  }
  const auto source =
      ParseDescriptionSource(propertyValue("description_source", "Topic"));
  if (source == DescriptionSource::kTopic && description_subscription_ == 0 &&
      !description_channel_.empty() && !shared_channel) {
    description_subscription_ = registry.subscribe(
        description_channel_,
        [this](const std::string& payload) {
          description_queue_.push(payload);
        });
  }
}

void RobotModelDisplay::onEnable() {
  if (context_ == nullptr || context_->autolink == nullptr ||
      context_->autolink->node() == nullptr) {
    setStatusError("Autolink not ready");
    return;
  }
  if (!transformer_guard_initialized_ && transformer_guard_ != nullptr &&
      context_->transformation_manager != nullptr) {
    transformer_guard_->initialize(context_, context_->transformation_manager);
    transformer_guard_initialized_ = true;
  }
  if (transformer_guard_ != nullptr && !transformer_guard_->checkTransformer()) {
    setEnabled(false);
    setStatusError("The display works only with TF Transformer");
    return;
  }
  description_channel_ =
      propertyValue("description_channel", "/robot_description");
  load_urdf();
  if (robot_ != nullptr) {
    robot_->setVisible(true);
  }
  const auto source =
      ParseDescriptionSource(propertyValue("description_source", "Topic"));
  if (source == DescriptionSource::kTopic) {
    subscribeChannels();
  } else {
    // File mode still needs joint states for FK fallback.
    subscribeChannels();
  }
  if (joint_subscription_ == 0 && !joint_channel_.empty()) {
    setStatusError("Failed to subscribe joint states");
  }
}

void RobotModelDisplay::onDisable() {
  auto& registry = integration::ChannelReaderRegistry::instance();
  if (joint_subscription_ != 0) {
    registry.unsubscribe(joint_subscription_);
    joint_subscription_ = 0;
  }
  if (description_subscription_ != 0) {
    registry.unsubscribe(description_subscription_);
    description_subscription_ = 0;
  }
  if (robot_ != nullptr) {
    robot_->setVisible(false);
  }
  clear();
}

void RobotModelDisplay::reset() {
  Display::reset();
  joint_queue_.clear();
  description_queue_.clear();
  has_new_transforms_ = true;
  if (robot_ != nullptr) {
    robot_->setJointPositions({});
  }
  if (context_ != nullptr && context_->request_redraw) {
    context_->request_redraw();
  }
}

void RobotModelDisplay::processDescription(const std::string& urdf_text) {
  load_urdf_from_string(urdf_text);
}

void RobotModelDisplay::processJointState(
    const proto_wire::ParsedJointState& message) {
  if (robot_ == nullptr) {
    return;
  }
  std::unordered_map<std::string, double> positions;
  for (std::size_t i = 0;
       i < message.names.size() && i < message.positions.size(); ++i) {
    positions[message.names[i]] = message.positions[i];
  }
  robot_->setJointPositions(positions);
  has_new_transforms_ = true;
  if (context_ != nullptr && context_->request_redraw) {
    context_->request_redraw();
  }
}

void RobotModelDisplay::onUpdate() {
  const auto source =
      ParseDescriptionSource(propertyValue("description_source", "Topic"));
  if (joint_subscription_ == 0 ||
      (source == DescriptionSource::kTopic && description_subscription_ == 0 &&
       !description_channel_.empty() &&
       description_channel_ != joint_channel_)) {
    subscribeChannels();
  }

  while (auto payload = description_queue_.pop()) {
    const std::string decoded = integration::DecodeChannelPayload(*payload);
    automsgs::msgs::std_msgs::String message;
    if (message.ParseFromString(decoded) || message.ParseFromString(*payload)) {
      processDescription(message.data());
    } else {
      setStatusWarn("Failed to parse robot description");
    }
  }
  applyRemoteUrdf();
  while (auto payload = joint_queue_.pop()) {
    const std::string decoded = integration::DecodeChannelPayload(*payload);
    proto_wire::ParsedJointState parsed;
    if (ParseJointStatePayload(decoded, &parsed) ||
        ParseJointStatePayload(*payload, &parsed)) {
      processJointState(parsed);
    }
  }

  // RViz update_rate_property_: 0 means every cycle.
  const double interval_sec =
      common::ParseFloatProperty(propertyValue("update_interval", "0"), 0.f);
  time_since_last_transform_ += std::chrono::milliseconds(16);
  const auto rate = std::chrono::nanoseconds(
      static_cast<std::int64_t>(std::llround(interval_sec * 1e9)));
  const bool due = rate < std::chrono::microseconds(100) ||
                   time_since_last_transform_ >= rate;
  // A periodic TF refresh is only meaningful when the buffer actually changed;
  // otherwise every tick would re-walk all links for identical poses.
  const std::uint64_t revision =
      context_ != nullptr && context_->tf_buffer != nullptr
          ? context_->tf_buffer->revision()
          : 0;
  const bool tf_changed = revision != tf_revision_seen_;
  if (has_new_transforms_ || (due && tf_changed)) {
    // Only a real pose delta needs a repaint; a static robot with
    // Update Interval 0 must not pin the renderer at the target frame rate.
    const bool changed = updateRobot();
    has_new_transforms_ = false;
    time_since_last_transform_ = std::chrono::nanoseconds(0);
    tf_revision_seen_ = revision;
    if (changed && context_ != nullptr && context_->request_redraw) {
      context_->request_redraw();
    }
  }
}

void RobotModelDisplay::onDraw(rendering::SceneOverlay& scene) {
  if (robot_ == nullptr) {
    return;
  }
  updateVisualVisible();
  updateCollisionVisible();
  updateAlpha();
  robot_->draw(scene, context_, properties(), name());
}

}  // namespace display
}  // namespace autoviz
