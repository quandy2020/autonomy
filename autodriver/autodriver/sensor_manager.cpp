/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file sensor_manager.cpp
 * @brief Sensor attach/start/stop orchestration implementation.
 */

#include "autodriver/sensor_manager.hpp"

#include <future>
#include <string>
#include <utility>
#include <vector>

#include "autodriver/backend_plugin_loader.hpp"
#include "autodriver/lidar/motion_pose_sink.hpp"
#include "autolink/class_loader/class_loader.hpp"
#include "autolink/class_loader/class_loader_manager.hpp"
#include "autolink/common/log.hpp"

#ifdef AUTODRIVER_HAVE_UDEV
#include <libudev.h>
#include <poll.h>
#endif

namespace autodriver {
namespace {

using AtomicRWLock = autolink::base::AtomicRWLock;
using ReadLock = autolink::base::ReadLockGuard<AtomicRWLock>;
using WriteLock = autolink::base::WriteLockGuard<AtomicRWLock>;

#ifndef AUTODRIVER_PLUGIN_DIR
#define AUTODRIVER_PLUGIN_DIR ""
#endif

#ifndef AUTODRIVER_SHARED_SUFFIX
#define AUTODRIVER_SHARED_SUFFIX ".so"
#endif

/**
 * @brief Normalizes plugin library names to the platform shared suffix.
 * @param[in] name Plugin library basename or path.
 * @return Name with the platform shared-library suffix applied.
 */
std::string NativeLibraryName(std::string name) {
    // Default shared-library suffix on Unix.
    constexpr char kSo[] = ".so";
    const std::string suffix = AUTODRIVER_SHARED_SUFFIX;
    if (suffix != kSo && name.size() >= 3 &&
        name.compare(name.size() - 3, 3, kSo) == 0) {
        name.replace(name.size() - 3, 3, suffix);
    }
    return name;
}

}  // namespace

SensorManager::SensorManager() : SensorManager(Config{}) {}

SensorManager::SensorManager(Config config)
    : config_(std::move(config)), hub_(config_.alignment.options) {}

SensorManager::~SensorManager() { Stop(); }

bool SensorManager::Initialize() {
    WriteLock lock(lock_);
    if (initialized_) {
        return true;
    }
    if (config_.HasDuplicateId()) {
        AERROR << "duplicate id in Config";
        return false;
    }
    initialized_ = true;
    return true;
}

void SensorManager::SetSampleSink(SampleSink* sink) {
    WriteLock lock(lock_);
    sink_ = sink;
    WireAlignedPublishing();
}

bool SensorManager::Start() {
    if (!initialized_ && !Initialize()) {
        return false;
    }
    std::vector<SensorId> autostart_ids;
    {
        WriteLock lock(lock_);
        running_ = true;
        WireAlignedPublishing();
        if (config_.alignment.enable) {
            hub_.Start();
        }
        autostart_ids.reserve(config_.sensors.size());
        for (const Config::Sensor& sensor : config_.sensors) {
            if (sensor.autostart) {
                autostart_ids.push_back(sensor.id);
            }
        }
    }
    // Attach in parallel without holding the global write lock across blocking
    // hardware Start() calls (e.g. Hesai PTC or slow USB camera enumeration).
    if (autostart_ids.size() <= 1) {
        for (const SensorId& id : autostart_ids) {
            AttachSensorImpl(id, {});
        }
    } else {
        std::vector<std::future<bool>> futures;
        futures.reserve(autostart_ids.size());
        for (const SensorId& id : autostart_ids) {
            futures.push_back(std::async(std::launch::async, [this, id]() {
                return AttachSensorImpl(id, {});
            }));
        }
        for (auto& fut : futures) {
            fut.get();
        }
    }
    StartUdev();
    return true;
}

void SensorManager::Stop() {
    running_ = false;
    StopUdev();

    std::vector<std::pair<SensorId, SensorModule::SharedPtr>> to_stop;
    SampleSink* sink = nullptr;
    {
        WriteLock lock(lock_);
        ++stop_epoch_;
        sink = sink_;
        to_stop.reserve(modules_.size());
        for (auto& entry : modules_) {
            to_stop.emplace_back(entry.first, std::move(entry.second));
        }
        modules_.clear();
    }

    for (auto& entry : to_stop) {
        if (entry.second) {
            entry.second->Stop();
            entry.second.reset();
        }
        if (sink != nullptr) {
            sink->HandleSensorDetach(entry.first);
        }
        hub_.DropSampleBuffer(entry.first);
        AINFO << "detached " << entry.first;
        ReportDiagnostic({entry.first, diagnostics::DeviceStatus::kDisconnected,
                          "detached", 0});
    }
    {
        WriteLock lock(lock_);
        loaders_.clear();
    }
    hub_.Stop();
}

bool SensorManager::AttachSensor(const SensorId& id) {
    return AttachSensor(id, {});
}

bool SensorManager::AttachSensor(const SensorId& id,
                                 const std::string& device_override) {
    if (!initialized_ && !Initialize()) {
        return false;
    }
    return AttachSensorImpl(id, device_override);
}

void SensorManager::DetachSensor(const SensorId& id) {
    DetachSensorImpl(id);
}

void SensorManager::HandleDeviceEvent(bool added, const DeviceMatch& device) {
    const SensorId id = config_.FindId(device);
    if (id.empty()) {
        return;
    }
    if (added) {
        AttachSensor(id, device.device);
    } else {
        DetachSensor(id);
    }
}

bool SensorManager::IsRunning() const { return running_.load(); }

std::size_t SensorManager::AttachedCount() const {
    ReadLock lock(lock_);
    return modules_.size();
}

void SensorManager::SetAlignedCallback(SensorHub::AlignedCallback callback) {
    user_aligned_callback_ = std::move(callback);
    WireAlignedPublishing();
}

void SensorManager::SetRawSampleCallback(SensorHub::RawSampleCallback callback) {
    hub_.SetRawSampleCallback(std::move(callback));
}

void SensorManager::ReportDiagnostic(
    diagnostics::DiagnosticSnapshot snapshot) {
    if (sink_ != nullptr) {
        sink_->HandleDiagnostic(snapshot);
    }
}

bool SensorManager::PushLidarPose(const SensorId& id, std::uint64_t time_ns,
                                  const Eigen::Affine3d& pose) {
    ReadLock lock(lock_);
    const auto it = modules_.find(id);
    if (it == modules_.end() || !it->second) {
        return false;
    }
    auto driver = it->second->GetDriver();
    auto* sink = dynamic_cast<lidar::MotionPoseSink*>(driver.get());
    if (sink == nullptr) {
        return false;
    }
    sink->PushPose(time_ns, pose);
    return true;
}

bool SensorManager::SetLidarPoseLookup(const SensorId& id,
                                       lidar::PoseLookup lookup) {
    ReadLock lock(lock_);
    const auto it = modules_.find(id);
    if (it == modules_.end() || !it->second) {
        return false;
    }
    auto driver = it->second->GetDriver();
    auto* sink = dynamic_cast<lidar::MotionPoseSink*>(driver.get());
    if (sink == nullptr) {
        return false;
    }
    sink->SetPoseLookup(std::move(lookup));
    return true;
}

void SensorManager::DispatchSensorSample(std::shared_ptr<SensorSample> sample) {
    if (!sample) {
        return;
    }
    if (config_.alignment.enable) {
        hub_.PushSample(sample);
        if (!config_.alignment.publish_raw) {
            return;
        }
    }
    if (sink_ != nullptr) {
        sink_->HandleSensorSample(std::move(sample));
    }
}

void SensorManager::WireAlignedPublishing() {
    const bool publish_aligned =
        config_.alignment.enable && config_.alignment.publish_aligned;
    if (!publish_aligned && !user_aligned_callback_) {
        hub_.SetAlignedCallback({});
        return;
    }
    SampleSink* sink = sink_;
    SensorHub::AlignedCallback user = user_aligned_callback_;
    hub_.SetAlignedCallback(
        [publish_aligned, sink,
         user = std::move(user)](const AlignedSnapshot& snapshot) {
            if (publish_aligned && sink != nullptr) {
                for (const auto& entry : snapshot.samples) {
                    if (entry.second) {
                        sink->HandleSensorSample(entry.second);
                    }
                }
            }
            if (user) {
                user(snapshot);
            }
        });
}

const Config::Sensor* SensorManager::FindSensorConfig(const SensorId& id) const {
    for (const Config::Sensor& sensor : config_.sensors) {
        if (sensor.id == id) {
            return &sensor;
        }
    }
    return nullptr;
}

std::string SensorManager::ResolveLibraryPath(const Config::Sensor& sensor) const {
    const std::string name = NativeLibraryName(sensor.library);
    const std::string dir =
        config_.plugins.empty() ? AUTODRIVER_PLUGIN_DIR : config_.plugins;
    if (dir.empty()) {
        return name;
    }
    return dir + "/" + name;
}

void SensorManager::UnloadIfUnused(const std::string& path) {
    if (path.empty()) {
        return;
    }
    for (const auto& entry : modules_) {
        const Config::Sensor* sensor = FindSensorConfig(entry.first);
        if (sensor != nullptr && !sensor->library.empty() &&
            ResolveLibraryPath(*sensor) == path) {
            return;
        }
    }
    loaders_.erase(path);
}

bool SensorManager::AttachSensorImpl(const SensorId& id,
                                     const std::string& device_override) {
    Config::Sensor effective_sensor;
    SensorModule::SharedPtr instance;
    std::string path;
    SampleSink* sink = nullptr;
    std::uint64_t epoch = 0;

    {
        WriteLock lock(lock_);
        if (modules_.count(id) != 0 || attaching_.count(id) != 0) {
            return true;
        }
        const Config::Sensor* sensor = FindSensorConfig(id);
        if (sensor == nullptr) {
            AERROR << "unknown id: " << id;
            return false;
        }
        effective_sensor = *sensor;
        if (!device_override.empty()) {
            effective_sensor.params["device"] = device_override;
            const auto port_it = effective_sensor.params.find("port");
            if (port_it != effective_sensor.params.end() &&
                port_it->second.rfind("/dev/", 0) == 0) {
                port_it->second = device_override;
            }
        }
        sink = sink_;
        epoch = stop_epoch_;

        if (effective_sensor.library.empty()) {
            // Fast direct path for built-in modalities (also works when
            // libautodriver.so is dlopen'd by autolink mainboard).
            instance = CreateBuiltinSensorModule(effective_sensor.module);
            if (!instance) {
                autolink::class_loader::ClassLoaderManager manager;
                instance = manager.CreateClassObj<SensorModule>(
                    effective_sensor.module);
            }
        } else {
            path = ResolveLibraryPath(effective_sensor);
            auto& loader = loaders_[path];
            if (!loader) {
                loader =
                    std::make_unique<autolink::class_loader::ClassLoader>(path);
            }
            instance = loader->CreateClassObj<SensorModule>(
                effective_sensor.module);
        }
        if (!instance) {
            AERROR << "CreateClassObj failed: " << effective_sensor.module;
            UnloadIfUnused(path);
            ReportDiagnostic({id, diagnostics::DeviceStatus::kError,
                              "CreateClassObj failed: " +
                                  effective_sensor.module,
                              0});
            return false;
        }
        attaching_.insert(id);
    }

    auto cleanup_failed = [&](const std::string& reason, bool detach_sink) {
        if (detach_sink && sink != nullptr) {
            std::lock_guard<std::mutex> sink_lock(sink_mutex_);
            sink->HandleSensorDetach(id);
        }
        if (instance) {
            instance->Stop();
            instance.reset();
        }
        {
            WriteLock lock(lock_);
            attaching_.erase(id);
            UnloadIfUnused(path);
        }
        ReportDiagnostic({id, diagnostics::DeviceStatus::kError, reason, 0});
    };

    SensorModule::Context context;
    context.sensor = effective_sensor;
    context.hook = [this](std::shared_ptr<SensorSample> sample) {
        DispatchSensorSample(std::move(sample));
    };
    // Dynamically load optional vendor backend plugin (e.g. libautodriver_hesai.so)
    // before module Init() queries its backend registry.
    (void)EnsureBackendPluginLoaded(effective_sensor.backend, config_.plugins);
    if (!instance->Init(context)) {
        AERROR << "module Init failed: " << id;
        cleanup_failed("Init failed", false);
        return false;
    }
    if (sink != nullptr) {
        std::lock_guard<std::mutex> sink_lock(sink_mutex_);
        if (!sink->HandleSensorAttach(effective_sensor,
                                      instance->GetSensorType())) {
            AERROR << "sink HandleSensorAttach failed: " << id;
            cleanup_failed("HandleSensorAttach failed", false);
            return false;
        }
    }
    if (!instance->Start()) {
        AERROR << "module Start failed: " << id;
        cleanup_failed("Start failed", true);
        return false;
    }

    bool aborted_by_stop = false;
    {
        WriteLock lock(lock_);
        attaching_.erase(id);
        if (stop_epoch_ != epoch) {
            aborted_by_stop = true;
        } else {
            modules_[id] = std::move(instance);
        }
    }
    if (aborted_by_stop) {
        if (instance) {
            instance->Stop();
            instance.reset();
        }
        if (sink != nullptr) {
            std::lock_guard<std::mutex> sink_lock(sink_mutex_);
            sink->HandleSensorDetach(id);
        }
        WriteLock lock(lock_);
        UnloadIfUnused(path);
        return false;
    }

    AINFO << "attached " << id
          << (device_override.empty() ? "" : (" device=" + device_override));
    ReportDiagnostic({id, diagnostics::DeviceStatus::kOk, "attached", 0});
    return true;
}

void SensorManager::DetachSensorImpl(const SensorId& id) {
    SensorModule::SharedPtr instance;
    SampleSink* sink = nullptr;
    std::string lib_path;
    {
        WriteLock lock(lock_);
        auto it = modules_.find(id);
        if (it == modules_.end()) {
            return;
        }
        const Config::Sensor* sensor = FindSensorConfig(id);
        if (sensor != nullptr && !sensor->library.empty()) {
            lib_path = ResolveLibraryPath(*sensor);
        }
        sink = sink_;
        instance = std::move(it->second);
        modules_.erase(it);
    }

    if (instance) {
        instance->Stop();
        instance.reset();
    }
    if (sink != nullptr) {
        std::lock_guard<std::mutex> sink_lock(sink_mutex_);
        sink->HandleSensorDetach(id);
    }
    hub_.DropSampleBuffer(id);
    if (!lib_path.empty()) {
        WriteLock lock(lock_);
        UnloadIfUnused(lib_path);
    }
    AINFO << "detached " << id;
    ReportDiagnostic({id, diagnostics::DeviceStatus::kDisconnected,
                      "detached", 0});
}

void SensorManager::StartUdev() {
#ifdef AUTODRIVER_HAVE_UDEV
    if (!config_.hotplug.udev || udev_thread_.joinable()) {
        return;
    }
    udev_thread_ = std::thread([this] { RunUdevMonitorLoop(); });
#endif
}

void SensorManager::StopUdev() {
#ifdef AUTODRIVER_HAVE_UDEV
    if (udev_thread_.joinable()) {
        udev_thread_.join();
    }
#endif
}

void SensorManager::RunUdevMonitorLoop() {
#ifdef AUTODRIVER_HAVE_UDEV
    udev* udev = udev_new();
    if (udev == nullptr) {
        AERROR << "udev_new failed";
        return;
    }
    udev_monitor* monitor = udev_monitor_new_from_netlink(udev, "udev");
    if (monitor == nullptr) {
        udev_unref(udev);
        return;
    }
    udev_monitor_enable_receiving(monitor);
    const int fd = udev_monitor_get_fd(monitor);
    while (running_.load()) {
        pollfd poll_fd = {fd, POLLIN, 0};
        if (poll(&poll_fd, 1, 200) <= 0 || !(poll_fd.revents & POLLIN)) {
            continue;
        }
        udev_device* udev_dev = udev_monitor_receive_device(monitor);
        if (udev_dev == nullptr) {
            continue;
        }
        DeviceMatch device;
        if (const char* value = udev_device_get_subsystem(udev_dev)) {
            device.subsystem = value;
        }
        if (const char* value = udev_device_get_devnode(udev_dev)) {
            device.device = value;
        }
        if (const char* value =
                udev_device_get_sysattr_value(udev_dev, "idVendor")) {
            device.vendor = value;
        }
        if (const char* value =
                udev_device_get_sysattr_value(udev_dev, "idProduct")) {
            device.product = value;
        }
        if (const char* value =
                udev_device_get_sysattr_value(udev_dev, "serial")) {
            device.serial = value;
        }
        const char* action = udev_device_get_action(udev_dev);
        const std::string event = action != nullptr ? action : "";
        udev_device_unref(udev_dev);
        if (event == "add") {
            HandleDeviceEvent(true, device);
        } else if (event == "remove") {
            HandleDeviceEvent(false, device);
        }
    }
    udev_monitor_unref(monitor);
    udev_unref(udev);
#endif
}

}  // namespace autodriver
