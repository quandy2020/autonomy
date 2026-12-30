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
 * @file test_manager.cpp
 * @brief Unit tests for manager.
 */

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <fstream>
#include <string>
#include <thread>

#include "autodriver/backend_plugin_loader.hpp"
#include "autodriver/bridge/publisher.hpp"
#include "autodriver/bridge/sensor_component.hpp"
#include "autodriver/joy/joy_component.hpp"
#include "autodriver/lidar/backend_registry.hpp"
#include "autodriver/sensor_manager.hpp"
#include "autodriver/sensor_module.hpp"
#include "autolink/autolink.hpp"
#include "autolink/class_loader/class_loader_register_macro.hpp"
#include "autolink/init.hpp"

namespace {
std::string g_last_fake_device_param;
}  // namespace

class FakeModule : public autodriver::SensorModule {
public:
    autodriver::SensorType GetSensorType() const override {
        return autodriver::SensorType::kImu;
    }
    const autodriver::SensorId& GetSensorId() const override { return id_; }

    bool Init(const autodriver::SensorModule::Context& context) override {
        id_ = context.sensor.id;
        const auto it = context.sensor.params.find("device");
        g_last_fake_device_param =
            (it != context.sensor.params.end()) ? it->second : "";
        return true;
    }
    bool Start() override {
        running_ = true;
        return true;
    }
    void Stop() override { running_ = false; }
    bool IsRunning() const override { return running_; }

private:
    autodriver::SensorId id_;
    bool running_ = false;
};

CLASS_LOADER_REGISTER_CLASS(FakeModule, autodriver::SensorModule)

class TestSlowSensorModule : public autodriver::SensorModule {
public:
    autodriver::SensorType GetSensorType() const override {
        return autodriver::SensorType::kImu;
    }
    const autodriver::SensorId& GetSensorId() const override { return id_; }
    bool Init(const Context& ctx) override {
        id_ = ctx.sensor.id;
        return true;
    }
    bool Start() override {
        std::this_thread::sleep_for(std::chrono::milliseconds(80));
        running_ = true;
        return true;
    }
    void Stop() override { running_ = false; }
    bool IsRunning() const override { return running_; }

private:
    autodriver::SensorId id_;
    bool running_ = false;
};

CLASS_LOADER_REGISTER_CLASS(TestSlowSensorModule, autodriver::SensorModule)

class SensorManagerTest : public ::testing::Test {
protected:
    static void SetUpTestSuite() { autolink::Init("test_manager"); }
};

TEST_F(SensorManagerTest, AttachIsIdempotent) {
    autodriver::Config config;
    autodriver::Config::Sensor sensor;
    sensor.module = "FakeModule";
    sensor.id = "imu/test";
    config.sensors = {sensor};
    autodriver::SensorManager manager(config);
    ASSERT_TRUE(manager.Initialize());
    EXPECT_TRUE(manager.AttachSensor("imu/test"));
    EXPECT_TRUE(manager.AttachSensor("imu/test"));
    EXPECT_EQ(manager.AttachedCount(), 1u);
    manager.DetachSensor("imu/test");
    manager.DetachSensor("imu/test");
    EXPECT_EQ(manager.AttachedCount(), 0u);
}

TEST_F(SensorManagerTest, AttachNImusBySensorId) {
    autodriver::Config config;
    autodriver::Config::Sensor a;
    a.module = "FakeModule";
    a.id = "imu/a";
    autodriver::Config::Sensor b;
    b.module = "FakeModule";
    b.id = "imu/b";
    config.sensors = {a, b};
    autodriver::SensorManager manager(config);
    ASSERT_TRUE(manager.Initialize());
    EXPECT_TRUE(manager.AttachSensor("imu/a"));
    EXPECT_TRUE(manager.AttachSensor("imu/b"));
    EXPECT_EQ(manager.AttachedCount(), 2u);
    manager.DetachSensor("imu/a");
    EXPECT_EQ(manager.AttachedCount(), 1u);
    manager.DetachSensor("imu/b");
    EXPECT_EQ(manager.AttachedCount(), 0u);
}

TEST_F(SensorManagerTest, UnknownIdFails) {
    autodriver::SensorManager manager;
    ASSERT_TRUE(manager.Initialize());
    EXPECT_FALSE(manager.AttachSensor("nope"));
}

TEST_F(SensorManagerTest, DuplicateConfigFailsInitialize) {
    autodriver::Config config;
    autodriver::Config::Sensor a;
    a.id = "x";
    a.module = "FakeModule";
    config.sensors = {a, a};
    autodriver::SensorManager manager(config);
    EXPECT_FALSE(manager.Initialize());
}

TEST_F(SensorManagerTest, UnknownClassFails) {
    autodriver::Config config;
    autodriver::Config::Sensor sensor;
    sensor.module = "NoSuchModule";
    sensor.id = "imu/test";
    config.sensors = {sensor};
    autodriver::SensorManager manager(config);
    ASSERT_TRUE(manager.Initialize());
    EXPECT_FALSE(manager.AttachSensor("imu/test"));
    EXPECT_EQ(manager.AttachedCount(), 0u);
}

TEST_F(SensorManagerTest, UnknownLibraryFails) {
    autodriver::Config config;
    autodriver::Config::Sensor sensor;
    sensor.module = "FakeModule";
    sensor.library = "libdoes_not_exist.so";
    sensor.id = "imu/test";
    config.sensors = {sensor};
    autodriver::SensorManager manager(config);
    ASSERT_TRUE(manager.Initialize());
    EXPECT_FALSE(manager.AttachSensor("imu/test"));
    EXPECT_EQ(manager.AttachedCount(), 0u);
}

TEST_F(SensorManagerTest, DeviceAddAttachesMatchedSensor) {
    autodriver::Config config;
    autodriver::Config::Sensor sensor;
    sensor.module = "FakeModule";
    sensor.id = "imu/serial";
    sensor.match.subsystem = "tty";
    sensor.match.device = "/dev/ttyUSB0";
    config.sensors = {sensor};
    autodriver::SensorManager manager(config);
    ASSERT_TRUE(manager.Initialize());
    autodriver::DeviceMatch device;
    device.subsystem = "tty";
    device.device = "/dev/ttyUSB0";
    manager.HandleDeviceEvent(true, device);
    EXPECT_EQ(manager.AttachedCount(), 1u);
    manager.HandleDeviceEvent(false, device);
    EXPECT_EQ(manager.AttachedCount(), 0u);
}

TEST_F(SensorManagerTest, DeviceAddOverridesDynamicDeviceNode) {
    g_last_fake_device_param.clear();
    autodriver::Config config;
    autodriver::Config::Sensor sensor;
    sensor.module = "FakeModule";
    sensor.id = "radar/front";
    sensor.match.subsystem = "tty";
    sensor.match.vendor = "1234";
    sensor.params["device"] = "/dev/ttyACM1";
    config.sensors = {sensor};

    autodriver::SensorManager manager(config);
    ASSERT_TRUE(manager.Initialize());

    autodriver::DeviceMatch device;
    device.subsystem = "tty";
    device.vendor = "1234";
    device.device = "/dev/ttyACM0";
    manager.HandleDeviceEvent(true, device);

    EXPECT_EQ(manager.AttachedCount(), 1u);
    EXPECT_EQ(g_last_fake_device_param, "/dev/ttyACM0");
    manager.DetachSensor("radar/front");
}

TEST_F(SensorManagerTest, PublisherBorrowsExternalNodeAndTracksDrops) {
    auto node = autolink::CreateNode("test_pub_external");
    ASSERT_NE(node, nullptr);

    autodriver::bridge::Publisher pub(node, /*async_queue_capacity=*/2);
    ASSERT_TRUE(pub.Initialize());
    EXPECT_EQ(pub.GetNode(), node.get());

    autodriver::Config::Sensor imu;
    imu.id = "imu/a";
    imu.channels = {"/test/pub/imu"};
    ASSERT_TRUE(pub.HandleSensorAttach(imu, autodriver::SensorType::kImu));

    autodriver::Config::Sensor cam;
    cam.id = "camera/a";
    cam.channels = {"/test/pub/cam"};
    ASSERT_TRUE(pub.HandleSensorAttach(cam, autodriver::SensorType::kCamera));

    // Clean detach clears slots without error.
    EXPECT_EQ(pub.DroppedCount("imu/a"), 0u);
    EXPECT_EQ(pub.TotalDroppedCount(), 0u);
    pub.HandleSensorDetach("imu/a");
    pub.HandleSensorDetach("camera/a");
}

TEST_F(SensorManagerTest, SensorComponentInitAndShutdown) {
    const std::string yaml_path = "/tmp/test_autodriver_sensor_comp.yaml";
    {
        std::ofstream out(yaml_path);
        out << "node_name: test_sensor_comp\n"
            << "hotplug:\n"
            << "  udev: false\n"
            << "sensors:\n"
            << "  range:\n"
            << "    - name: comp\n"
            << "      enable: true\n"
            << "      channel: /test/sensor_comp/range\n";
    }

    autolink::proto::ComponentConfig cfg;
    cfg.set_name("test_sensor_comp_node");
    cfg.set_config_file_path(yaml_path);

    auto comp = std::make_shared<autodriver::bridge::SensorComponent>();
    ASSERT_TRUE(comp->Initialize(cfg));
    ASSERT_NE(comp->manager(), nullptr);
    EXPECT_EQ(comp->manager()->AttachedCount(), 1u);
    comp->Shutdown();
    EXPECT_EQ(comp->manager(), nullptr);
}

TEST_F(SensorManagerTest, ModalityComponentsFilterSharedYaml) {
    const std::string yaml_path = "/tmp/test_autodriver_modality_comp.yaml";
    {
        std::ofstream out(yaml_path);
        out << "node_name: test_modality\n"
            << "hotplug:\n"
            << "  udev: false\n"
            << "joy:\n"
            << "  enable: false\n"
            << "sensors:\n"
            << "  range:\n"
            << "    - name: front\n"
            << "      enable: true\n"
            << "      channel: /test/mod/range\n";
    }

    autolink::proto::ComponentConfig lidar_cfg;
    lidar_cfg.set_name("test_lidar_comp");
    lidar_cfg.set_config_file_path(yaml_path);
    auto lidar = std::make_shared<autodriver::bridge::LidarComponent>();
    ASSERT_TRUE(lidar->Initialize(lidar_cfg));
    EXPECT_EQ(lidar->manager()->AttachedCount(), 0u);
    lidar->Shutdown();

    autolink::proto::ComponentConfig cam_cfg;
    cam_cfg.set_name("test_cam_comp");
    cam_cfg.set_config_file_path(yaml_path);
    auto cam = std::make_shared<autodriver::bridge::CameraComponent>();
    ASSERT_TRUE(cam->Initialize(cam_cfg));
    EXPECT_EQ(cam->manager()->AttachedCount(), 0u);
    cam->Shutdown();

    autolink::proto::ComponentConfig periph_cfg;
    periph_cfg.set_name("test_periph_comp");
    periph_cfg.set_config_file_path(yaml_path);
    auto periph = std::make_shared<autodriver::bridge::PeripheralsComponent>();
    ASSERT_TRUE(periph->Initialize(periph_cfg));
    EXPECT_EQ(periph->manager()->AttachedCount(), 1u);
    periph->Shutdown();

    autolink::proto::ComponentConfig joy_cfg;
    joy_cfg.set_name("test_joy_comp");
    joy_cfg.set_config_file_path(yaml_path);
    auto joy = std::make_shared<autodriver::joy::JoyComponent>();
    ASSERT_TRUE(joy->Initialize(joy_cfg));
    joy->Shutdown();
}

TEST_F(SensorManagerTest, ParallelAutostartRunsConcurrently) {
    autodriver::Config config;
    config.hotplug.udev = false;
    for (int i = 0; i < 3; ++i) {
        autodriver::Config::Sensor s;
        s.id = "slow/s" + std::to_string(i);
        s.module = "TestSlowSensorModule";
        s.autostart = true;
        config.sensors.push_back(s);
    }

    autodriver::SensorManager manager(config);
    ASSERT_TRUE(manager.Initialize());

    const auto t0 = std::chrono::steady_clock::now();
    ASSERT_TRUE(manager.Start());
    const auto elapsed_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - t0)
            .count();

    EXPECT_EQ(manager.AttachedCount(), 3u);
    // Serial would take >= 240ms; parallel should finish well under 200ms.
    EXPECT_LT(elapsed_ms, 200);
    manager.Stop();
    EXPECT_EQ(manager.AttachedCount(), 0u);
}

TEST_F(SensorManagerTest, DynamicBackendPluginLoadsOnDemand) {
    auto& reg = autodriver::lidar::LidarBackendRegistry::Instance();
    // test_manager does not link libautodriver_hesai.so; loading on demand
    // must discover the sibling plugin and register the hesai backend.
    EXPECT_FALSE(reg.HasBackend("hesai"));
    EXPECT_EQ(autodriver::BackendPluginLibraryName("hesai"),
              "libautodriver_hesai.so");
    EXPECT_EQ(autodriver::BackendPluginLibraryName("pandar"),
              "libautodriver_hesai.so");
    EXPECT_EQ(autodriver::BackendPluginLibraryName("slamtec"),
              "libautodriver_rplidar.so");
#ifdef AUTODRIVER_HAS_HESAI_PLUGIN
    EXPECT_TRUE(autodriver::EnsureBackendPluginLoaded("hesai"));
    EXPECT_TRUE(reg.HasBackend("hesai"));
    EXPECT_TRUE(reg.HasBackend("pandar"));
#else
    GTEST_SKIP()
        << "AUTODRIVER_WITH_HESAI_SDK is OFF; libautodriver_hesai.so not built";
#endif
}
