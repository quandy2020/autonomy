/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "common/base/hash_util.hpp"

#include <chrono>
#include <filesystem>
#include <string>
#include <thread>

#include <gtest/gtest.h>

#include "common/base/conf_loader.hpp"
#include "common/base/ed25519_util.hpp"
#include "common/base/path_util.hpp"
#include "common/base/rt_thread.hpp"
#include "common/base/spsc_ring_buffer.hpp"
#include "common/proto/autoloop_conf.pb.h"

TEST(HashUtil, KnownSha256AndStreamingEquivalence) {
    // Standard FIPS 180-4 test vector for "abc".
    EXPECT_EQ(
        autoloop::common::Sha256Hex("abc"),
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");

    autoloop::common::Sha256Hasher hasher;
    hasher.Update("a");
    hasher.Update("b");
    hasher.Update("c");
    EXPECT_EQ(
        hasher.FinalizeHex(),
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");

    // Multi-chunk streaming file hash (> 64 KB buffer boundary).
    const auto tmp =
        std::filesystem::temp_directory_path() / "autoloop_stream_hash.bin";
    std::string payload(200'000, 'X');
    for (size_t i = 0; i < payload.size(); i += 97) {
        payload[i] = static_cast<char>('A' + (i % 26));
    }
    ASSERT_TRUE(autoloop::common::WriteFile(tmp.string(), payload));
    std::string file_sha;
    ASSERT_TRUE(autoloop::common::Sha256File(tmp.string(), &file_sha));
    EXPECT_EQ(file_sha, autoloop::common::Sha256Hex(payload));
    std::filesystem::remove(tmp);
}

TEST(HashUtil, HmacSha256Rfc4231AndConstantTime) {
    // RFC 4231 Test Case 2: key="Jefe", data="what do ya want for nothing?"
    const std::string mac = autoloop::common::HmacSha256Hex(
        "Jefe", "what do ya want for nothing?");
    EXPECT_EQ(
        mac,
        "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843");
    EXPECT_TRUE(autoloop::common::ConstantTimeEquals(mac, mac));
    EXPECT_FALSE(autoloop::common::ConstantTimeEquals(mac, "0" + mac.substr(1)));
    EXPECT_FALSE(autoloop::common::ConstantTimeEquals(mac, mac.substr(0, 10)));
}

TEST(SpscRingBuffer, LockFreeHighThroughputAndBackpressure) {
    autoloop::common::SpscRingBuffer<uint64_t, 1024> rb;
    constexpr uint64_t kCount = 100'000;
    uint64_t sum_out = 0;
    uint64_t popped = 0;

    std::thread consumer([&]() {
        uint64_t v = 0;
        while (popped < kCount) {
            if (rb.TryPop(&v)) {
                sum_out += v;
                ++popped;
            }
        }
    });

    for (uint64_t i = 1; i <= kCount; ++i) {
        while (!rb.TryPush(i)) {
            std::this_thread::yield();
        }
    }
    consumer.join();
    EXPECT_EQ(popped, kCount);
    EXPECT_EQ(sum_out, kCount * (kCount + 1) / 2);

    // Backpressure test: filling beyond MaxUsableCapacity drops cleanly without blocking.
    autoloop::common::SpscRingBuffer<int, 4> small_rb;
    EXPECT_TRUE(small_rb.TryPush(1));
    EXPECT_TRUE(small_rb.TryPush(2));
    EXPECT_TRUE(small_rb.TryPush(3));
    EXPECT_FALSE(small_rb.TryPush(4));
    EXPECT_EQ(small_rb.dropped_count(), 1U);
}

TEST(Ed25519, KeygenSignVerifyAndRejectTamper) {
#ifdef AUTOLOOP_WITH_OPENSSL
    ASSERT_TRUE(autoloop::common::Ed25519Available());
    autoloop::common::Ed25519KeyPair kp1;
    autoloop::common::Ed25519KeyPair kp2;
    ASSERT_TRUE(autoloop::common::GenerateEd25519KeyPair(&kp1));
    ASSERT_TRUE(autoloop::common::GenerateEd25519KeyPair(&kp2));
    EXPECT_EQ(kp1.public_key_hex.size(), 64U);
    EXPECT_EQ(kp1.private_key_hex.size(), 64U);

    const std::string msg = "v2.0|ds_v2|deadbeef";
    std::string sig;
    ASSERT_TRUE(autoloop::common::Ed25519SignHex(kp1.private_key_hex, msg, &sig));
    EXPECT_EQ(sig.size(), 128U);
    EXPECT_TRUE(autoloop::common::Ed25519VerifyHex(kp1.public_key_hex, msg, sig));

    // Tampered message, tampered signature, or wrong public key MUST fail closed.
    EXPECT_FALSE(
        autoloop::common::Ed25519VerifyHex(kp1.public_key_hex, msg + "!", sig));
    EXPECT_FALSE(
        autoloop::common::Ed25519VerifyHex(kp2.public_key_hex, msg, sig));
    std::string bad_sig = sig;
    bad_sig[0] = (bad_sig[0] == 'a') ? 'b' : 'a';
    EXPECT_FALSE(
        autoloop::common::Ed25519VerifyHex(kp1.public_key_hex, msg, bad_sig));
#endif
}

TEST(RtThread, AffinityAndRssTelemetry) {
    EXPECT_GE(autoloop::common::GetCpuCount(), 1);
    EXPECT_TRUE(autoloop::common::PinCurrentThreadToCore(0).ok());
    EXPECT_FALSE(autoloop::common::PinCurrentThreadToCore(-1).ok());
#ifdef __linux__
    EXPECT_GT(autoloop::common::GetProcessRssBytes(), 0U);
#endif
}

TEST(ConfLoader, LoadsAllAutoloopProtoConfigsViaAutolink) {
    autoloop::common::DataAgentOptions da;
    std::string da_path;
    ASSERT_TRUE(
        autoloop::common::LoadAutoloopConf("data_agent.pb.txt", &da, &da_path));
    EXPECT_TRUE(da.async_flush());
    EXPECT_EQ(da.watchdog_timeout_ms(), 500);
    EXPECT_FALSE(da_path.empty());

    autoloop::common::CloudConvertOptions cc;
    ASSERT_TRUE(autoloop::common::LoadAutoloopConf("cloud_convert.pb.txt", &cc));
    EXPECT_EQ(cc.reference_channel(), "/odom");
    EXPECT_TRUE(cc.causal_only());
    EXPECT_DOUBLE_EQ(cc.fps(), 10.0);

    autoloop::common::CloudPipelineOptions cp;
    ASSERT_TRUE(autoloop::common::LoadAutoloopConf("cloud_pipeline.pb.txt", &cp));
    EXPECT_EQ(cp.signature_alg(), "ed25519");
    EXPECT_EQ(cp.http_port(), 8088U);
}
