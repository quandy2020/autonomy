/*
 * Copyright 2026 The Openbot Authors (duyongquan)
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

#include "autonomy/audio/options.hpp"

#include <string>

#include "gtest/gtest.h"

namespace autonomy {
namespace audio {
namespace {

proto::AudioOptions MakeValidOptions() {
    proto::AudioOptions opts;
    opts.set_audio_data_topic("/audio/data");
    opts.set_audio_detection_topic("/audio/detection");
    opts.set_cache_signal_time_sec(5);
    return opts;
}

TEST(AudioOptionsTest, AcceptsValidMinimalOptions) {
    const auto opts = MakeValidOptions();
    std::string error = "stale";
    EXPECT_TRUE(ValidateAudioOptions(opts, &error));
    EXPECT_TRUE(error.empty());
}

TEST(AudioOptionsTest, RejectsRelativeTopics) {
    auto opts = MakeValidOptions();
    opts.set_audio_data_topic("audio/data");
    std::string error;
    EXPECT_FALSE(ValidateAudioOptions(opts, &error));
    EXPECT_NE(error.find("absolute"), std::string::npos);

    opts = MakeValidOptions();
    opts.set_localization_topic("audio/doa");
    EXPECT_FALSE(ValidateAudioOptions(opts, &error));
    EXPECT_NE(error.find("localization_topic"), std::string::npos);
}

TEST(AudioOptionsTest, RejectsNonPositiveCacheDuration) {
    auto opts = MakeValidOptions();
    opts.set_cache_signal_time_sec(0);
    std::string error;
    EXPECT_FALSE(ValidateAudioOptions(opts, &error));
    EXPECT_NE(error.find("cache_signal_time_sec"), std::string::npos);
}

TEST(AudioOptionsTest, EnforcesAsrTopicsWhenEnabled) {
    auto opts = MakeValidOptions();
    opts.set_enable_asr(true);
    std::string error;
    EXPECT_FALSE(ValidateAudioOptions(opts, &error));
    EXPECT_NE(error.find("asr_result_topic"), std::string::npos);

    opts.set_asr_result_topic("/audio/asr");
    opts.set_speech_recognition_topic("relative/speech");
    EXPECT_FALSE(ValidateAudioOptions(opts, &error));
    EXPECT_NE(error.find("speech_recognition_topic"), std::string::npos);

    opts.set_speech_recognition_topic("/audio/speech");
    EXPECT_TRUE(ValidateAudioOptions(opts, &error));
    EXPECT_TRUE(error.empty());
}

}  // namespace
}  // namespace audio
}  // namespace autonomy
