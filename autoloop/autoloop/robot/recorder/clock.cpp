/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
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
 * @file clock.cpp
 * @brief DualClock from autolink::Time::MonoTime + Time::Now.
 */

#include "robot/recorder/clock.hpp"

#include "autolink/time/time.hpp"

namespace autoloop {
namespace robot {
namespace recorder {

proto::DualClock NowDualClock(proto::TimeSource source) {
    return DualClockFromMono(
        static_cast<int64_t>(autolink::Time::MonoTime().ToNanosecond()),
        source);
}

proto::DualClock DualClockFromMono(int64_t monotonic_ns,
                                   proto::TimeSource source) {
    const int64_t now_mono =
        static_cast<int64_t>(autolink::Time::MonoTime().ToNanosecond());
    const int64_t now_wall =
        static_cast<int64_t>(autolink::Time::Now().ToNanosecond());
    const int64_t delta = now_mono - monotonic_ns;
    int64_t wall_ns = now_wall - delta;
    if (wall_ns < 0) {
        wall_ns = 0;
    }
    proto::DualClock clock;
    clock.set_monotonic_ns(monotonic_ns);
    clock.set_wall_utc_ns(wall_ns);
    clock.set_time_source(source);
    return clock;
}

}  // namespace recorder
}  // namespace robot
}  // namespace autoloop
