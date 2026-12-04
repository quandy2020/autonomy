#include "autonomy/perception/yolo_detector/inference/model_session.hpp"

#include <charconv>
#include <cstdlib>
#include <string_view>

#include "autonomy/common/network/backend/engine.hpp"
#include "autonomy/common/network/common/options.hpp"

namespace autonomy::perception::inference {

std::shared_ptr<common::network::Engine> LoadModelSession(
    const std::string& path, const std::string& backend, std::string* error) {
    if (backend != "onnx")
        return common::network::Engine::CreateEngine(path, backend, error);

    common::network::InferenceOptions options;
    options.model_path = path;
    const char* provider = std::getenv("AUTONOMY_PERCEPTION_ONNX_EP");
    const std::string_view ep(provider ? provider : "cpu");
    if (ep != "cpu" && ep != "cuda") {
        if (error) *error = "AUTONOMY_PERCEPTION_ONNX_EP must be cpu or cuda.";
        return nullptr;
    }
    options.onnx.execution_provider = ep;
    // The RGB pipeline loads several sessions. Leaving each on ORT's
    // machine-wide default creates a competing thread pool per head.
    options.onnx.intra_op_num_threads = ep == "cuda" ? 1 : 4;
    if (const char* configured = std::getenv("AUTONOMY_PERCEPTION_ONNX_THREADS")) {
        const std::string_view value(configured);
        auto& threads = options.onnx.intra_op_num_threads;
        const auto end = value.data() + value.size();
        const auto [ptr, ec] = std::from_chars(value.data(), end, threads);
        if (ec != std::errc{} || ptr != end || threads < 1 || threads > 256) {
            if (error) *error = "AUTONOMY_PERCEPTION_ONNX_THREADS must be an integer in [1, 256].";
            return nullptr;
        }
    }
    return common::network::Engine::CreateEngine(options, error);
}

}  // namespace autonomy::perception::inference
