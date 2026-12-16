#include "chrononmotion/motion/RigBaking.hpp"

#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>

using namespace chrononmotion;
using namespace chrononmotion::motion;

namespace {
    RigProgram makeProgram() {
        RigProgram program;
        for (unsigned i = 0; i < 3; ++i) {
            RigNode node;
            node.id = i + 1;
            node.parent = i;
            if (i) node.rest.position = {1.f, 0.f, 0.f};
            node.bind = node.rest;
            node.layerId = node.id;
            program.graph.nodes.push_back(node);
        }
        RigGeometryBinding geometry;
        geometry.id = 1;
        geometry.rigidNode = 3;
        geometry.source = {{0.f, 0.f, 0.f}, {.25f, .5f, 0.f}, {1.f, 0.f, 0.f}};
        program.geometry.push_back(geometry);
        RigAnimatedNode animated;
        animated.id = 3;
        animated.tracks.position.add(0.f, {1.f, 0.f, 0.f}).add(5.f, {.5f, 0.f, 0.f});
        program.animation.push_back(animated);
        return program;
    }
}

int main() {
    constexpr int firstFrame = 0;
    constexpr int lastFrame = 299;
    constexpr int repetitions = 10;
    const RigProgramEvaluator evaluator(makeProgram());

    evaluator.clearBakeCache();
    const auto coldStart = std::chrono::steady_clock::now();
    const auto cold = evaluator.bakeShared(firstFrame, lastFrame, 30.f);
    const auto coldEnd = std::chrono::steady_clock::now();

    const auto warmStart = std::chrono::steady_clock::now();
    const BakedRigProgram* warmResult = nullptr;
    for (int i = 0; i < repetitions; ++i) {
        const auto hit = evaluator.bakeShared(firstFrame, lastFrame, 30.f);
        if (!warmResult) warmResult = hit.get();
        if (hit.get() != cold.get()) return 2;
    }
    const auto warmEnd = std::chrono::steady_clock::now();
    (void) warmResult;

    const auto stats = evaluator.bakeCacheStats();
    const auto coldMs = std::chrono::duration<double, std::milli>(coldEnd - coldStart).count();
    const auto warmMs = std::chrono::duration<double, std::milli>(warmEnd - warmStart).count();
    const auto hitRate = stats.hits + stats.misses == 0
        ? 0.0
        : static_cast<double>(stats.hits) / static_cast<double>(stats.hits + stats.misses);
    std::size_t resultBytes = sizeof(BakedRigProgram);
    resultBytes += cold->frames.capacity() * sizeof(RigProgramFrame);
    for (const auto& frame : cold->frames) {
        resultBytes += frame.geometry.capacity() * sizeof(RigFrameGeometry);
        for (const auto& geometry : frame.geometry) {
            resultBytes += geometry.positions.capacity() * sizeof(Vector3);
            resultBytes += geometry.normals.capacity() * sizeof(Vector3);
        }
    }
    std::cout << std::fixed << std::setprecision(3)
              << "{\n"
              << "  \"frames\": " << (lastFrame - firstFrame + 1) << ",\n"
              << "  \"repetitions\": " << repetitions << ",\n"
              << "  \"cold_ms\": " << coldMs << ",\n"
              << "  \"warm_ms\": " << warmMs << ",\n"
              << "  \"hits\": " << stats.hits << ",\n"
              << "  \"misses\": " << stats.misses << ",\n"
              << "  \"hit_rate\": " << hitRate << ",\n"
              << "  \"result_bytes\": " << resultBytes << ",\n"
              << "  \"signature\": " << cold->signature << ",\n"
              << "  \"input_fingerprint\": " << cold->inputFingerprint << "\n"
              << "}\n";
    return cold && cold->frames.size() == static_cast<std::size_t>(lastFrame - firstFrame + 1) ? 0 : 3;
}
