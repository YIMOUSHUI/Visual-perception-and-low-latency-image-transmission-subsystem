#include "common/pipeline_profile.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <sstream>
#include <string>
#include <thread>
#include <unistd.h>

namespace
{

void check(bool condition)
{
    if (!condition) { std::abort(); }
}

void checkMetric(const std::string& report, const std::string& metric, int count, double average)
{
    const auto position = report.find("\n" + metric + " ");
    check(position != std::string::npos);
    std::istringstream row(report.substr(position + 1, report.find('\n', position + 1) - position - 1));
    std::string name;
    int samples;
    double min;
    double avg;
    check(bool(row >> name >> samples >> min >> avg));
    check(name == metric && samples == count && std::abs(avg - average) < 1e-9);
}

}

int main()
{
    using namespace vision::perf;

    LatencyWindow<4> window;
    check(window.computeSummary().count == 0);
    window.record(9000);
    window.record(1000);
    window.record(2000);
    window.record(4000);
    window.record(3000);
    const auto stats = window.computeSummary();
    check(window.overwritten() == 1 && stats.count == 4);
    check(stats.min_ms == 1.0 && std::abs(stats.avg_ms - 2.5) < 1e-9);
    check(stats.p50_ms == 2.0 && stats.p95_ms == 4.0 && stats.p99_ms == 4.0 && stats.max_ms == 4.0);
    window.reset();
    check(window.empty() && window.overwritten() == 0);

    constexpr std::uint8_t idr[] = {0, 0, 0, 1, 0x67, 0x12, 0, 0, 1, 0x65, 0x80};
    constexpr std::uint8_t predicted[] = {0, 0, 1, 0x41, 0x80};
    constexpr std::uint8_t sps[] = {0, 0, 1, 0x67, 0x80};
    check(annexBPicture(idr, sizeof(idr)) == Picture::Idr);
    check(annexBPicture(predicted, sizeof(predicted)) == Picture::Predicted);
    check(annexBPicture(sps, sizeof(sps)) == Picture::Other);
    check(annexBPicture(idr, 2) == Picture::Other);

    if constexpr (!enabled) { return 0; }
    auto* file = std::tmpfile();
    check(file != nullptr);
    const auto original_stdout = ::dup(STDOUT_FILENO);
    check(original_stdout >= 0 && ::dup2(::fileno(file), STDOUT_FILENO) >= 0);
    {
        Session session;
        CaptureContext context(&session);
        CameraContinuity camera;
        camera.record(std::numeric_limits<std::uint32_t>::max(), 10000, 1);
        camera.record(0, 11000, 1);
        camera.record(3, 13000, 1);
        camera.record(1, 14000, 2);
        add(Count::BadDqDelay);
        add(Count::AiReplaced, 3);
        std::thread inference([&session]
        {
            for (int index = 0; index < 100; ++index)
            {
                session.addAsync(index % 5 == 0 ? Count::RgaVirtFallback : Count::RgaDmaDirect);
                session.recordAi(60, 3500, 21000);
            }
            session.addAsync(Count::RgaErrors);
            session.recordAi(60, 3500, std::nullopt);
        });
        for (int index = 0; index < 104; ++index)
        {
            sample(Metric::AiSubmit, 10);
            add(Count::AiSubmitted);
        }
        std::thread sender([&session]
        {
            session.recordRtp({3200, 250});
            session.addAsync(Count::RtpFrames);
            session.addAsync(Count::RtpEagain, 2);
            session.addAsync(Count::SeiNalus, 2);
            session.addAsync(Count::SeiBytes, 160);
        });
        session.observeQueueDepth(8);
        session.observeQueueDepth(1);
        std::thread encoder([&session]
        {
            EncodeContext context(&session);
            sample(Metric::EncodeQueueWait, 1000);
            sample(Metric::EncodeI, 6500);
            sample(Metric::SeiPack, 10);
            add(Count::IFrames);
            check(currentSession() == &session);
        });
        session.observeInFlight(3);
        session.observeInFlight(2);
        add(Count::EncodeDrops);
        sender.join();
        encoder.join();
        inference.join();
    }
    check(::dup2(original_stdout, STDOUT_FILENO) >= 0);
    ::close(original_stdout);
    std::rewind(file);
    std::string report;
    char buffer[4096];
    while (const auto size = std::fread(buffer, 1, sizeof(buffer), file))
    {
        report.append(buffer, size);
    }
    std::fclose(file);
    checkMetric(report, "ai_submit", 104, 0.01);
    checkMetric(report, "ai_queue_wait", 101, 0.06);
    checkMetric(report, "rga_preprocess", 101, 3.50);
    checkMetric(report, "rknn_infer", 100, 21.00);
    checkMetric(report, "sei_pack", 1, 0.01);
    for (const char* counter : {"rga_dma_direct_frames=80", "rga_virt_fallback_frames=20",
                               "ai_inferred=100", "rga_errors=1", "profiling_samples_lost=0",
                               "ai_replaced=3", "v4l2_in_flight_max=3", "rtp_send_queue_max_depth=8",
                               "sei_nalus_emitted=2", "sei_bytes_total=160", "sei_avg_bytes=80.00",
                               "sei_nalus=2  sei_bytes=160"})
    {
        check(report.find(counter) != std::string::npos);
    }
    std::puts("Pipeline profile tests passed");
}
