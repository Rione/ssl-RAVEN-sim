#ifndef ENCODER_SAMPLE_TRACE_H
#define ENCODER_SAMPLE_TRACE_H

#include <array>
#include <cstdint>
#include <ostream>
#include "feedbackSender.h"

// 姿勢差分の測定区間を残し、瞬時速度やPC受信時刻と取り違えない。
class EncoderSampleTrace {
public:
    struct Sample {
        std::uint64_t sampleId;
        int robotId;
        bool yellow;
        double startWorldSec;
        double endWorldSec;
        std::array<double, 3> startPoseMmRad;
        std::array<double, 3> endPoseMmRad;
        std::array<double, 3> derivedBodyTwistMmSRadS;
        std::array<float, 4> wheelMps;
    };

    EncoderSampleTrace(std::ostream &output, std::int64_t streamEpochPcNs);
    void record(const Sample &sample, const FeedbackSender::SendResult &sent);

private:
    std::ostream &output_;
    std::int64_t streamEpochPcNs_;
};

#endif
