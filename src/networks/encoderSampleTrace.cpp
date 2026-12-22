#include "encoderSampleTrace.h"

#include <iomanip>
#include <limits>
#include <locale>

EncoderSampleTrace::EncoderSampleTrace(std::ostream &output, std::int64_t streamEpochPcNs)
    : output_(output), streamEpochPcNs_(streamEpochPcNs) {
    output_.imbue(std::locale::classic());
    output_ << std::setprecision(std::numeric_limits<double>::max_digits10);
    output_ << "schema_version,stream_epoch_pc_ns,sample_id,robot_id,yellow,"
               "measurement_start_world_sec,measurement_end_world_sec,"
               "start_x_mm,start_y_mm,start_theta_rad,end_x_mm,end_y_mm,end_theta_rad,"
               "derived_body_vx_mm_s,derived_body_vy_mm_s,derived_omega_rad_s,"
               "fl_m_s,bl_m_s,br_m_s,fr_m_s,send_started_pc_ns,send_completed_pc_ns,"
               "send_succeeded,datagram_bytes,send_attempts\n";
}

void EncoderSampleTrace::record(const Sample &sample, const FeedbackSender::SendResult &sent) {
    output_ << 1 << ',' << streamEpochPcNs_ << ',' << sample.sampleId << ','
            << sample.robotId << ',' << (sample.yellow ? 1 : 0) << ','
            << sample.startWorldSec << ',' << sample.endWorldSec;
    for (double value : sample.startPoseMmRad) {
        output_ << ',' << value;
    }
    for (double value : sample.endPoseMmRad) {
        output_ << ',' << value;
    }
    for (double value : sample.derivedBodyTwistMmSRadS) {
        output_ << ',' << value;
    }
    for (float value : sample.wheelMps) {
        output_ << ',' << value;
    }
    output_ << ',' << sent.startedPcNs << ',' << sent.completedPcNs << ','
            << (sent.succeeded ? 1 : 0) << ',' << sent.datagramBytes << ',' << sent.attempts << '\n';
    // 起動中の受信ログとも照合できるよう、診断を有効にしたときだけ行ごとに出す。
    output_.flush();
}
