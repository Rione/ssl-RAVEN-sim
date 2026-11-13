#include <cstdlib>
#include <iostream>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "networks/encoderSampleTrace.h"

namespace {
void require(bool condition, const char *message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

std::vector<std::string> columns(const std::string &row) {
    std::istringstream input(row);
    std::vector<std::string> result;
    std::string field;
    while (std::getline(input, field, ',')) {
        result.push_back(field);
    }
    return result;
}

class CommaDecimal : public std::numpunct<char> {
    char do_decimal_point() const override { return ','; }
};

void traceRetainsTheIntervalAndSerializedPrecision() {
    std::ostringstream output;
    output.imbue(std::locale(std::locale::classic(), new CommaDecimal));
    EncoderSampleTrace trace(output, 9000000001LL);
    EncoderSampleTrace::Sample sample{7, 3, false, 1.25, 1.275,
        {10, 20, 0.1}, {35, 20, 0.2}, {1000, 0, 4}, {0.123456789f, -0.5f, 1, 2}};
    trace.record(sample, {true, 9000000010LL, 9000000020LL, 87, 1});
    std::istringstream input(output.str());
    std::string header, row;
    std::getline(input, header);
    std::getline(input, row);
    auto fields = columns(row);
    require(columns(header).size() == 25 && fields.size() == 25, "CSV columns or locale changed");
    require(fields[0] == "1" && fields[1] == "9000000001", "schema or epoch lost");
    require(fields[2] == "7" && fields[3] == "3" && fields[4] == "0", "sample identity lost");
    require(std::stod(fields[5]) == sample.startWorldSec, "interval start changed");
    require(std::stod(fields[6]) == sample.endWorldSec, "interval end changed");
    require(std::stod(fields[7]) == 10 && std::stod(fields[10]) == 35, "pose interval lost");
    require(std::stod(fields[13]) == 1000, "derived velocity lost");
    require(std::stod(fields[16]) == static_cast<double>(sample.wheelMps[0]), "wire float rounded");
    require(fields[20] == "9000000010" && fields[21] == "9000000020", "PC send times lost");
    require(fields[22] == "1" && fields[23] == "87" && fields[24] == "1", "send result lost");
}

void failuresAndIndependentStreamsRemainDistinct() {
    std::ostringstream output;
    EncoderSampleTrace trace(output, 100);
    EncoderSampleTrace::Sample sample{4, 3, true, 2, 2.02, {}, {}, {}, {}};
    trace.record(sample, {false, 110, 115, 90, 2});
    sample.robotId = 4;
    trace.record(sample, {true, 120, 125, 90, 1});
    std::istringstream input(output.str());
    std::string header, failed, other;
    std::getline(input, header);
    std::getline(input, failed);
    std::getline(input, other);
    auto bad = columns(failed), good = columns(other);
    require(bad[22] == "0" && bad[24] == "2", "failed send became successful");
    require(bad[2] == good[2] && bad[3] != good[3], "per-robot sample identity lost");
    std::ostringstream restarted;
    EncoderSampleTrace next(restarted, 200);
    next.record(sample, {true, 210, 215, 90, 1});
    require(restarted.str().find("1,200,4,4,1,") != std::string::npos, "restart epoch lost");
}

void failedUdpSendIsReported() {
    // IPv4のソケットへIPv6の宛先を渡し、OSが必ず拒否する送信を作る。
    FeedbackSender sender("::1", 17778);
    auto result = sender.sendRobotFeedback(3, {});
    require(!result.succeeded && result.attempts == 1, "invalid destination reported as delivered");
    require(result.completedPcNs >= result.startedPcNs, "send clock moved backwards");
    require(result.datagramBytes > 1, "failed datagram size lost");
}
}

int main() {
    try {
        traceRetainsTheIntervalAndSerializedPrecision();
        failuresAndIndependentStreamsRemainDistinct();
        failedUdpSendIsReported();
        std::cout << "OK: encoder sample interval, identity, precision and send outcome\n";
        return EXIT_SUCCESS;
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
}
