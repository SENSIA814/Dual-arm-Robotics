// Connection check using the user's archived OpenArm CAN implementation.
// The only transmitted operation is refresh_all(): ID 0x7FF, command 0xCC.
// Never enable/disable, change parameters, zero a motor, or send motion targets.
#include <openarm/can/socket/openarm.hpp>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <regex>
#include <thread>

int main(int argc, char** argv) {
    if (argc != 2 || !std::regex_match(argv[1], std::regex("[A-Za-z0-9_-]{1,15}"))) {
        std::cerr << "Usage: connection_probe CAN_INTERFACE\n";
        return 2;
    }
    try {
        using namespace openarm;
        using damiao_motor::MotorType;
        can::socket::OpenArm arm(argv[1], true);
        arm.init_arm_motors(
            {MotorType::DM8009, MotorType::DM8009, MotorType::DM4340,
             MotorType::DM4340, MotorType::DM4310, MotorType::DM4310,
             MotorType::DM4310, MotorType::DM4310},
            {1, 2, 3, 4, 5, 6, 7, 8}, {0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18});
        arm.set_callback_mode_all(damiao_motor::CallbackMode::STATE);
        for (int sample = 0; sample < 40; ++sample) {
            if (!arm.is_link_running() || !arm.is_bus_healthy()) break;
            arm.refresh_all();
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            arm.recv_all();
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
        }
        bool ok = arm.is_link_running() && arm.is_bus_healthy();
        int received = 0;
        std::cout << std::boolalpha << std::setprecision(9)
                  << "{\"interface\":\"" << argv[1]
                  << "\",\"transmit_operation\":\"refresh_only_0x7FF_0xCC\",\"motors\":[";
        for (int i = 0; i < 8; ++i) {
            const auto motor = arm.get_arm().get_motor(i);
            const auto& stats = arm.get_arm().get_link_stats(i);
            const bool fresh = stats.responses >= 3 &&
                !stats.is_stale(std::chrono::milliseconds(250)) &&
                stats.malformed_frames == 0 && std::isfinite(motor.get_position());
            received += fresh;
            ok &= fresh && motor.get_error_code() <= 1;
            if (i) std::cout << ',';
            std::cout << "{\"id\":" << i + 1 << ",\"fresh\":" << fresh
                      << ",\"responses\":" << stats.responses
                      << ",\"requests\":" << stats.commands_sent
                      << ",\"malformed\":" << stats.malformed_frames
                      << ",\"status\":";
            if (fresh) std::cout << unsigned(motor.get_error_code()); else std::cout << "null";
            std::cout << ",\"enabled\":";
            if (fresh) std::cout << motor.is_enabled(); else std::cout << "null";
            std::cout << ",\"position_rad\":";
            if (fresh) std::cout << motor.get_position(); else std::cout << "null";
            std::cout << '}';
        }
        const auto& bus = arm.get_bus_status();
        std::cout << "],\"received_motors\":" << received
                  << ",\"carrier\":" << arm.is_link_running()
                  << ",\"bus_healthy\":" << bus.healthy()
                  << ",\"writes_ok\":" << bus.writes_ok
                  << ",\"error_frames\":" << bus.error_frames
                  << ",\"write_errno\":" << bus.last_write_errno
                  << ",\"ok\":" << ok << "}\n";
        return ok ? 0 : 1;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
