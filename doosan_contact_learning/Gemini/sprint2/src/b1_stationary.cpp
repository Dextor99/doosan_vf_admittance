// Read-only DRFL monitor. Build with the frozen ft_acquisition.hpp and the site SDK.
#include "ft_acquisition.hpp"
#include <memory>

namespace {
std::unique_ptr<DRAFramework::CDRFLEx> connection;
constexpr std::array<double, 6> reference_deg{90, 0, 90, 0, 90, -130};
}

extern "C" int observe(double *out) {
    try {
        if (!connection || connection->get_robot_state() != STATE_SAFE_OFF ||
            connection->get_robot_mode() != ROBOT_MODE_MANUAL) return 1;
        const auto s = snapshot();
        require_fresh_pose(s);
        if (!s.watching || s.max_rotation_deg > 0.05) return 2;
        for (int j = 0; j < 6; ++j) {
            if (std::abs(s.joints[j] - reference_deg[j]) > 0.2 ||
                s.max_joints[j] - s.min_joints[j] > 0.05) return 3;
            out[j] = s.joints[j];
        }
        for (int j = 0; j < 4; ++j) out[6+j] = s.q[j];
        out[10] = static_cast<double>(s.seq);
        return 0;
    } catch (...) { return 4; }
}

extern "C" int start_observer(const char *address) {
    try {
        if (connection || snapshot().received) return 1;
        mounting = {0, 0, 0, 1};
        connection = std::make_unique<DRAFramework::CDRFLEx>();
        connection->set_on_monitoring_data(on_robot_data);
        connection->set_on_disconnected(on_robot_disconnected);
        if (!connection->open_connection(address, 12345)) return 2;
        const auto until = Clock::now() + std::chrono::seconds(5);
        while (!snapshot().received && !robot_disconnected && Clock::now() < until)
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        begin_motion_check();
        return 0;
    } catch (...) { return 3; }
}

extern "C" int stop_observer() {
    try {
        end_motion_check();
        const bool closed = !connection || connection->close_connection();
        connection.reset();
        return closed ? 0 : 1;
    } catch (...) { return 2; }
}
