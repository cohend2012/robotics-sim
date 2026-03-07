#include <iostream>
#include <memory>
#include <thread>
#include <chrono>
#include <array>
#include <vector>
#include <fstream>

#include "robot_joint_classes.h"

namespace {
    constexpr std::size_t DOF = 6;

    void sleep_dt(double dt_sec) {
        using namespace std::chrono;
        std::this_thread::sleep_for(duration<double>(dt_sec));
    }
}

using JointAngles = std::array<double, DOF>;
using JointArray  = std::array<std::shared_ptr<Joint<double>>, DOF>;

struct MotionCommand {
    JointAngles q{};
};

double lerp(double a, double b, double alpha) {
    return a + alpha * (b - a);
}

JointAngles lerpJoints(const JointAngles& q0, const JointAngles& q1, double alpha) {
    JointAngles q{};
    for (std::size_t i = 0; i < DOF; ++i) {
        q[i] = lerp(q0[i], q1[i], alpha);
    }
    return q;
}

JointAngles interpolateWaypointSequence(
        const std::vector<JointAngles>& waypoints,
        double t,
        double segment_time
) {
    if (waypoints.empty()) {
        return {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    }

    if (waypoints.size() == 1) {
        return waypoints.front();
    }

    const std::size_t num_segments = waypoints.size() - 1;
    const double total_time = static_cast<double>(num_segments) * segment_time;

    if (t <= 0.0) {
        return waypoints.front();
    }

    if (t >= total_time) {
        return waypoints.back();
    }

    const std::size_t seg = static_cast<std::size_t>(t / segment_time);
    const double local_t = t - static_cast<double>(seg) * segment_time;
    const double alpha = local_t / segment_time;

    return lerpJoints(waypoints[seg], waypoints[seg + 1], alpha);
}

void applyJointCommand(const MotionCommand& cmd, const JointArray& joints) {
    for (std::size_t i = 0; i < DOF; ++i) {
        joints[i]->setJointAngle(cmd.q[i]);
    }
}

void setAllJointAxes(const JointArray& joints) {
    joints[0]->setJointAxis(JointAxis::Z);
    joints[1]->setJointAxis(JointAxis::Y);
    joints[2]->setJointAxis(JointAxis::Y);
    joints[3]->setJointAxis(JointAxis::X);
    joints[4]->setJointAxis(JointAxis::Y);
    joints[5]->setJointAxis(JointAxis::X);
}

void setAllJointOffsets(const JointArray& joints) {
    for (std::size_t i = 0; i < DOF; ++i) {
        joints[i]->setFixedOffset(1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    }
}

void setAllJointAngles(const JointArray& joints, const JointAngles& q) {
    for (std::size_t i = 0; i < DOF; ++i) {
        joints[i]->setJointAngle(q[i]);
    }
}

int main() {
    Robot<double> myRobot;

    auto base = std::make_shared<Joint<double>>(0.0, "Base");

    JointArray joints = {
            std::make_shared<Joint<double>>(1.0, "Joint1"),
            std::make_shared<Joint<double>>(2.0, "Joint2"),
            std::make_shared<Joint<double>>(3.0, "Joint3"),
            std::make_shared<Joint<double>>(4.0, "Joint4"),
            std::make_shared<Joint<double>>(5.0, "Joint5"),
            std::make_shared<Joint<double>>(6.0, "Joint6")
    };

    // Link chain
    base->next = joints[0];
    for (std::size_t i = 0; i < DOF - 1; ++i) {
        joints[i]->next = joints[i + 1];
    }

    // Parent links
    joints[0]->parent = base;
    for (std::size_t i = 1; i < DOF; ++i) {
        joints[i]->parent = joints[i - 1];
    }

    // Base fixed pose
    base->setFixedOffset(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

    // Joint setup
    setAllJointOffsets(joints);
    setAllJointAxes(joints);
    setAllJointAngles(joints, {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});

    myRobot.setBase(base);

    const double dt = 0.01;
    const double segment_time = 2.0;
    const bool realtime = true;

    const std::vector<JointAngles> waypoints = {
            { 0.0,  0.0,  0.0,  0.0,  0.0,  0.0},
            { 0.5, -0.4,  0.3,  0.2, -0.25, 0.15},
            { 0.2,  0.3, -0.2,  0.4,  0.1, -0.2},
            {-0.3,  0.2,  0.4, -0.1,  0.2,  0.3}
    };

    const double total_time =
            static_cast<double>(waypoints.size() - 1) * segment_time;

    std::ofstream log_file("robot_trajectory.csv");
    if (!log_file.is_open()) {
        std::cerr << "Failed to open robot_trajectory.csv for writing\n";
        return 1;
    }

    log_file << "time,q1,q2,q3,q4,q5,q6,x,y,z\n";

    double t = 0.0;
    int step = 0;

    while (t <= total_time) {
        MotionCommand cmd;
        cmd.q = interpolateWaypointSequence(waypoints, t, segment_time);

        applyJointCommand(cmd, joints);

        myRobot.updateAllTransforms();

        auto p = joints[DOF - 1]->positionWorld();

        log_file << t << ","
                 << cmd.q[0] << ","
                 << cmd.q[1] << ","
                 << cmd.q[2] << ","
                 << cmd.q[3] << ","
                 << cmd.q[4] << ","
                 << cmd.q[5] << ","
                 << p[0] << ","
                 << p[1] << ","
                 << p[2] << "\n";

        if (step % 25 == 0) {
            std::cout << "t = " << t << "   q = [";
            for (std::size_t i = 0; i < DOF; ++i) {
                std::cout << cmd.q[i];
                if (i + 1 < DOF) {
                    std::cout << ", ";
                }
            }
            std::cout << "]   EE = ("
                      << p[0] << ", "
                      << p[1] << ", "
                      << p[2] << ")\n";
        }

        ++step;
        t += dt;

        if (realtime) {
            sleep_dt(dt);
        }
    }

    log_file.close();

    std::cout << "\nSaved trajectory to robot_trajectory.csv\n";

    std::cout << "\nFinal end-effector world transform:\n";
    joints[DOF - 1]->printMatrix(joints[DOF - 1]->WorldHmat);

    std::cout << "\nAll joint world transforms:\n";
    myRobot.printAllTransforms();

    return 0;
}