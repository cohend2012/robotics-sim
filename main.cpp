#include <iostream>
#include <memory>
#include <thread>
#include <chrono>
#include <array>
#include <algorithm>
#include <vector>
#include <fstream>

#include "robot_joint_classes.h"

namespace {
    void sleep_dt(double dt_sec) {
        using namespace std::chrono;
        std::this_thread::sleep_for(duration<double>(dt_sec));
    }
}

using JointVec6 = std::array<double, 6>;

struct MotionCommand {
    JointVec6 q{};
};

double lerp(double a, double b, double alpha) {
    return a + alpha * (b - a);
}

JointVec6 lerpJoints(const JointVec6& q0, const JointVec6& q1, double alpha) {
    JointVec6 q{};
    for (std::size_t i = 0; i < q.size(); ++i) {
        q[i] = lerp(q0[i], q1[i], alpha);
    }
    return q;
}

JointVec6 interpolateWaypointSequence(
        const std::vector<JointVec6>& waypoints,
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

void applyJointCommand(
        const MotionCommand& cmd,
        const std::shared_ptr<Joint<double>>& joint1,
        const std::shared_ptr<Joint<double>>& joint2,
        const std::shared_ptr<Joint<double>>& joint3,
        const std::shared_ptr<Joint<double>>& joint4,
        const std::shared_ptr<Joint<double>>& joint5,
        const std::shared_ptr<Joint<double>>& joint6
) {
    joint1->setJointAngle(cmd.q[0]);
    joint2->setJointAngle(cmd.q[1]);
    joint3->setJointAngle(cmd.q[2]);
    joint4->setJointAngle(cmd.q[3]);
    joint5->setJointAngle(cmd.q[4]);
    joint6->setJointAngle(cmd.q[5]);
}

int main() {
    Robot<double> myRobot;

    auto base   = std::make_shared<Joint<double>>(0.0, "Base");
    auto joint1 = std::make_shared<Joint<double>>(1.0, "Joint1");
    auto joint2 = std::make_shared<Joint<double>>(2.0, "Joint2");
    auto joint3 = std::make_shared<Joint<double>>(3.0, "Joint3");
    auto joint4 = std::make_shared<Joint<double>>(4.0, "Joint4");
    auto joint5 = std::make_shared<Joint<double>>(5.0, "Joint5");
    auto joint6 = std::make_shared<Joint<double>>(6.0, "Joint6");

    base->next   = joint1;
    joint1->next = joint2;
    joint2->next = joint3;
    joint3->next = joint4;
    joint4->next = joint5;
    joint5->next = joint6;

    joint1->parent = base;
    joint2->parent = joint1;
    joint3->parent = joint2;
    joint4->parent = joint3;
    joint5->parent = joint4;
    joint6->parent = joint5;

    base->setFixedOffset(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

    joint1->setFixedOffset(1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    joint2->setFixedOffset(1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    joint3->setFixedOffset(1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    joint4->setFixedOffset(1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    joint5->setFixedOffset(1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    joint6->setFixedOffset(1.0, 0.0, 0.0, 0.0, 0.0, 0.0);

    joint1->setJointAxis(JointAxis::Z);
    joint2->setJointAxis(JointAxis::Y);
    joint3->setJointAxis(JointAxis::Y);
    joint4->setJointAxis(JointAxis::X);
    joint5->setJointAxis(JointAxis::Y);
    joint6->setJointAxis(JointAxis::X);

    joint1->setJointAngle(0.0);
    joint2->setJointAngle(0.0);
    joint3->setJointAngle(0.0);
    joint4->setJointAngle(0.0);
    joint5->setJointAngle(0.0);
    joint6->setJointAngle(0.0);

    myRobot.setBase(base);

    const double dt = 0.01;
    const double segment_time = 2.0;
    const bool realtime = true;

    const std::vector<JointVec6> waypoints = {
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

        applyJointCommand(cmd, joint1, joint2, joint3, joint4, joint5, joint6);

        myRobot.updateAllTransforms();

        auto p = joint6->positionWorld();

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
            std::cout << "t = " << t
                      << "   q = ["
                      << cmd.q[0] << ", "
                      << cmd.q[1] << ", "
                      << cmd.q[2] << ", "
                      << cmd.q[3] << ", "
                      << cmd.q[4] << ", "
                      << cmd.q[5] << "]"
                      << "   EE = ("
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
    joint6->printMatrix(joint6->WorldHmat);

    std::cout << "\nAll joint world transforms:\n";
    myRobot.printAllTransforms();

    return 0;
}