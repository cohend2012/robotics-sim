//
// Created by 16024 on 5/25/2025.
//

//#ifndef MAPTESTING_ROBOT_JOINT_CLASSES_H
//#define MAPTESTING_ROBOT_JOINT_CLASSES_H

//#endif //MAPTESTING_ROBOT_JOINT_CLASSES_H


#pragma once


using namespace std;

#include <iostream>
#include <map>
#include <string>
#include <memory>
#include <vector>
#include <cassert>
#include <array>
#include <mutex>
#include <thread>
#include <cmath>

// 3x3 rotation matrix type
using Matrix3x3 = std::array<std::array<double, 3>, 3>;
// 3D translation vector type
using Vector3 = std::array<double, 3>;
// 4x4 homogeneous matrix type
using Matrix4x4 = std::array<std::array<double, 4>, 4>;

/// @brief Represents a joint in a robot kinematic chain.
/// @tparam T The numeric type used (e.g., float or double)
template<typename T>
class Joint {
public:
    std::string Jtype;
    std::string Jname;
    Matrix4x4 Jhmat;
    Matrix4x4 WorldHmat;
    T Jpos;
    T x, y, z;
    T roll, pitch, yaw;

    std::shared_ptr<Joint<T>> next;
    std::weak_ptr<Joint<T>> parent;

    Joint(T pos, std::string name);

    Matrix4x4 Transform(const Matrix3x3& R, const Vector3& t);
    Matrix4x4 TransformMat(const Matrix4x4& A, const Matrix4x4& B);
    Matrix4x4 TransformMat(double x, double y, double z, double roll, double pitch, double yaw);
    Matrix3x3 rpyToRotationMatrix(double roll, double pitch, double yaw);
    void updateLocalTransform();
    void printMatrix(const Matrix4x4& M);
    void setJointPose(double x, double y, double z, double roll, double pitch, double yaw);
    Vector3 positionWorld() const;
};


template<typename T>
Joint<T>::Joint(T pos, std::string name) : Jpos(pos), Jname(name), next(nullptr) {}

template<typename T>
Matrix4x4 Joint<T>::Transform(const Matrix3x3& R, const Vector3& t) {
    Matrix4x4 H = {};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            H[i][j] = R[i][j];
        }
        H[i][3] = t[i];
    }
    H[3][0] = H[3][1] = H[3][2] = 0.0;
    H[3][3] = 1.0;
    return H;
}

template<typename T>
Matrix4x4 Joint<T>::TransformMat(const Matrix4x4& A, const Matrix4x4& B) {
    Matrix4x4 result = {};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            result[i][j] = 0.0;
            for (int k = 0; k < 4; ++k) {
                result[i][j] += A[i][k] * B[k][j];
            }
        }
    }
    return result;
}

template<typename T>
Matrix4x4 Joint<T>::TransformMat(double x, double y, double z, double roll, double pitch, double yaw) {
    Matrix3x3 R = rpyToRotationMatrix(roll, pitch, yaw);
    Matrix4x4 H = {};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            H[i][j] = R[i][j];
        }
    }
    H[0][3] = x;
    H[1][3] = y;
    H[2][3] = z;
    H[3][0] = H[3][1] = H[3][2] = 0.0;
    H[3][3] = 1.0;
    return H;
}

template<typename T>
Matrix3x3 Joint<T>::rpyToRotationMatrix(double roll, double pitch, double yaw) {
    double cr = cos(roll), sr = sin(roll);
    double cp = cos(pitch), sp = sin(pitch);
    double cy = cos(yaw), sy = sin(yaw);

    Matrix3x3 R = {{
                           {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
                           {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
                           {-sp,     cp * sr,               cp * cr}
                   }};

    return R;
}

template<typename T>
void Joint<T>::updateLocalTransform() {
    Jhmat = TransformMat(x, y, z, roll, pitch, yaw);
}

template<typename T>
void Joint<T>::printMatrix(const Matrix4x4& M) {
    for (const auto& row : M) {
        for (double val : row) {
            std::cout << val << "\t";
        }
        std::cout << std::endl;
    }
}

template<typename T>
void Joint<T>::setJointPose(double x_, double y_, double z_, double roll_, double pitch_, double yaw_) {
    x = x_;
    y = y_;
    z = z_;
    roll = roll_;
    pitch = pitch_;
    yaw = yaw_;
    updateLocalTransform();
}

template<typename T>
Vector3 Joint<T>::positionWorld() const {
    return { WorldHmat[0][3], WorldHmat[1][3], WorldHmat[2][3] };
}




/// @brief A thread-safe Robot class that manages a chain of joints using shared pointers.
template<typename T>
class Robot {
private:
    std::shared_ptr<Joint<T>> base;
    mutable std::mutex robot_mutex;

public:
    Robot() = default;
    void setBase(std::shared_ptr<Joint<T>> root);
    std::shared_ptr<Joint<T>> getBase() const;
    void updateAllTransfroms();
    void PrintAllTransforms() const;
    void transformThread(Robot<double>& robot);
    void printThread(Robot<double>& robot);


    Joint<T>* getBaseUnsafe() const;
};
template<typename T>
void Robot<T>::setBase(std::shared_ptr<Joint<T>> root) {
    std::lock_guard<std::mutex> lock(robot_mutex);
    base = root;
}

template<typename T>
std::shared_ptr<Joint<T>> Robot<T>::getBase() const {
    return base;
}

template<typename T>
void Robot<T>::updateAllTransfroms() {
    std::lock_guard<std::mutex> lock(robot_mutex);
    if (!base) return;

    // Ensure local transform is current
    base->updateLocalTransform();
    base->WorldHmat = base->Jhmat;

    auto parent = base;
    auto current = base->next;

    while (current) {
        current->updateLocalTransform();
        current->WorldHmat = parent->TransformMat(parent->WorldHmat, current->Jhmat);
        parent = current;
        current = current->next;
    }
}

template<typename T>
void Robot<T>::PrintAllTransforms() const {
    std::lock_guard<std::mutex> lock(robot_mutex);
    auto current = base;
    while (current) {
        std::cout << "Joint: " << current->Jname << "\n";
        current->printMatrix(current->WorldHmat);
        std::cout << "\n";
        current = current->next;
    }
}

template<typename T>
void Robot<T>::transformThread(Robot<double>& robot) {
    for (int i = 0; i < 10; ++i) {
        robot.updateAllTransfroms();
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

template<typename T>
void Robot<T>::printThread(Robot<double>& robot) {
    for (int i = 0; i < 10; ++i) {
        robot.PrintAllTransforms();
        std::this_thread::sleep_for(std::chrono::milliseconds(150));
    }
}

template<typename T>
Joint<T>* Robot<T>::getBaseUnsafe() const {
    return base.get();
}
