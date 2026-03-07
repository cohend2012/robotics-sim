#pragma once

#include <array>
#include <cmath>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>

using Matrix3x3 = std::array<std::array<double, 3>, 3>;
using Vector3   = std::array<double, 3>;
using Matrix4x4 = std::array<std::array<double, 4>, 4>;

enum class JointAxis {
    X,
    Y,
    Z
};

template<typename T>
class Joint {
public:
    std::string Jname;
    std::string Jtype {"revolute"};

    Matrix4x4 Jhmat{};      // local transform
    Matrix4x4 WorldHmat{};  // world transform

    T Jpos{};   // optional ID / index
    T q{};      // joint variable (angle for revolute)

    // fixed offset from parent to this joint frame
    T x{}, y{}, z{};
    T roll{}, pitch{}, yaw{};

    JointAxis axis {JointAxis::Z};

    std::shared_ptr<Joint<T>> next;
    std::weak_ptr<Joint<T>> parent;

    Joint(T pos, const std::string& name);

    Matrix4x4 Transform(const Matrix3x3& R, const Vector3& t) const;
    Matrix4x4 Multiply(const Matrix4x4& A, const Matrix4x4& B) const;
    Matrix4x4 TransformMat(T x, T y, T z, T roll, T pitch, T yaw) const;
    Matrix3x3 rpyToRotationMatrix(T roll, T pitch, T yaw) const;

    Matrix4x4 jointMotionTransform() const;
    void updateLocalTransform();

    void setFixedOffset(T x_, T y_, T z_, T roll_, T pitch_, T yaw_);
    void setJointAngle(T q_);
    void setJointAxis(JointAxis axis_);

    void printMatrix(const Matrix4x4& M) const;
    Vector3 positionWorld() const;
};

template<typename T>
Joint<T>::Joint(T pos, const std::string& name)
        : Jname(name), Jpos(pos), next(nullptr) {
    // initialize both transforms as identity
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            Jhmat[i][j] = (i == j) ? 1.0 : 0.0;
            WorldHmat[i][j] = (i == j) ? 1.0 : 0.0;
        }
    }
}

template<typename T>
Matrix4x4 Joint<T>::Transform(const Matrix3x3& R, const Vector3& t) const {
    Matrix4x4 H{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            H[i][j] = R[i][j];
        }
        H[i][3] = t[i];
    }
    H[3][0] = 0.0;
    H[3][1] = 0.0;
    H[3][2] = 0.0;
    H[3][3] = 1.0;
    return H;
}

template<typename T>
Matrix4x4 Joint<T>::Multiply(const Matrix4x4& A, const Matrix4x4& B) const {
    Matrix4x4 result{};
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
Matrix3x3 Joint<T>::rpyToRotationMatrix(T roll_, T pitch_, T yaw_) const {
    const T cr = std::cos(roll_);
    const T sr = std::sin(roll_);
    const T cp = std::cos(pitch_);
    const T sp = std::sin(pitch_);
    const T cy = std::cos(yaw_);
    const T sy = std::sin(yaw_);

    Matrix3x3 R {{
                         {cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
                         {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
                         {-sp,     cp * sr,                cp * cr}
                 }};

    return R;
}

template<typename T>
Matrix4x4 Joint<T>::TransformMat(T x_, T y_, T z_, T roll_, T pitch_, T yaw_) const {
    return Transform(rpyToRotationMatrix(roll_, pitch_, yaw_), {x_, y_, z_});
}

template<typename T>
Matrix4x4 Joint<T>::jointMotionTransform() const {
    switch (axis) {
        case JointAxis::X:
            return TransformMat(0.0, 0.0, 0.0, q, 0.0, 0.0);
        case JointAxis::Y:
            return TransformMat(0.0, 0.0, 0.0, 0.0, q, 0.0);
        case JointAxis::Z:
        default:
            return TransformMat(0.0, 0.0, 0.0, 0.0, 0.0, q);
    }
}

template<typename T>
void Joint<T>::updateLocalTransform() {
    const Matrix4x4 fixed_tf  = TransformMat(x, y, z, roll, pitch, yaw);
    const Matrix4x4 joint_tf  = jointMotionTransform();
    Jhmat = Multiply(fixed_tf, joint_tf);
}

template<typename T>
void Joint<T>::setFixedOffset(T x_, T y_, T z_, T roll_, T pitch_, T yaw_) {
    x = x_;
    y = y_;
    z = z_;
    roll = roll_;
    pitch = pitch_;
    yaw = yaw_;
    updateLocalTransform();
}

template<typename T>
void Joint<T>::setJointAngle(T q_) {
    q = q_;
    updateLocalTransform();
}

template<typename T>
void Joint<T>::setJointAxis(JointAxis axis_) {
    axis = axis_;
    updateLocalTransform();
}

template<typename T>
void Joint<T>::printMatrix(const Matrix4x4& M) const {
    for (const auto& row : M) {
        for (double val : row) {
            std::cout << val << "\t";
        }
        std::cout << "\n";
    }
}

template<typename T>
Vector3 Joint<T>::positionWorld() const {
    return {WorldHmat[0][3], WorldHmat[1][3], WorldHmat[2][3]};
}

template<typename T>
class Robot {
private:
    std::shared_ptr<Joint<T>> base;
    mutable std::mutex robot_mutex;

public:
    Robot() = default;

    void setBase(std::shared_ptr<Joint<T>> root);
    std::shared_ptr<Joint<T>> getBase() const;
    void updateAllTransforms();
    void printAllTransforms() const;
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
void Robot<T>::updateAllTransforms() {
    std::lock_guard<std::mutex> lock(robot_mutex);
    if (!base) {
        return;
    }

    base->updateLocalTransform();
    base->WorldHmat = base->Jhmat;

    auto parent_joint = base;
    auto current_joint = base->next;

    while (current_joint) {
        current_joint->updateLocalTransform();
        current_joint->WorldHmat =
                current_joint->Multiply(parent_joint->WorldHmat, current_joint->Jhmat);

        parent_joint = current_joint;
        current_joint = current_joint->next;
    }
}

template<typename T>
void Robot<T>::printAllTransforms() const {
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
Joint<T>* Robot<T>::getBaseUnsafe() const {
    return base.get();
}