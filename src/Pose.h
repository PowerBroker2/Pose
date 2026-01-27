#pragma once

#include "Arduino.h"
#include "eigen.h"

#include <Eigen/Geometry>

using Eigen::Vector3i;
using Eigen::Vector3f;
using Eigen::Vector3d;
using Eigen::Matrix3f;
using Eigen::Matrix4f;
using Eigen::Quaternionf;
using Eigen::Quaterniond;
using Eigen::AngleAxisf;
using Eigen::Isometry3f;
using Eigen::Isometry3d;

/**
 * @brief Units for angle values.
 */
enum class AngleUnit
{
    Radians, /**< Angle values are expressed in radians. */
    Degrees  /**< Angle values are expressed in degrees. */
};

/**
 * @brief Euler angle sequence specification.
 *
 * Naming convention:
 * - Lowercase sequences specify intrinsic rotations
 *   (rotations about a moving frame).
 * - Uppercase sequences specify extrinsic rotations
 *   (rotations about a fixed frame).
 *
 * Examples:
 * - xyz : intrinsic roll-pitch-yaw
 * - ZYX : extrinsic yaw-pitch-roll
 *
 * Equivalence:
 * - Extrinsic XYZ(a, b, c) is equivalent to intrinsic zyx(c, b, a).
 */
enum class AngleSequence
{
    /* Intrinsic (lowercase) */
    xyx, xyz, xzx, xzy,
    yxy, yxz, yzx, yzy,
    zxy, zxz, zyx, zyz,

    /* Extrinsic (uppercase) */
    XYX, XYZ, XZX, XZY,
    YXY, YXZ, YZX, YZY,
    ZXY, ZXZ, ZYX, ZYZ
};

/**
 * @brief Check if an Euler angle sequence is intrinsic (rotations about moving axes).
 *
 * @param seq Euler angle sequence.
 * @return true if intrinsic, false if extrinsic.
 */
bool isIntrinsic(AngleSequence seq);

/**
 * @brief Check if an Euler angle sequence is a Tait-Bryan sequence.
 *
 * @param seq Euler angle sequence.
 * @return true if Tait-Bryan, false if proper Euler.
 */
bool isTaitBryan(AngleSequence seq);

/**
 * @brief Get the axis order (as integers 0, 1, 2 for X, Y, Z) for a given Euler sequence.
 *
 * @param seq Euler angle sequence.
 * @return Vector of three axis indices representing the rotation order.
 */
Vector3i sequenceAxisOrder(AngleSequence seq);

/**
 * @brief Convert an axis index (0=X, 1=Y, 2=Z) to a unit vector.
 *
 * @param axis Axis index.
 * @return Corresponding unit vector (X, Y, or Z).
 */
Vector3f sequenceAxisToVec(int axis);

/**
 * @brief Three-dimensional rotation.
 *
 * This class represents a mathematical 3D rotation using a quaternion
 * as the internal canonical representation.
 */
class Rotation
{
public:
    /**
     * @brief Create an identity rotation.
     *
     * @return Identity rotation.
     */
    static Rotation identity();

    /**
     * @brief Construct a rotation from a quaternion.
     *
     * The quaternion follows the Eigen convention:
     * (x, y, z, w).
     *
     * @param q Input quaternion.
     * @return Rotation constructed from the quaternion.
     */
    static Rotation fromQuaternion(const Quaternionf& q);

    /**
     * @brief Construct a rotation from a direction cosine matrix.
     *
     * @param R 3x3 rotation matrix.
     * @return Rotation constructed from the matrix.
     */
    static Rotation fromDCM(const Matrix3f& R);

    /**
     * @brief Construct a rotation from Euler angles.
     *
     * The capitalization of the angle sequence defines whether the
     * rotation is intrinsic (lowercase) or extrinsic (uppercase).
     *
     * @param angles Euler angles.
     * @param seq Euler angle sequence.
     * @param units Units of the angle values.
     * @return Rotation constructed from Euler angles.
     */
    static Rotation fromEuler(const Vector3f&     angles,
                              AngleSequence seq   = AngleSequence::ZYX,
                              AngleUnit     units = AngleUnit::Radians);

    /**
     * @brief Get the rotation as a quaternion.
     *
     * @return Quaternion representation (x, y, z, w).
     */
    Quaternionf asQuaternion() const;

    /**
     * @brief Get the rotation as a direction cosine matrix.
     *
     * @return 3x3 rotation matrix.
     */
    Matrix3f asDCM() const;

    /**
     * @brief Get the rotation as Euler angles.
     *
     * @param seq Euler angle sequence.
     * @param units Units of the returned angles.
     * @return Euler angles in specified units.
     */
    Vector3f asEuler(AngleSequence seq,
                     AngleUnit     units = AngleUnit::Radians) const;

    /**
     * @brief Compose two rotations.
     *
     * The right-hand-side rotation is applied first.
     *
     * @param rhs Right-hand-side rotation.
     * @return Composed rotation.
     */
    Rotation operator*(const Rotation& rhs) const;

    /**
     * @brief Apply the rotation to a vector (float).
     *
     * @param v Input vector.
     * @return Rotated vector.
     */
    Vector3f operator*(const Vector3f& v) const;

    /**
     * @brief Apply the rotation to a vector (double).
     *
     * @param v Input vector.
     * @return Rotated vector.
     */
    Vector3d operator*(const Vector3d& v) const;

    /**
     * @brief Apply the rotation to a vector.
     *
     * @param v Input vector.
     * @return Rotated vector.
     */
    Vector3f apply(const Vector3f& v) const;

    /**
     * @brief Get the inverse rotation.
     *
     * @return Inverse rotation.
     */
    Rotation inverse() const;

    /**
     * @brief Normalize the internal quaternion representation.
     *
     * Ensures the quaternion has unit length.
     */
    void normalize();

private:
    /**
     * @brief Canonical quaternion representation.
     *
     * Stored in Eigen order: (x, y, z, w).
     */
    Quaternionf q_;
};

/**
 * @brief Three-dimensional rigid body pose.
 *
 * Represents a 3D rigid transformation consisting of a rotation and
 * a translation. Internally stored as an Eigen::Isometry3f.
 */
class Pose
{
public:
    /**
     * @brief Create an identity pose.
     *
     * Identity pose corresponds to no rotation and zero translation.
     *
     * @return Identity pose.
     */
    static Pose identity();

    /**
     * @brief Construct a pose from a rotation and translation.
     *
     * @param rotation Rotation component.
     * @param translation Translation vector.
     * @return Constructed pose.
     */
    static Pose fromRotationTranslation(const Rotation& rotation,
                                        const Vector3f& translation);

    /**
     * @brief Get the rotation component.
     *
     * @return Rotation component.
     */
    Rotation rotation() const;

    /**
     * @brief Get the translation component.
     *
     * @return Translation vector.
     */
    Vector3f translation() const;

    /**
     * @brief Set the rotation component.
     *
     * @param rotation New rotation.
     */
    void setRotation(const Rotation& rotation);

    /**
     * @brief Set the translation component.
     *
     * @param translation New translation.
     */
    void setTranslation(const Vector3f& translation);

    /**
     * @brief Get the pose as an Eigen isometry.
     *
     * @return Isometry representation.
     */
    Isometry3f asIsometry() const;

    /**
     * @brief Get the pose as a homogeneous transformation matrix.
     *
     * @return 4x4 transformation matrix.
     */
    Matrix4f asMatrix() const;

    /**
     * @brief Compose two poses.
     *
     * The right-hand-side pose is applied first.
     *
     * @param rhs Right-hand-side pose.
     * @return Composed pose.
     */
    Pose operator*(const Pose& rhs) const;

    /**
     * @brief Apply the pose to a point.
     *
     * @param p Input point.
     * @return Transformed point.
     */
    Vector3f operator*(const Vector3f& p) const;

    /**
     * @brief Apply the pose to a point.
     *
     * @param p Input point.
     * @return Transformed point.
     */
    Vector3d operator*(const Vector3d& p) const;

    /**
     * @brief Apply the pose to a point.
     *
     * @param p Input point.
     * @return Transformed point.
     */
    Vector3f apply(const Vector3f& p) const;

    /**
     * @brief Get the inverse pose.
     *
     * @return Inverse pose.
     */
    Pose inverse() const;

    /**
     * @brief Apply a local-frame rotation to the pose.
     *
     * @param rotation Rotation to apply.
     */
    void rotate(const Rotation& rotation);

    /**
     * @brief Apply a world-frame rotation to the pose.
     *
     * @param rotation Rotation to apply.
     */
    void prerotate(const Rotation& rotation);

    /**
     * @brief Apply a local-frame translation to the pose.
     *
     * @param translation Translation to apply.
     */
    void translate(const Vector3f& translation);

    /**
     * @brief Apply a world-frame translation to the pose.
     *
     * @param translation Translation to apply.
     */
    void pretranslate(const Vector3f& translation);

private:
    /**
     * @brief Canonical rigid-body transform representation.
     */
    Isometry3f T_;
};
