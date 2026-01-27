#include "ArduHelpers.h"
#include "Pose.h"

bool isIntrinsic(AngleSequence seq)
{
    switch (seq)
    {
        case AngleSequence::xyx:
        case AngleSequence::xyz:
        case AngleSequence::xzx:
        case AngleSequence::xzy:
        case AngleSequence::yxy:
        case AngleSequence::yxz:
        case AngleSequence::yzx:
        case AngleSequence::yzy:
        case AngleSequence::zxy:
        case AngleSequence::zxz:
        case AngleSequence::zyx:
        case AngleSequence::zyz:
            return true;

        default:
            return false;
    }
}

bool isTaitBryan(AngleSequence seq)
{
    switch (seq)
    {
        case AngleSequence::xyz:
        case AngleSequence::xzy:
        case AngleSequence::yxz:
        case AngleSequence::yzx:
        case AngleSequence::zxy:
        case AngleSequence::zyx:
        case AngleSequence::XYZ:
        case AngleSequence::XZY:
        case AngleSequence::YXZ:
        case AngleSequence::YZX:
        case AngleSequence::ZXY:
        case AngleSequence::ZYX:
            return true;

        default:
            return false;
    }
}

Vector3i sequenceAxisOrder(AngleSequence seq)
{
    switch (seq)
    {
        case AngleSequence::xyx:
        case AngleSequence::XYX:
            return {0, 1, 0};

        case AngleSequence::xyz:
        case AngleSequence::XYZ:
            return {0, 1, 2};

        case AngleSequence::xzx:
        case AngleSequence::XZX:
            return {0, 2, 0};

        case AngleSequence::xzy:
        case AngleSequence::XZY:
            return {0, 2, 1};

        case AngleSequence::yxy:
        case AngleSequence::YXY:
            return {1, 0, 1};

        case AngleSequence::yxz:
        case AngleSequence::YXZ:
            return {1, 0, 2};

        case AngleSequence::yzx:
        case AngleSequence::YZX:
            return {1, 2, 0};

        case AngleSequence::yzy:
        case AngleSequence::YZY:
            return {1, 2, 1};

        case AngleSequence::zxy:
        case AngleSequence::ZXY:
            return {2, 0, 1};

        case AngleSequence::zxz:
        case AngleSequence::ZXZ:
            return {2, 0, 2};

        case AngleSequence::zyx:
        case AngleSequence::ZYX:
            return {2, 1, 0};

        case AngleSequence::zyz:
        case AngleSequence::ZYZ:
            return {2, 1, 2};
    }

    // Should be unreachable if enum is exhaustive
    return {0, 0, 0};
}

Vector3f sequenceAxisToVec(int axis)
{
    switch (axis)
    {
        case 0:
            return Vector3f::UnitX();

        case 1:
            return Vector3f::UnitY();

        case 2:
            return Vector3f::UnitZ();
    }

    // Should be unreachable
    return Vector3f::UnitX();
}

Rotation Rotation::identity()
{
    Rotation r;
    r.q_ = Quaternionf::Identity();
    return r;
}

Rotation Rotation::fromQuaternion(const Quaternionf& q)
{
    Rotation r;
    r.q_ = q.normalized();
    return r;
}

Rotation Rotation::fromDCM(const Matrix3f& R)
{
    Rotation r;
    r.q_ = Quaternionf(R);
    r.q_.normalize();
    return r;
}

Rotation Rotation::fromEuler(const Vector3f& angles, AngleSequence seq, AngleUnit units)
{
    Vector3f ang = angles;

    if (units == AngleUnit::Degrees)
        ang *= F_DEG_TO_RAD;

    bool intrinsic = isIntrinsic(seq);
    auto axisOrder = sequenceAxisOrder(seq);

    Matrix3f R = Matrix3f::Identity();

    if (intrinsic)
    {
        R = AngleAxisf(ang(2), sequenceAxisToVec(axisOrder(2))).toRotationMatrix() *
            AngleAxisf(ang(1), sequenceAxisToVec(axisOrder(1))).toRotationMatrix() *
            AngleAxisf(ang(0), sequenceAxisToVec(axisOrder(0))).toRotationMatrix();
    }
    else
    {
        R = AngleAxisf(ang(0), sequenceAxisToVec(axisOrder(0))).toRotationMatrix() *
            AngleAxisf(ang(1), sequenceAxisToVec(axisOrder(1))).toRotationMatrix() *
            AngleAxisf(ang(2), sequenceAxisToVec(axisOrder(2))).toRotationMatrix();
    }

    return fromDCM(R);
}

Quaternionf Rotation::asQuaternion() const
{
    return q_;
}

Matrix3f Rotation::asDCM() const
{
    return q_.toRotationMatrix();
}

// https://doi.org/10.1371/journal.pone.0276302
Vector3f Rotation::asEuler(AngleSequence seq, AngleUnit units) const
{
    bool intrinsic = isIntrinsic(seq);
    bool taitBryan = isTaitBryan(seq);
    auto axisOrder = sequenceAxisOrder(seq);

    constexpr float eps = 1e-6f;

    float    a = q_.w();
    Vector3f v = q_.vec();
    
    float    theta1, theta2, theta3;
    Vector3f euler;

    if (taitBryan)
    {
        Vector3f e1;
        Vector3f e2;
        Vector3f e3;

        // Convert intrinsic → extrinsic
        if (intrinsic)
        {
            e1 = sequenceAxisToVec(axisOrder(2));
            e2 = sequenceAxisToVec(axisOrder(1));
            e3 = sequenceAxisToVec(axisOrder(0));
        }
        else
        {
            e1 = sequenceAxisToVec(axisOrder(0));
            e2 = sequenceAxisToVec(axisOrder(1));
            e3 = sequenceAxisToVec(axisOrder(2));
        }

        float b = v.dot(e1);
        float c = v.dot(e2);
        float d = v.dot(e3);

        theta2 = asinf(2.0f * (a*c - b*d));

        if (fabsf(cosf(theta2)) < eps)
        {
            // Gimbal lock
            theta1 = 0.0f;
            theta3 = atan2f(2.0f * (b*c + a*d),
                            a*a - b*b + c*c - d*d);
        }
        else
        {
            theta1 = atan2f(2.0f * (a*b + c*d),
                            a*a - b*b - c*c + d*d);

            theta3 = atan2f(2.0f * (a*d + b*c),
                            a*a + b*b - c*c - d*d);
        }
    }
    else
    {
        Vector3f e   = sequenceAxisToVec(axisOrder(0));
        Vector3f ep  = sequenceAxisToVec(axisOrder(1));
        Vector3f epp = e.cross(ep);

        float b = v.dot(e);
        float c = v.dot(ep);
        float d = v.dot(epp);

        float x = 2.0f*(a*a + b*b) - 1.0f;
        x = fminf(1.0f, fmaxf(-1.0f, x)); // Clamp x to [-1, 1]

        theta2 = acosf(x);

        // Handle singularities
        if (fabsf(theta2) < eps)
        {
            // theta2 = 0
            theta1 = 0.0f;
            theta3 = 2.0f * atan2f(b, a);
        }
        else if (fabsf(theta2 - F_PI) < eps)
        {
            // theta2 = pi
            theta1 = 0.0f;
            theta3 = 2.0f * atan2f(d, c);
        }
        else
        {
            float theta_plus  = atan2f(b, a);
            float theta_minus = atan2f(d, c);

            theta1 = theta_plus - theta_minus;
            theta3 = theta_plus + theta_minus;
        }
    }

    euler << theta1, theta2, theta3;

    if (units == AngleUnit::Degrees)
        euler *= F_RAD_TO_DEG;

    return euler;
}

Rotation Rotation::operator*(const Rotation& rhs) const
{
    Rotation r;
    r.q_ = q_ * rhs.q_;
    return r;
}

Vector3f Rotation::operator*(const Vector3f& v) const
{
    return q_ * v;
}

Vector3d Rotation::operator*(const Vector3d& v) const
{
    Quaterniond q = q_.cast<double>();
    return q * v;
}

Vector3f Rotation::apply(const Vector3f& v) const
{
    return q_ * v;
}

Rotation Rotation::inverse() const
{
    Rotation r;
    r.q_ = q_.conjugate();
    return r;
}

void Rotation::normalize()
{
    q_.normalize();
}

Pose Pose::identity()
{
    Pose p;
    p.T_ = Isometry3f::Identity();
    return p;
}

Pose Pose::fromRotationTranslation(const Rotation& rotation,
                                   const Vector3f& translation)
{
    Pose p;
    p.T_ = Isometry3f::Identity();
    p.T_.linear()      = rotation.asDCM();
    p.T_.translation() = translation;
    return p;
}

Rotation Pose::rotation() const
{
    return Rotation::fromDCM(T_.linear());
}

Vector3f Pose::translation() const
{
    return T_.translation();
}

void Pose::setRotation(const Rotation& rotation)
{
    T_.linear() = rotation.asDCM();
}

void Pose::setTranslation(const Vector3f& translation)
{
    T_.translation() = translation;
}

Isometry3f Pose::asIsometry() const
{
    return T_;
}

Matrix4f Pose::asMatrix() const
{
    return T_.matrix();
}

Pose Pose::operator*(const Pose& rhs) const
{
    Pose result;
    result.T_ = T_ * rhs.T_;
    return result;
}

Vector3f Pose::operator*(const Vector3f& p) const
{
    return T_ * p;
}

Vector3d Pose::operator*(const Vector3d& p) const
{
    Isometry3d T = T_.cast<double>();
    return T * p;
}

Vector3f Pose::apply(const Vector3f& p) const
{
    return T_ * p;
}

Pose Pose::inverse() const
{
    Pose inv;
    inv.T_ = T_.inverse();
    return inv;
}

void Pose::rotate(const Rotation& rotation)
{
    T_.rotate(rotation.asDCM());
}

void Pose::prerotate(const Rotation& rotation)
{
    T_ = Isometry3f(rotation.asDCM()) * T_;
}

void Pose::translate(const Vector3f& translation)
{
    T_.translate(translation);
}

void Pose::pretranslate(const Vector3f& translation)
{
    T_.pretranslate(translation);
}
