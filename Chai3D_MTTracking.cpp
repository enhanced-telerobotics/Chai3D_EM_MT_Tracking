#include "Chai3D_MTTracking.hpp"

#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>

namespace chai3d_tracking {

MTTracker::MTTracker()
    : base_offset_(
        chai3d::cVector3d(0.0, 0.0, 0.0),
        chai3d::cMatrix3d(
            0.0, 1.0, 0.0,
            1.0, 0.0, 0.0,
            0.0, 0.0, -1.0))
{
}

bool MTTracker::init(const std::string& mtHome)
{
    try
    {
        mt_.init(mtHome);
        available_ = true;
        return true;
    }
    catch (const std::exception& e)
    {
        std::cerr << "[MT] init failed: " << e.what() << std::endl;
        available_ = false;
        return false;
    }
}

bool MTTracker::update()
{
    if (!available_) return false;
    return mt_.update();
}

bool MTTracker::initBaseReference()
{
    if (!available_) return false;
    if (!mt_.update()) return false;

    mtw::Pose base;
    if (!mt_.getPoseAndRotMat("base", base)) return false;

    chai3d::cVector3d pos(base.pos[0] * 0.001, base.pos[1] * 0.001, base.pos[2] * 0.001);
    chai3d::cMatrix3d rot(
        base.rot[0], base.rot[1], base.rot[2],
        base.rot[3], base.rot[4], base.rot[5],
        base.rot[6], base.rot[7], base.rot[8]);

    camera_T_base_.set(pos, rot);
    camera_T_base_ = camera_T_base_ * base_offset_;
    baseValid_ = true;
    return true;
}

bool MTTracker::getMarkerTransform(const std::string& markerName, chai3d::cTransform& out)
{
    if (!available_ || !baseValid_) return false;
    if (!mt_.update()) return false;

    mtw::Pose pose;
    if (!mt_.getPoseAndRotMat(markerName, pose)) return false;
    out = transformCameraToBase(pose.pos, pose.rot);
    return true;
}

bool MTTracker::setCalibrationSample(MarkerType type)
{
    chai3d::cTransform T;
    if (!getMarkerTransform(markerName(type), T)) return false;

    switch (type)
    {
    case MarkerType::Finger: calibFinger_ = T; calibFingerValid_ = true; break;
    case MarkerType::Bot: calibBot_ = T; calibBotValid_ = true; break;
    case MarkerType::Actuator: calibActuator_ = T; calibActuatorValid_ = true; break;
    case MarkerType::Top: calibTop_ = T; calibTopValid_ = true; break;
    default: return false;
    }
    return true;
}

bool MTTracker::finalizeRigidCalibration()
{
    if (!calibFingerValid_ || !calibBotValid_ || !calibActuatorValid_ || !calibTopValid_)
    {
        return false;
    }

    chai3d::cTransform world_T_finger = calibFinger_;
    chai3d::cTransform world_T_bot = calibBot_;
    chai3d::cTransform finger_T_world = world_T_finger; finger_T_world.invert();
    chai3d::cTransform finger_T_bot = finger_T_world * world_T_bot;
    T_finger_to_bot_pos_ = finger_T_bot.getLocalPos();
    T_finger_to_bot_rot_ = finger_T_bot.getLocalRot();

    chai3d::cTransform world_T_actuator = calibActuator_;
    chai3d::cTransform world_T_top = calibTop_;
    chai3d::cTransform actuator_T_world = world_T_actuator; actuator_T_world.invert();
    chai3d::cTransform actuator_T_top = actuator_T_world * world_T_top;
    T_actuator_to_top_pos_ = actuator_T_top.getLocalPos();
    T_actuator_to_top_rot_ = actuator_T_top.getLocalRot();

    chai3d::cTransform bot_T_world = world_T_bot; bot_T_world.invert();
    chai3d::cTransform bot_T_top = bot_T_world * world_T_top;
    calibTopInBotRef_ = bot_T_top.getLocalPos();

    calibrationValid_ = true;
    return true;
}

bool MTTracker::calibrationValid() const
{
    return calibrationValid_;
}

bool MTTracker::saveCalibration(const std::string& filename) const
{
    if (!calibrationValid_) return false;

    std::ofstream file(filename);
    if (!file.is_open()) return false;

    file << "# Finger to Bot Transform\n";
    file << "finger_to_bot_pos "
        << T_finger_to_bot_pos_.x() << " "
        << T_finger_to_bot_pos_.y() << " "
        << T_finger_to_bot_pos_.z() << "\n";

    file << "finger_to_bot_rot ";
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            file << T_finger_to_bot_rot_(i, j) << " ";
        }
    }
    file << "\n";

    file << "# Actuator to Top Transform\n";
    file << "actuator_to_top_pos "
        << T_actuator_to_top_pos_.x() << " "
        << T_actuator_to_top_pos_.y() << " "
        << T_actuator_to_top_pos_.z() << "\n";

    file << "actuator_to_top_rot ";
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            file << T_actuator_to_top_rot_(i, j) << " ";
        }
    }
    file << "\n";

    return true;
}

bool MTTracker::loadCalibration(const std::string& filename)
{
    std::ifstream file(filename);
    if (!file.is_open()) return false;

    try
    {
        std::string line;
        while (std::getline(file, line))
        {
            if (line.empty() || line[0] == '#') continue;

            std::istringstream iss(line);
            std::string key;
            iss >> key;

            if (key == "finger_to_bot_pos")
            {
                double x, y, z;
                iss >> x >> y >> z;
                T_finger_to_bot_pos_.set(x, y, z);
            }
            else if (key == "finger_to_bot_rot")
            {
                for (int i = 0; i < 3; ++i)
                {
                    for (int j = 0; j < 3; ++j)
                    {
                        iss >> T_finger_to_bot_rot_(i, j);
                    }
                }
            }
            else if (key == "actuator_to_top_pos")
            {
                double x, y, z;
                iss >> x >> y >> z;
                T_actuator_to_top_pos_.set(x, y, z);
            }
            else if (key == "actuator_to_top_rot")
            {
                for (int i = 0; i < 3; ++i)
                {
                    for (int j = 0; j < 3; ++j)
                    {
                        iss >> T_actuator_to_top_rot_(i, j);
                    }
                }
            }
        }
    }
    catch (...)
    {
        return false;
    }

    calibrationValid_ = true;
    return true;
}

bool MTTracker::computeTopInBotFromMarkers(chai3d::cVector3d& top_in_bot_m)
{
    chai3d::cTransform finger, actuator;
    if (!getMarkerTransform("finger", finger)) return false;
    if (!getMarkerTransform("actuator", actuator)) return false;
    return computeTopInBot(finger, actuator, top_in_bot_m);
}

bool MTTracker::computeTopInBot(const chai3d::cTransform& finger,
    const chai3d::cTransform& actuator,
    chai3d::cVector3d& top_in_bot_m)
{
    if (!calibrationValid_) return false;

    chai3d::cTransform T_finger_to_bot(T_finger_to_bot_pos_, T_finger_to_bot_rot_);
    chai3d::cTransform T_actuator_to_top(T_actuator_to_top_pos_, T_actuator_to_top_rot_);

    chai3d::cTransform world_T_bot = finger * T_finger_to_bot;
    chai3d::cTransform world_T_top = actuator * T_actuator_to_top;

    chai3d::cTransform bot_T_world(world_T_bot);
    bot_T_world.invert();
    chai3d::cTransform bot_T_top = bot_T_world * world_T_top;
    top_in_bot_m = bot_T_top.getLocalPos();

    return true;
}

void MTTracker::startZeroCalibration(int sampleCount, double h0_m)
{
    zeroMode_ = true;
    zeroValid_ = false;
    zeroSnapTarget_ = sampleCount;
    zeroSnapCount_ = 0;
    zeroAccumPos_.set(0.0, 0.0, 0.0);
    h0_m_ = h0_m;
}

bool MTTracker::updateZeroCalibration(const chai3d::cVector3d& top_in_bot_raw_m)
{
    if (!zeroMode_) return false;

    zeroAccumPos_ += top_in_bot_raw_m;
    ++zeroSnapCount_;

    if (zeroSnapCount_ >= zeroSnapTarget_)
    {
        chai3d::cVector3d avgPos = -zeroAccumPos_ / static_cast<double>(zeroSnapTarget_);
        zeroOffset_.set(avgPos.x(), avgPos.y(), -h0_m_ + avgPos.z());
        zeroValid_ = true;
        zeroMode_ = false;
        return true;
    }

    return false;
}

bool MTTracker::zeroCalibrationValid() const
{
    return zeroValid_;
}

chai3d::cVector3d MTTracker::applyZeroOffset(const chai3d::cVector3d& top_in_bot_raw_m) const
{
    if (!zeroValid_) return top_in_bot_raw_m;
    return top_in_bot_raw_m + zeroOffset_;
}

chai3d::cVector3d MTTracker::toControlFrameMm(const chai3d::cVector3d& top_in_bot_m, bool round_0p1mm) const
{
    chai3d::cVector3d v(
        top_in_bot_m.x() * 1000.0,
        top_in_bot_m.y() * 1000.0,
        -top_in_bot_m.z() * 1000.0);

    if (round_0p1mm)
    {
        v.set(
            std::round(v.x() * 10.0) / 10.0,
            std::round(v.y() * 10.0) / 10.0,
            std::round(v.z() * 10.0) / 10.0);
    }

    return v;
}

const char* MTTracker::markerName(MarkerType type) const
{
    switch (type)
    {
    case MarkerType::Finger: return "finger";
    case MarkerType::Bot: return "bot";
    case MarkerType::Actuator: return "actuator";
    case MarkerType::Top: return "top";
    default: return "";
    }
}

chai3d::cTransform MTTracker::transformCameraToBase(const double camPos[3], const double camRot[9]) const
{
    chai3d::cTransform baseInv(camera_T_base_);
    baseInv.invert();

    chai3d::cVector3d pos(camPos[0] * 0.001, camPos[1] * 0.001, camPos[2] * 0.001);
    chai3d::cMatrix3d rot(
        camRot[0], camRot[1], camRot[2],
        camRot[3], camRot[4], camRot[5],
        camRot[6], camRot[7], camRot[8]);

    chai3d::cTransform T_cam(pos, rot);
    chai3d::cTransform base_T_marker = baseInv * T_cam;
    return base_T_marker;
}

} // namespace chai3d_tracking
