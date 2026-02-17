#pragma once

#include "chai3d.h"
#include "../MicronTrackerWrapper.hpp"

#include <string>

namespace chai3d_tracking {

class MTTracker
{
public:
    enum class MarkerType { Finger, Bot, Actuator, Top };

    MTTracker();

    MTTracker(const MTTracker&) = delete;
    MTTracker& operator=(const MTTracker&) = delete;

    bool init(const std::string& mtHome = {});
    bool update();
    bool initBaseReference();
    bool getMarkerTransform(const std::string& markerName, chai3d::cTransform& out);

    bool setCalibrationSample(MarkerType type);
    bool finalizeRigidCalibration();
    bool calibrationValid() const;

    bool saveCalibration(const std::string& filename) const;
    bool loadCalibration(const std::string& filename);

    bool computeTopInBotFromMarkers(chai3d::cVector3d& top_in_bot_m);
    bool computeTopInBot(const chai3d::cTransform& finger,
        const chai3d::cTransform& actuator,
        chai3d::cVector3d& top_in_bot_m);

    void startZeroCalibration(int sampleCount = 10, double h0_m = 0.02945);
    bool updateZeroCalibration(const chai3d::cVector3d& top_in_bot_raw_m);
    bool zeroCalibrationValid() const;
    chai3d::cVector3d applyZeroOffset(const chai3d::cVector3d& top_in_bot_raw_m) const;
    chai3d::cVector3d toControlFrameMm(const chai3d::cVector3d& top_in_bot_m, bool round_0p1mm = true) const;

private:
    const char* markerName(MarkerType type) const;
    chai3d::cTransform transformCameraToBase(const double camPos[3], const double camRot[9]) const;

    mtw::MicronTracker mt_;
    bool available_{ false };
    bool baseValid_{ false };

    chai3d::cTransform camera_T_base_;
    chai3d::cTransform base_offset_;

    chai3d::cTransform calibFinger_;
    chai3d::cTransform calibBot_;
    chai3d::cTransform calibActuator_;
    chai3d::cTransform calibTop_;
    bool calibFingerValid_{ false };
    bool calibBotValid_{ false };
    bool calibActuatorValid_{ false };
    bool calibTopValid_{ false };

    bool calibrationValid_{ false };
    chai3d::cVector3d T_finger_to_bot_pos_;
    chai3d::cMatrix3d T_finger_to_bot_rot_;
    chai3d::cVector3d T_actuator_to_top_pos_;
    chai3d::cMatrix3d T_actuator_to_top_rot_;
    chai3d::cVector3d calibTopInBotRef_;

    bool zeroMode_{ false };
    bool zeroValid_{ false };
    int zeroSnapCount_{ 0 };
    int zeroSnapTarget_{ 10 };
    chai3d::cVector3d zeroAccumPos_{ 0.0, 0.0, 0.0 };
    chai3d::cVector3d zeroOffset_{ 0.0, 0.0, 0.0 };
    double h0_m_{ 0.02945 };
};

} // namespace chai3d_tracking
