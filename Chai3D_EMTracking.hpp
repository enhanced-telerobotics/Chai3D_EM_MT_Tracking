#pragma once

#include "chai3d.h"
#include "VPcmdIF.h"
#include "VPtrace.h"

#include <cstdint>

namespace chai3d_tracking {

class EMTracker
{
public:
    EMTracker();
    ~EMTracker();

    EMTracker(const EMTracker&) = delete;
    EMTracker& operator=(const EMTracker&) = delete;

    bool connect();
    void disconnect();
    bool configure(int frameRateEnum = -1, bool enableTimestamp = true);
    bool start();
    bool stop();
    bool update();

    bool getSensorPose(int sensorIndex, chai3d::cVector3d& pos_m, chai3d::cMatrix3d& rot);
    bool getSensorPoseRaw(int sensorIndex, PNODATA& out);
    bool getSensor2InSensor1(chai3d::cVector3d& pos_m, chai3d::cMatrix3d& rot);

    bool boresightSensor1();
    bool boresightSensor2();
    bool clearBoresightSensor1();

    void setPositionOffset(const chai3d::cVector3d& offset_m);
    chai3d::cVector3d positionOffset() const;

private:
    struct MYPNOTYPE {
        SEUPNO seupno;
        SENFRAMEDATA sarr[SENSORS_PER_SEU];
    };

    static constexpr uint16_t kViperPid = 0xBF01;
    static constexpr int kTraceLevel = VPCMD_TRACE_3_NORMALIO;

    vpcmd_context ctx_{};
    vpdev_hnd hnd_{};
    UNITS_CONFIG config_{};
    vpFrameInfo lastFrame_{};
    bool haveFrame_{ false };
    bool connected_{ false };
    bool traceMode_{ true };
    int traceLevel_{ kTraceLevel };
    chai3d::cVector3d posOffset_{ 0.0, 0.0, 0.0 };

    void displayError(int32_t err, const char* msg);
    PNODATA grabFramePNO(MYPNOTYPE* pv, uint32_t s_index);
    double positionScaleToMeters() const;
    bool boresightSensor(int sensorID);
    bool clearBoresightSensor(int sensorID);

    static chai3d::cMatrix3d quaternionToMatrix(const chai3d::cQuaternion& q);
    static chai3d::cMatrix3d matrixTranspose(const chai3d::cMatrix3d& M);
    static chai3d::cVector3d matrixVectorMultiply(const chai3d::cMatrix3d& M, const chai3d::cVector3d& v);
    static chai3d::cQuaternion quaternionConjugate(const chai3d::cQuaternion& q);
    static chai3d::cQuaternion quaternionMultiply(const chai3d::cQuaternion& q1, const chai3d::cQuaternion& q2);
    PNODATA convertToSensor1Frame(const PNODATA& sensor1, const PNODATA& sensor2);
};

} // namespace chai3d_tracking
