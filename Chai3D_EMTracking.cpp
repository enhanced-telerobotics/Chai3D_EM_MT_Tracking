#include "Chai3D_EMTracking.hpp"

#include <cstring>
#include <iostream>

namespace chai3d_tracking {

EMTracker::EMTracker()
{
    std::memset(&ctx_, 0, sizeof(ctx_));
    std::memset(&hnd_, 0, sizeof(hnd_));
    std::memset(&config_, 0, sizeof(config_));
    config_.pos_units = POS_CM;
    config_.ori_units = ORI_QUATERNION;
}

EMTracker::~EMTracker()
{
    stop();
    disconnect();
}

bool EMTracker::connect()
{
    int r = 0;
    vpcmdif_trace(traceMode_ ? traceLevel_ : 0);
    if ((r = vpcmdif_init(ctx_)) != 0)
    {
        displayError(r, "vpcmdif_init");
        return false;
    }

    if ((r = vpctx_connectusb(ctx_, hnd_, kViperPid)) != 0)
    {
        displayError(r, "vpctx_connectusb");
        return false;
    }

    connected_ = true;
    return true;
}

void EMTracker::disconnect()
{
    if (!connected_) return;
    int r = vpcmdif_release(ctx_);
    displayError(r, "vpcmdif_release");
    connected_ = false;
}

bool EMTracker::configure(int frameRateEnum, bool enableTimestamp)
{
    if (!connected_) return false;

    if (frameRateEnum < 0)
    {
        frameRateEnum = FR_240;
    }

    CFrameRateCfg cfrate;
    int r = vpcmd_dev_framerate(ctx_, hnd_, CMD_ACTION_GET, cfrate);
    if (r != 0)
    {
        displayError(r, "vpcmd_dev_framerate GET");
        return false;
    }

    cfrate.frame_rate = frameRateEnum;
    r = vpcmd_dev_framerate(ctx_, hnd_, CMD_ACTION_SET, cfrate);
    if (r != 0)
    {
        displayError(r, "vpcmd_dev_framerate SET");
        return false;
    }

    r = vpcmd_dev_units(ctx_, hnd_, CMD_ACTION_SET, &config_);
    if (r != 0)
    {
        displayError(r, "vpcmd_dev_units SET");
        return false;
    }

    if (enableTimestamp)
    {
        vpdev_tsenable(ctx_, hnd_, true);
    }

    return true;
}

bool EMTracker::start()
{
    if (!connected_) return false;
    int r = vpcmd_dev_contpno(ctx_, hnd_, CMD_ACTION_SET);
    if (r != 0)
    {
        displayError(r, "vpcmd_dev_contpno SET");
        return false;
    }
    return true;
}

bool EMTracker::stop()
{
    if (!connected_) return false;
    int r = vpcmd_dev_contpno(ctx_, hnd_, CMD_ACTION_RESET);
    if (r != 0)
    {
        displayError(r, "vpcmd_dev_contpno RESET");
        return false;
    }
    return true;
}

bool EMTracker::update()
{
    if (!connected_) return false;
    vpFrameInfo frame;
    int r = vpctx_dev_fifopnof(ctx_, hnd_, frame);
    if (r != 0)
    {
        if (r != E_CTXERR_NO_MORE_DATA)
        {
            displayError(r, "vpctx_dev_fifopnof");
        }
        return false;
    }
    if (frame.uiSize == 0 || frame.pF == nullptr) return false;
    lastFrame_ = frame;
    haveFrame_ = true;
    return true;
}

bool EMTracker::getSensorPose(int sensorIndex, chai3d::cVector3d& pos_m, chai3d::cMatrix3d& rot)
{
    if (!haveFrame_) return false;
    auto* pF = reinterpret_cast<MYPNOTYPE*>(&lastFrame_.pF[0]);
    if (!pF) return false;

    PNODATA pno = grabFramePNO(pF, static_cast<uint32_t>(sensorIndex));
    const double s = positionScaleToMeters();
    pos_m.set(pno.pos[0] * s, pno.pos[1] * s, pno.pos[2] * s);
    pos_m -= posOffset_;

    chai3d::cQuaternion q(pno.ori[0], pno.ori[1], pno.ori[2], pno.ori[3]);
    rot = quaternionToMatrix(q);
    return true;
}

bool EMTracker::getSensorPoseRaw(int sensorIndex, PNODATA& out)
{
    if (!haveFrame_) return false;
    auto* pF = reinterpret_cast<MYPNOTYPE*>(&lastFrame_.pF[0]);
    if (!pF) return false;
    out = grabFramePNO(pF, static_cast<uint32_t>(sensorIndex));
    return true;
}

bool EMTracker::getSensor2InSensor1(chai3d::cVector3d& pos_m, chai3d::cMatrix3d& rot)
{
    PNODATA s1{}, s2{};
    if (!getSensorPoseRaw(0, s1) || !getSensorPoseRaw(1, s2)) return false;

    PNODATA rel = convertToSensor1Frame(s1, s2);
    const double s = positionScaleToMeters();
    pos_m.set(rel.pos[0] * s, rel.pos[1] * s, rel.pos[2] * s);

    chai3d::cQuaternion q(rel.ori[0], rel.ori[1], rel.ori[2], rel.ori[3]);
    rot = quaternionToMatrix(q);
    return true;
}

bool EMTracker::boresightSensor1()
{
    return boresightSensor(0);
}

bool EMTracker::boresightSensor2()
{
    return boresightSensor(1);
}

bool EMTracker::clearBoresightSensor1()
{
    bool ok = clearBoresightSensor(0);
    posOffset_.set(0.0, 0.0, 0.0);
    return ok;
}

void EMTracker::setPositionOffset(const chai3d::cVector3d& offset_m)
{
    posOffset_ = offset_m;
}

chai3d::cVector3d EMTracker::positionOffset() const
{
    return posOffset_;
}

void EMTracker::displayError(int32_t err, const char* msg)
{
    if (err == 0) return;
    std::cout << msg << " : " << vpcmdif_errorStr(err) << std::endl;
}

PNODATA EMTracker::grabFramePNO(MYPNOTYPE* pv, uint32_t s_index)
{
    PNODATA currentPNO{};
    if (!pv) return currentPNO;
    SENFRAMEDATA* pSD = &(pv->sarr[s_index]);
    currentPNO.pos[0] = pSD->pno.pos[0];
    currentPNO.pos[1] = pSD->pno.pos[1];
    currentPNO.pos[2] = pSD->pno.pos[2];
    currentPNO.ori[0] = pSD->pno.ori[0];
    currentPNO.ori[1] = pSD->pno.ori[1];
    currentPNO.ori[2] = pSD->pno.ori[2];
    currentPNO.ori[3] = pSD->pno.ori[3];
    return currentPNO;
}

double EMTracker::positionScaleToMeters() const
{
    switch (config_.pos_units)
    {
    case POS_MM: return 0.001;
    case POS_METER: return 1.0;
    case POS_CM:
    default: return 0.01;
    }
}

bool EMTracker::boresightSensor(int sensorID)
{
    vpFrameInfo tmpFrame;
    const int maxTries = 50;
    const int sleepMs = 10;
    bool gotFrame = false;

    for (int i = 0; i < maxTries; ++i)
    {
        int ret = vpctx_dev_fifopnof(ctx_, hnd_, tmpFrame);
        if (ret == 0)
        {
            if (tmpFrame.uiSize > 0 && tmpFrame.pF != nullptr)
            {
                gotFrame = true;
                break;
            }
        }
        else if (ret != E_CTXERR_NO_MORE_DATA)
        {
            displayError(ret, "vpctx_dev_fifopnof (boresight)");
            return false;
        }
        chai3d::cSleepMs(sleepMs);
    }

    if (!gotFrame) return false;
    if (tmpFrame.uiSize == 0 || tmpFrame.pF == nullptr) return false;

    auto* pF = reinterpret_cast<MYPNOTYPE*>(&tmpFrame.pF[0]);
    if (!pF) return false;

    PNODATA pnoCur = grabFramePNO(pF, static_cast<uint32_t>(sensorID));
    double scale = positionScaleToMeters();
    chai3d::cVector3d pnoCurPos(
        pnoCur.pos[0] * scale,
        pnoCur.pos[1] * scale,
        pnoCur.pos[2] * scale);

    if (sensorID == 0)
    {
        posOffset_ = pnoCurPos;
    }

    CBoresightCfg newBore;
    std::memset(&newBore, 0, sizeof(newBore));
    newBore.Units() = static_cast<eViperOriUnits>(config_.ori_units);

    if (config_.ori_units == ORI_QUATERNION)
    {
        newBore.params[0] = 1.0f;
        newBore.params[1] = 0.0f;
        newBore.params[2] = 0.0f;
        newBore.params[3] = 0.0f;
    }
    else
    {
        newBore.params[0] = 0.0f;
        newBore.params[1] = 0.0f;
        newBore.params[2] = 0.0f;
        newBore.params[3] = 0.0f;
    }

    int r2 = vpcmd_sns_boresight(ctx_, hnd_, sensorID, CMD_ACTION_SET, newBore);
    if (r2 != 0)
    {
        displayError(r2, "vpcmd_sns_boresight SET");
        return false;
    }

    return true;
}

bool EMTracker::clearBoresightSensor(int sensorID)
{
    CBoresightCfg emptyBore;
    std::memset(&emptyBore, 0, sizeof(emptyBore));
    int r = vpcmd_sns_boresight(ctx_, hnd_, sensorID, CMD_ACTION_RESET, emptyBore);
    if (r != 0)
    {
        displayError(r, "vpcmd_sns_boresight RESET");
        return false;
    }
    return true;
}

chai3d::cMatrix3d EMTracker::quaternionToMatrix(const chai3d::cQuaternion& q)
{
    double w = q.w, x = q.x, y = q.y, z = q.z;
    chai3d::cMatrix3d R;
    R.set(
        1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
        2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
        2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)
    );
    return R;
}

chai3d::cMatrix3d EMTracker::matrixTranspose(const chai3d::cMatrix3d& M)
{
    return chai3d::cMatrix3d(
        M(0, 0), M(1, 0), M(2, 0),
        M(0, 1), M(1, 1), M(2, 1),
        M(0, 2), M(1, 2), M(2, 2)
    );
}

chai3d::cVector3d EMTracker::matrixVectorMultiply(const chai3d::cMatrix3d& M, const chai3d::cVector3d& v)
{
    return chai3d::cVector3d(
        M(0, 0) * v.x() + M(0, 1) * v.y() + M(0, 2) * v.z(),
        M(1, 0) * v.x() + M(1, 1) * v.y() + M(1, 2) * v.z(),
        M(2, 0) * v.x() + M(2, 1) * v.y() + M(2, 2) * v.z()
    );
}

chai3d::cQuaternion EMTracker::quaternionConjugate(const chai3d::cQuaternion& q)
{
    return chai3d::cQuaternion(q.w, -q.x, -q.y, -q.z);
}

chai3d::cQuaternion EMTracker::quaternionMultiply(const chai3d::cQuaternion& q1, const chai3d::cQuaternion& q2)
{
    return chai3d::cQuaternion(
        q1.w * q2.w - q1.x * q2.x - q1.y * q2.y - q1.z * q2.z,
        q1.w * q2.x + q1.x * q2.w + q1.y * q2.z - q1.z * q2.y,
        q1.w * q2.y - q1.x * q2.z + q1.y * q2.w + q1.z * q2.x,
        q1.w * q2.z + q1.x * q2.y - q1.y * q2.x + q1.z * q2.w
    );
}

PNODATA EMTracker::convertToSensor1Frame(const PNODATA& sensor1, const PNODATA& sensor2)
{
    PNODATA result{};
    chai3d::cVector3d pos1(sensor1.pos[0], sensor1.pos[1], sensor1.pos[2]);
    chai3d::cVector3d pos2(sensor2.pos[0], sensor2.pos[1], sensor2.pos[2]);

    chai3d::cQuaternion q1(sensor1.ori[0], sensor1.ori[1], sensor1.ori[2], sensor1.ori[3]);
    chai3d::cQuaternion q2(sensor2.ori[0], sensor2.ori[1], sensor2.ori[2], sensor2.ori[3]);

    chai3d::cMatrix3d q1_rot = quaternionToMatrix(q1);
    chai3d::cMatrix3d q1_rot_inv = matrixTranspose(q1_rot);

    chai3d::cVector3d pos_diff = pos2 - pos1;
    chai3d::cVector3d pos_rel = matrixVectorMultiply(q1_rot_inv, pos_diff);

    chai3d::cQuaternion q1_inv = quaternionConjugate(q1);
    chai3d::cQuaternion q_rel = quaternionMultiply(q1_inv, q2);

    result.pos[0] = pos_rel.x();
    result.pos[1] = pos_rel.y();
    result.pos[2] = pos_rel.z();
    result.ori[0] = q_rel.w;
    result.ori[1] = q_rel.x;
    result.ori[2] = q_rel.y;
    result.ori[3] = q_rel.z;

    return result;
}

} // namespace chai3d_tracking
