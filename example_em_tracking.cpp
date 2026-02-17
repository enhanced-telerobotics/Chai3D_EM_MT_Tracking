#include "Chai3D_EMTracking.hpp"

#include <iostream>

int main()
{
    chai3d_tracking::EMTracker tracker;

    if (!tracker.connect())
    {
        std::cerr << "EM connect failed\n";
        return 1;
    }

    if (!tracker.configure())
    {
        std::cerr << "EM configure failed\n";
        return 1;
    }

    if (!tracker.start())
    {
        std::cerr << "EM start failed\n";
        return 1;
    }

    for (int i = 0; i < 500; ++i)
    {
        if (!tracker.update())
        {
            continue;
        }

        chai3d::cVector3d s1_pos;
        chai3d::cMatrix3d s1_rot;
        if (tracker.getSensorPose(0, s1_pos, s1_rot))
        {
            std::cout << "S1 pos (m): " << s1_pos.str(3) << "\n";
        }

        chai3d::cVector3d rel_pos;
        chai3d::cMatrix3d rel_rot;
        if (tracker.getSensor2InSensor1(rel_pos, rel_rot))
        {
            std::cout << "S2 in S1 (m): " << rel_pos.str(3) << "\n";
        }
    }

    tracker.stop();
    tracker.disconnect();
    return 0;
}
