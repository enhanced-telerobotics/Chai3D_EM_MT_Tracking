#include "Chai3D_MTTracking.hpp"

#include <iostream>

int main()
{
    chai3d_tracking::MTTracker tracker;

    if (!tracker.init())
    {
        std::cerr << "MT init failed\n";
        return 1;
    }

    if (!tracker.initBaseReference())
    {
        std::cerr << "MT base reference failed\n";
        return 1;
    }

    if (!tracker.loadCalibration("rigid_body_calibration.txt"))
    {
        std::cerr << "Calibration file not found, collect samples first\n";
        return 1;
    }

    for (int i = 0; i < 500; ++i)
    {
        chai3d::cVector3d top_in_bot;
        if (!tracker.computeTopInBotFromMarkers(top_in_bot))
        {
            continue;
        }

        chai3d::cVector3d zeroed = tracker.applyZeroOffset(top_in_bot);
        chai3d::cVector3d ctrl_mm = tracker.toControlFrameMm(zeroed);
        std::cout << "Top in bot (mm): " << ctrl_mm.str(1) << "\n";
    }

    return 0;
}
