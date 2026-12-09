//-----------------------------------------------------------------------------
// What the user does in the Property Browser and the motion window, as
// functions, by name, with what they're done to and the value: called by the
// edit boxes and links, as the user does it, and by the bridge, as a tool
// does it, alike. Each says, by Error(), why it couldn't be done, as the edit
// box did, and returns false.
//-----------------------------------------------------------------------------
#ifndef SOLVESPACE_ACTIONS_H
#define SOLVESPACE_ACTIONS_H

namespace SolveSpace {
namespace Act {

// property

// motion
// What's typed is as the edit box takes it: in the sketch's units, an
// expression, and none or auto where the box takes those. A pose is by its
// place, from 0, as A is; a move by the pose it goes to.
// Playing and previewing the poses. In pose.cpp.
bool StepPose(hGroup hg, int direction);
bool PlayPoses(hGroup hg, bool play);
bool PreviewPaths(hGroup hg, bool on, const std::vector<hEntity> &of);
// The timing tab. In motionwin.cpp.
bool SetPlaySpeed(const std::string &typed);
bool GoToTime(hGroup hg, const std::string &typed);
bool SetMoveTime(hGroup hg, int to, const std::string &typed);
bool SetMoveRamp(hGroup hg, int to, const std::string &typed);
bool SetMoveShape(hGroup hg, int to, const std::string &typed);
bool SetBlend(hGroup hg, int at, const std::string &typed);
bool SetDimensionLimit(hConstraint hc, bool accel, const std::string &typed);
bool SetDimensionPeak(hConstraint hc, int to, bool accel, const std::string &typed);
bool SetPointLimit(hGroup hg, hEntity point, bool accel, const std::string &typed);
bool SetPointPeak(hGroup hg, hEntity point, int to, bool accel, const std::string &typed);
bool ExportTrajectory(hGroup hg, const Platform::Path &csv);
// Motion sets, in motionsets.cpp; drive sets, in drivesets.cpp.
bool NewMotionSet(hGroup hg, bool copy);
bool SwitchMotionSet(hGroup hg, int i);
bool RenameMotionSet(hGroup hg, int i, const std::string &name);
bool DeleteMotionSet(hGroup hg, int i);
bool ShowOtherMotionSets(hGroup hg, bool shown);
bool NewDriveSet(hGroup hg, const std::vector<hConstraint> &dims);
bool SwitchDriveSet(hGroup hg, int to);
bool RenameDriveSet(hGroup hg, int i, const std::string &name);
bool DeleteDriveSet(hGroup hg, int i);
// The other tabs, and the Motion menu. In motiontabs.cpp.
bool SetDesignValue(hConstraint hc, const std::string &typed);
bool SweepVariable(hConstraint var);
bool SetSweepEnd(bool to, const std::string &typed);
bool SetSweepCount(const std::string &typed);
bool RunSweep(bool run);
bool ApplySweep(size_t run);
bool SetNearSingularBelow(const std::string &typed);
bool PushToGoals(hGroup hg, hEntity only);
bool SetExportEvery(const std::string &typed);
bool ExportTrajectoryAs(hGroup hg, SolveSpaceUI::TrajectoryFormat format,
                        const Platform::Path &path);
bool PathsAsSplines(hGroup hg);
bool MirrorMotionSet(hGroup hg, hEntity line);
// The uncertainty, in uncertainty.cpp; pins, in pins.cpp.
bool TrackUncertainty(hGroup hg, const std::vector<hEntity> &entities);
bool UntrackUncertainty(hGroup hg, size_t index);
bool SetUncertaintySpread(hConstraint hc, bool evenly);
bool TogglePin(hEntity he, hEntity onLine);

}
}

#endif
