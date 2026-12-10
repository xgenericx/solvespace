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
// A group's name; how many times a step and repeat repeats; the scale of
// what's linked; a helix's pitch, in mm; the colour of its solid, red, green
// and blue each from 0 to 1, and how opaque it is, from 0 to 1.
bool RenameGroup(hGroup hg, const std::string &name);
bool SetGroupRepeat(hGroup hg, double times);
bool SetGroupScale(hGroup hg, double scale);
bool SetHelixPitch(hGroup hg, double pitch);
bool SetGroupColor(hGroup hg, Vector rgb);
bool SetGroupOpacity(hGroup hg, double alpha);
// The choices on a group's page that are on or off.
enum class GroupOption {
    TWO_SIDED, SKEWED, SKIP_FIRST, SUPPRESS_SOLID, VISIBLE, FORCE_TO_MESH, RELAX,
    ALLOW_REDUNDANT, SUPPRESS_DOF, ALL_REFERENCE
};
bool SetGroupOption(hGroup hg, GroupOption option, bool on);
bool SetGroupCombine(hGroup hg, Group::CombineAs how);
// Whether its points, normals, construction or workplanes, 0 to 3, are shown
// as the toolbar has them, always or never, as Group::SHOW_AS_TOOLBAR...
bool SetGroupShow(hGroup hg, int what, int how);
// How many steps the moves between its poses are walked in; and the group
// moved to a pose, as its [go] does.
bool SetPoseSteps(hGroup hg, int steps);
bool GoToPose(hGroup hg, int pose);
// A dimension made a reference, or not: solved again only in its own group,
// as the home screen's list does, or in those after it too.
bool SetReference(hConstraint hc, bool on, bool onlyThisGroup = false);
// Watched through the moves; a design variable, for the motion tools to
// vary; a signed distance shown with its sign.
bool SetWatched(hConstraint hc, bool on);
bool SetDesignVariable(hConstraint hc, bool on);
bool SetSigned(hConstraint hc, bool on);
// What a dimension does in the move whose drivers are chosen, as
// Constraint::POSE_DRIVES, POSE_HELD or POSE_FREE; and whether it defines a
// pose, and is soft at it, for a prod to change.
bool SetPoseState(hConstraint hc, int state);
bool SetPoseDefines(hConstraint hc, int pose, bool on);
bool SetPoseSoft(hConstraint hc, int pose, bool on);
// An obstacle's, or a work area's, clearance, and the clearance it's pushed
// to, or with 0 none, in mm, by an entity of it; what it is, as
// Request::OBSTACLE, WORK_AREA, or 0 for neither, all of its loop; and the
// clearance new ones are given.
bool SetObstacleClearance(hEntity he, double clearance);
bool SetObstacleGoal(hEntity he, double goal);
bool SetObstacleKind(hEntity he, int kind);
bool SetDefaultClearance(double clearance);
// The text that a text request draws.
bool SetText(hRequest hr, const std::string &text);
// A style's name; its line width, text height or stipple period, in its own
// units, mm or pixels, as it has them; and its colour, or its fill colour.
enum class StyleSize { WIDTH, TEXT_HEIGHT, STIPPLE_PERIOD };
bool RenameStyle(hStyle hs, const std::string &name);
bool SetStyleSize(hStyle hs, StyleSize what, double size);
bool SetStyleColor(hStyle hs, Vector rgb, bool fill);
// How finely curves are made into lines, as a percentage of the model's
// size, and at most how many lines a curve is made of; for the screen, or for
// what's exported.
bool SetChordTolerance(double percent, bool forExport);
bool SetMaxSegments(int segments, bool forExport);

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

// sketch
// Groups, requests and constraints, as the Property Browser's links do them.
// A group's freedoms shaken, one at a time, to see what each moves, on a
// timer, while it's the active group: as it's solved, or as one of its drive
// sets, from 0, would leave it. In textscreens.cpp, as most of these are.
bool ShakeFreedoms(hGroup hg, int driveSet = -1);
// Every group shown, only those with freedoms left, or none.
enum class GroupsShown { ALL, UNCONSTRAINED, NONE };
bool ShowGroups(GroupsShown which);
bool DeleteGroup(hGroup hg);
// A helix's pitch fixed, at what it is now, or not.
bool SetHelixPitchFixed(hGroup hg, bool fixed);
// A text request kerned, or not; and its font, by its file's name, as
// BitstreamVeraSans-Roman-builtin.ttf. In describescreen.cpp.
bool SetTextKerning(hRequest hr, bool on);
bool SetTextFont(hRequest hr, const std::string &font);
// A diameter shown, and typed, as a radius, or not. In describescreen.cpp.
bool SetShowAsRadius(hConstraint hc, bool on);
bool DeleteConstraint(hConstraint hc);
// A dimension following its joint angle, or paused, holding its value.
bool SetFollowing(hConstraint hc, bool on);
// A dimension stepped up, 1, or down, -1, by one step of its spinners.
bool Nudge(hConstraint hc, int direction);
// All that a rigid body holds, selected. In describescreen.cpp.
bool SelectRigidBody(hConstraint hc);
// A dimension stepped to its finish, in mm if it's a distance, in so many
// steps, solving at each, on a timer, as Step Dimension does.
bool StepDimension(hConstraint hc, double finish, int steps);
// What's on the clipboard pasted so many times, each turned by theta, in
// radians, about origin, moved on by trans and scaled, negative to mirror
// it, in the active workplane. In clipboard.cpp.
bool PasteTransformed(int times, double theta, Vector origin, Vector trans, double scale);
// The image last fitted to the sketch: locked where it is, or unlocked;
// fitted again; placed by two pairs of points, picked with the mouse; and
// whether a fit turns it to match, fitting it again so. In imagefitui.cpp.
bool LockFittedImage(bool lock);
bool FitImageAgain();
bool PickImageFitPoints();
bool SetFitImageRotates(bool on);

// styles
// Styles, and the configuration.

// poses
// Poses, and what the moves do, as the Property Browser's links do them.

// analysis
// The motion window's analysis, uncertainty, clearances and sweeps.

}
}

#endif
