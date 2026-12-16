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
// moved to a pose, as its [go] does; and in pose mode, or not.
bool SetPoseSteps(hGroup hg, int steps);
bool GoToPose(hGroup hg, int pose);
bool SetPoseMode(hGroup hg, bool on);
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
// A group's paths drawn over the sketch, and the sets marked as tests, in
// grouppaths.cpp.
bool SetGroupPaths(hGroup hg, int paths);
bool SetMotionSetTest(hGroup hg, int set, bool test);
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
// The groups after the active one that aren't built on it shown, and solved,
// while it's active, or hidden, as all after it were; a setting, not saved
// with the sketch. In latergroups.cpp.
bool ShowIndependentGroups(bool on);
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
// A custom style deleted, what was drawn in it drawn as it would be without
// it, and what's linked in given it here given its own again. In style.cpp,
// as all of these are but the configuration's.
bool DeleteStyle(hStyle hs);
// Its stipple pattern; and whether what's in it is exported, shown, and its
// contours filled.
bool SetStyleStipple(hStyle hs, StipplePattern pattern);
enum class StyleOption { EXPORTABLE, VISIBLE, FILLED };
bool SetStyleOption(hStyle hs, StyleOption option, bool on);
// Its line width, and stipple period, or its text height, in mm or in
// pixels, kept the size it's drawn at the view's zoom, or at the zoom given,
// in pixels to the mm; and where its text is put from, across, or up.
bool SetStyleUnits(hStyle hs, bool textHeight, Style::UnitsAs units, double scale = 0);
enum class TextAlign { LEFT, CENTER, RIGHT, BOTTOM, MIDDLE, TOP };
bool SetStyleTextOrigin(hStyle hs, TextAlign align);
// A new custom style, named so, or new-custom-style if that's empty; made
// says which, if it isn't null. The styles every sketch has, as they're
// first given, and the background black. What's selected given a custom
// style, or with 0 none, as the menu the right button opens does it.
bool NewStyle(const std::string &name, hStyle *made);
bool LoadFactoryDefaultStyles();
bool AssignStyle(hStyle hs);
// The configuration's choices that are on or off, that a tool has no other
// way to: as its links do them, in confscreen.cpp. Turntable navigation
// turned on turns the view so that Z is up, animated, as the link does it,
// or at once.
enum class ConfigOption {
    SHOW_FULL_FILE_PATH, FIX_EXPORT_COLORS, EXPORT_BACKGROUND_COLOR, BACK_FACES,
    SHOW_CONTOUR_AREAS, EXPORT_PWL_CURVES, CANVAS_SIZE_AUTO, EXPORT_SHADED_TRIANGLES,
    TURNTABLE_NAV
};
bool SetConfigOption(ConfigOption option, bool on, bool animate = true);

// poses
// Poses, and what the moves do, as the Property Browser's links do them.
// The dimensions that drive the moves added, from how the group was dragged
// into its poses, as its [add them now]; said by Message, or by Error if none
// could be. In textscreens.cpp.
bool AddPoseDrivers(hGroup hg);
// A pose ticked, or not, for what's typed or stepped to change it too; or none
// ticked. Not remembered for undo, as what's selected isn't.
bool TickPose(hGroup hg, int pose, bool ticked);
bool UntickPoses(hGroup hg);
// The pose the group is at copied to those ticked: every value, if all; or
// else where the point is, and with the line, the way it points, or with a
// line alone, where it starts and the way it points.
bool CopyPoseToTicked(hGroup hg, bool all, hEntity point, hEntity line);
// A pin let go of, by its place among the group's.
bool Unpin(hGroup hg, int pin);
// Whether playing the moves goes round again, after the last.
bool SetPlayLoop(bool loop);
// The outline of all that the preview sweeps through, shown or not; or one of
// each body, or not, which shown shows it too. Shown, with the preview of the
// group's moves, which it's of, if that isn't shown already.
bool ShowEnvelope(hGroup hg, bool shown);
bool ShowEnvelopePerBody(hGroup hg, bool perBody);
// The dimensions that change between the poses selected, and nothing else.
bool SelectMovingDimensions(hGroup hg);
// Only the dimensions that drive the move shown, in pose mode; only those
// with an alias. Remembered for undo, as a group's other choices are.
bool SetPoseHideOthers(hGroup hg, bool on);
bool SetHideUnaliased(hGroup hg, bool on);
// A point of the active group followed in the motion window, or not, and with
// that, any limits set on it there.
bool FollowPoint(hEntity point, bool follow);
// What each of an overlap rule's two is, the first or the second: what it's
// part of, just that curve, or the whole body it moves with. In
// describescreen.cpp.
enum class OverlapSide { PART, CURVE, BODY };
bool SetOverlapSide(hConstraint hc, bool second, OverlapSide side);
// An overlap rule made a prod, or not; and a prod pushed clear, by the poses'
// soft values, said by Message if it can't be, and why.
bool SetReshapesPoses(hConstraint hc, bool reshapes);
bool PushProdClear(hConstraint hc);
// Of the branch flips found last: to the next arrangement, or the one before;
// one of them made, by its place, from 0; and whether one made in pose mode,
// while a pose is edited, is made in every pose. In flips.cpp.
bool StepBranchArrangement(int direction);
bool MakeBranchFlip(size_t i);
bool SetBranchFlipsEveryPose(bool everyPose);
// A drive set's dimensions made those, by its place, from 0. In drivesets.cpp.
bool SetDriveSetDimensions(hGroup hg, int i, const std::vector<hConstraint> &dims);

// analysis
// The motion window's analysis, uncertainty, clearances and sweeps.
// Everything of the motion sets not left out, for analysis: the page there,
// and a folder for each set beside it; and a set, by its place from 0, left
// out, or not; and whether it has a video of the moves. In motionwin.cpp.
bool ExportAnalysis(hGroup hg, const Platform::Path &page);
bool LeaveOutOfAnalysis(hGroup hg, int set, bool out);
bool SetAnalysisVideo(bool on);
// Whether the uncertainty's shown in the sketch. In motiontabs.cpp, as the
// rest.
bool ShowUncertainty(bool shown);
// The design sweep's runs cleared; and whether it walks every motion set.
bool ClearSweep();
bool SetSweepEverySet(bool on);
// The clearance between this group's sweep and another's: which other
// group; found; the gap under the mouse; cleared; of every motion set.
bool SetSweepGapOther(hGroup other);
// The other group as the window shows it, the one chosen if it still may be,
// else the first; chosen so, as the window does; or none, if there's none.
hGroup SweepGapOtherAsShown();
bool FindSweepGap();
bool SetSweepGapUnderMouse(bool on);
bool ClearSweepGap();
bool SetSweepGapEverySet(bool on);
// A clearance between those, selected as the user would select them, made,
// as Constrain > Clearance makes it, and watched; and which it is.
bool WatchClearance(const std::vector<GraphicsWindow::Selection> &between,
                    hConstraint *made);
// What the tools draw over the sketch, by its name: shown or hidden, or
// removed.
bool ShowOverlay(const std::string &name, bool shown);
bool RemoveOverlay(const std::string &name);
// Of an obstacle, by any of its lines or curves, a body, by its place in
// the list, nearest first, from 0: its stand-in selected, as the body; and
// the poses moved to where it comes nearest. And whether the gaps are drawn
// in the sketch.
bool SelectClearanceBody(hEntity obstacle, size_t body);
bool GoToLeastClearance(hEntity obstacle, size_t body);
bool ShowClearances(bool shown);

}
}

#endif
