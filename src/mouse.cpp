//-----------------------------------------------------------------------------
// Anything relating to mouse, keyboard, or 6-DOF mouse input.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "actions.h"

namespace SolveSpace {

void GraphicsWindow::UpdateDraggedPoint(hEntity hp, double mx, double my) {
    Entity *p = SK.GetEntity(hp);
    Vector pos = p->PointGetNum();
    UpdateDraggedNum(&pos, mx, my);
    p->PointForceTo(pos);

    SS.ScheduleShowTW();
}

void GraphicsWindow::UpdateDraggedNum(Vector *pos, double mx, double my) {
    *pos = pos->Plus(projRight.ScaledBy((mx - orig.mouse.x)/scale));
    *pos = pos->Plus(projUp.ScaledBy((my - orig.mouse.y)/scale));
}

// Where the mouse is, in the plane a pin's dragged in, and as far from it as
// the pin was when it was grabbed: in the group's workplane, where the way
// the view looks through the mouse meets it; or in 3d, in the plane through
// where the pin was, square to the view.
Vector GraphicsWindow::PinDraggedTo(Point2d mp) {
    Vector at = UnProjectPoint(mp), view = projRight.Cross(projUp);
    Group *g = SK.group.FindByIdNoOops(activeGroup);
    Vector origin, u, v, n;
    if(g && g->PosePinPlane(&origin, &u, &v, &n)) {
        double along = view.Dot(n);
        if(fabs(along) > 1e-6) {
            at = at.Minus(view.ScaledBy(at.Minus(origin).Dot(n) / along));
        } else {
            at = at.Minus(n.ScaledBy(at.Minus(origin).Dot(n)));
        }
    } else {
        at = at.Plus(view.ScaledBy(pending.pinThrough.Minus(at).Dot(view)));
    }
    return at.Plus(pending.pinOffset);
}

void GraphicsWindow::AddPointToDraggedList(hEntity hp) {
    Entity *p = SK.GetEntity(hp);
    // If an entity and its points are both selected, then its points could
    // end up in the list twice. This would be bad, because it would move
    // twice as far as the mouse pointer...
    List<hEntity> *lhe = &(pending.points);
    for(hEntity *hee = lhe->First(); hee; hee = lhe->NextAfter(hee)) {
        if(*hee == hp) {
            // Exact same point.
            return;
        }
        Entity *pe = SK.GetEntity(*hee);
        if(pe->type == p->type &&
           pe->type != Entity::Type::POINT_IN_2D &&
           pe->type != Entity::Type::POINT_IN_3D &&
           pe->group == p->group)
        {
            // Transform-type point, from the same group. So it handles the
            // same unknowns.
            return;
        }
    }
    pending.points.Add(&hp);
}

void GraphicsWindow::StartDraggingByEntity(hEntity he) {
    Entity *e = SK.GetEntity(he);
    if(e->IsPoint()) {
        AddPointToDraggedList(e->h);
    } else if(e->type == Entity::Type::LINE_SEGMENT ||
              e->type == Entity::Type::ARC_OF_CIRCLE ||
              e->type == Entity::Type::CUBIC ||
              e->type == Entity::Type::CUBIC_PERIODIC ||
              e->type == Entity::Type::CIRCLE ||
              e->type == Entity::Type::TTF_TEXT ||
              e->type == Entity::Type::IMAGE)
    {
        int pts;
        ssassert(EntReqTable::GetEntityInfo(e->type, e->extraPoints,
            NULL, &pts, NULL, NULL), "No entity info");
        for(int i = 0; i < pts; i++) {
            AddPointToDraggedList(e->point[i]);
        }
    } else if(e->type == Entity::Type::FACE_NORMAL_PT
             || e->type == Entity::Type::FACE_N_TRANS             // this is for translate groups

            // rotate groups are currently unstable dragging
//             || e->type == Entity::Type::FACE_N_ROT_AA        

// Revolve is unstable because the point is on axis. Helix drags in axial direction for same reason
//           || e->type == Entity::Type::FACE_ROT_NORMAL_PT ) {     // needed for helix and revolve

           || e->type == Entity::Type::FACE_N_ROT_TRANS) {        // needed for linked objects
        // Files save prior to v3.2 didn't specify point[0]
        // so check existence before using it.
        Entity *pt = SK.entity.FindByIdNoOops(e->point[0]);
        if(pt)
        {
          // for some reason Revolve top/bottom faces do bad things if they can't be dragged.
          // but a two sided revolve group will behave OK.
          if(pt->CanBeDragged()) {
            AddPointToDraggedList(e->point[0]);
          }
        }
    }
}

void GraphicsWindow::StartDraggingBySelection() {
    List<Selection> *ls = &(selection);
    for(Selection *s = ls->First(); s; s = ls->NextAfter(s)) {
        if(!s->entity.v || s->body) continue;

        StartDraggingByEntity(s->entity);
    }
    // The user might select a point, and then click it again to start
    // dragging; but the point just got unselected by that click. So drag
    // the hovered item too, and they'll always have it.
    if(hover.entity.v) {
        hEntity dragEntity = ChooseFromHoverToDrag().entity;
        if(dragEntity != Entity::NO_ENTITY) {
            StartDraggingByEntity(dragEntity);
        }
    }
}

void GraphicsWindow::MouseMoved(double x, double y, bool leftDown,
            bool middleDown, bool rightDown, bool shiftDown, bool ctrlDown)
{
    if(window->IsEditorVisible()) return;
    if(context.active) return;

    SS.extraLine.draw = false;

    if(!orig.mouseDown) {
        // If someone drags the mouse into our window with the left button
        // already depressed, then we don't have our starting point; so
        // don't try.
        leftDown = false;
    }

    if(rightDown) {
        middleDown = true;
        shiftDown = !shiftDown;
    }

    // Not passing right-button and middle-button drags to the toolbar avoids
    // some cosmetic issues with trackpad pans/rotates implemented with
    // simulated right-button drag events causing spurious hover events.
    if(SS.showToolbar && !middleDown) {
        if(ToolbarMouseMoved((int)x, (int)y)) {
            hover.Clear();
            return;
        }
    }

    if(!leftDown && (pending.operation == Pending::DRAGGING_POINTS ||
                     pending.operation == Pending::DRAGGING_ALONG_PATH ||
                     pending.operation == Pending::DRAGGING_DIM_VALUE ||
                     pending.operation == Pending::DRAGGING_MARQUEE))
    {
        ClearPending();
        Invalidate();
    }

    Point2d mp = Point2d::From(x, y);
    currentMousePosition = mp;

    // The gap between two sweeps where the mouse is, if it's being measured;
    // not while dragging anything.
    if(!leftDown && !middleDown && !rightDown) SS.UpdateSweepGapAtMouse(mp);

    if(rightDown && orig.mouse.DistanceTo(mp) < 5 && !orig.startedMoving) {
        // Avoid accidentally panning (or rotating if shift is down) if the
        // user wants a context menu.
        return;
    }
    orig.startedMoving = true;

    // If the middle button is down, then mouse movement is used to pan and
    // rotate our view. This wins over everything else.
    if(middleDown) {
        hover.Clear();

        double dx = (x - orig.mouse.x) / scale;
        double dy = (y - orig.mouse.y) / scale;

        if(!(shiftDown || ctrlDown)) {
            double sign = SS.cameraNav ? -1.0 : 1.0;
            double s = 0.3*(PI/180)*scale*sign; // degrees per pixel
            if(SS.turntableNav) {               // lock the Z to vertical
                projRight = orig.projRight.RotatedAbout({0, 0, 1}, -s * dx);
                projUp    = orig.projUp.RotatedAbout(
                    {orig.projRight.x, orig.projRight.y, orig.projRight.y}, s * dy);
            } else {
                projRight = orig.projRight.RotatedAbout(orig.projUp, -s * dx);
                projUp    = orig.projUp.RotatedAbout(orig.projRight, s * dy);
            }

            NormalizeProjectionVectors();
        } else if(ctrlDown) {
            double theta = atan2(orig.mouse.y, orig.mouse.x);
            theta -= atan2(y, x);
            SS.extraLine.draw = true;
            SS.extraLine.ptA = UnProjectPoint(Point2d::From(0, 0));
            SS.extraLine.ptB = UnProjectPoint(mp);

            Vector normal = orig.projRight.Cross(orig.projUp);
            projRight = orig.projRight.RotatedAbout(normal, theta);
            projUp = orig.projUp.RotatedAbout(normal, theta);

            NormalizeProjectionVectors();
        } else {
            offset.x = orig.offset.x + dx*projRight.x + dy*projUp.x;
            offset.y = orig.offset.y + dx*projRight.y + dy*projUp.y;
            offset.z = orig.offset.z + dx*projRight.z + dy*projUp.z;
        }

        orig.projRight = projRight;
        orig.projUp = projUp;
        orig.offset = offset;
        orig.mouse.x = x;
        orig.mouse.y = y;

        if(SS.TW.shown.screen == TextWindow::Screen::EDIT_VIEW) {
            if(havePainted) {
                SS.ScheduleShowTW();
            }
        }
        Invalidate();
        havePainted = false;
        return;
    }

    if(pending.operation == Pending::NONE) {
        double dm = orig.mouse.DistanceTo(mp);
        // If we're currently not doing anything, then see if we should
        // start dragging something.
        if(leftDown && dm > 3) {
            // A pin hovered, dragged: its pose pulled after it, from where it
            // was grabbed. Remembered for undo as it begins.
            if(hoveredPin > 0) {
                Group *g = SK.GetGroup(activeGroup);
                int pin = hoveredPin - 1;
                if(pin < (int)g->posePins.size() && SS.StartPinDrag(pin)) {
                    hover.Clear();
                    pending.operation = Pending::DRAGGING_PIN;
                    Vector at = SK.GetGroup(activeGroup)->posePins[pin].at;
                    pending.pinThrough = at;
                    pending.pinOffset = Vector::From(0, 0, 0);
                    pending.pinOffset = at.Minus(PinDraggedTo(orig.mouseOnButtonDown));
                    Invalidate();
                    return;
                }
            }
            // The grip beside a dimension's label, dragged: its value changed
            // with the mouse, as stepping it does, with nothing else held let
            // go. Remembered for undo as it begins, and only then.
            if(hoveredGrip) {
                Constraint *c = SK.constraint.FindByIdNoOops(gripOf);
                if(c && GripShown(c)) {
                    SS.UndoRemember();
                    pending.operation = Pending::DRAGGING_DIM_VALUE;
                    pending.constraint = gripOf;
                    dimDrag.start = c->TypedValueNow(NULL);
                    dimDrag.taken = 0;
                    hover.Clear();
                    SS.SetStatus("dim", "");
                    Invalidate();
                    return;
                }
            }
            Entity *e = NULL;
            hEntity dragEntity = ChooseFromHoverToDrag().entity;
            if(dragEntity.v) e = SK.GetEntity(dragEntity);
            if(e && e->type != Entity::Type::WORKPLANE) {
                if(!hoverWasSelectedOnMousedown) {
                    // The user clicked an unselected entity, which
                    // means they're dragging just the hovered thing,
                    // not the full selection. So clear all the selection
                    // except that entity.
                    ClearSelection();
                    MakeSelected(dragEntity);
                }
                if(StartDraggingAlongPath(dragEntity)) {
                    // In pose mode, moving between the poses: along the
                    // path that it takes, by moving S.
                    hover.Clear();
                } else if(e->type == Entity::Type::CIRCLE && selection.n <= 1) {
                    // Drag the radius.
                    pending.circle = dragEntity;
                    pending.operation = Pending::DRAGGING_RADIUS;
                } else if(e->IsNormal()) {
                    pending.normal = dragEntity;
                    pending.operation = Pending::DRAGGING_NORMAL;
                } else {
                    StartDraggingBySelection();
                    hover.Clear();
                    pending.operation = Pending::DRAGGING_POINTS;
                }
            } else if(hover.constraint.v &&
                            SK.GetConstraint(hover.constraint)->HasLabel())
            {
                ClearSelection();
                pending.constraint = hover.constraint;
                pending.operation = Pending::DRAGGING_CONSTRAINT;
            }
            if(pending.operation != Pending::NONE) {
                // We just started a drag, so remember for the undo before
                // the drag changes anything.
                SS.UndoRemember();
                // And if it's of a prod, the poses go with it.
                if(pending.operation == Pending::DRAGGING_POINTS) {
                    std::vector<hEntity> dragged;
                    for(const hEntity &he : pending.points) dragged.push_back(he);
                    SS.StartProdDrag(dragged);
                } else if(pending.operation == Pending::DRAGGING_RADIUS) {
                    SS.StartProdDrag({ pending.circle });
                }
            } else {
                if(!hover.constraint.v) {
                    // That's just marquee selection, which should not cause
                    // an undo remember.
                    if(dm > 10) {
                        if(hover.entity.v) {
                            // Avoid accidentally selecting workplanes when
                            // starting drags; or a body, as it was hovered.
                            MakeUnselected(&hover, /*coincidentPointTrick=*/false);
                            hover.Clear();
                        }
                        pending.operation = Pending::DRAGGING_MARQUEE;
                        orig.marqueePoint =
                            UnProjectPoint(orig.mouseOnButtonDown);
                    }
                }
            }
        } else {
            // Otherwise, just hit test and give up; but don't hit test
            // if the mouse is down, because then the user could hover
            // a point, mouse down (thus selecting it), and drag, in an
            // effort to drag the point, but instead hover a different
            // entity before we move far enough to start the drag.
            if(!leftDown) {
                // Hit testing can potentially take a lot of time.
                // If we haven't painted since last time we highlighted
                // something, don't hit test again, since this just causes
                // a lag.
                if(!havePainted) return;
                HitTestMakeSelection(mp);
                // And a pin's head, over whatever's under it, which a drag
                // then takes, and a click doesn't select.
                int pin = PosePinAt(mp, 10);
                if(pin + 1 != hoveredPin) {
                    hoveredPin = pin + 1;
                    Invalidate();
                }
                if(hoveredPin > 0) hover.Clear();
                // And a dimension's grip: shown for the one hovered, and kept
                // while the mouse is over the grip, which is beside it.
                Constraint *held = SK.constraint.FindByIdNoOops(gripOf);
                bool over = hoveredPin == 0 && held && GripHit(held, mp);
                if(!over) {
                    Constraint *under = SK.constraint.FindByIdNoOops(hover.constraint);
                    hConstraint want = (under && GripShown(under)) ? under->h : hConstraint{};
                    if(want.v != gripOf.v) {
                        gripOf = want;
                        Invalidate();
                    }
                }
                if(over != hoveredGrip) {
                    hoveredGrip = over;
                    Invalidate();
                }
                if(over) hover.Clear();
            }
        }
        return;
    }

    // If the user has started an operation from the menu, but not
    // completed it, then just do the selection.
    if(pending.operation == Pending::COMMAND) {
        HitTestMakeSelection(mp);
        // The push brush drawn round the mouse, wherever it's gone.
        if(pending.command == Command::PUSH_BRUSH) Invalidate();
        return;
    }

    if(pending.operation == Pending::DRAGGING_POINTS && ctrlDown) {
        SS.extraLine.ptA = UnProjectPoint(orig.mouseOnButtonDown);
        SS.extraLine.ptB = UnProjectPoint(mp);
        SS.extraLine.draw = true;
    }

    // We're currently dragging something; so do that. But if we haven't
    // painted since the last time we solved, do nothing, because there's
    // no sense solving a frame and not displaying it.
    if(!havePainted) {
        return;
    }

    havePainted = false;
    switch(pending.operation) {
        case Pending::DRAGGING_CONSTRAINT: {
            Constraint *c = SK.constraint.FindById(pending.constraint);
            UpdateDraggedNum(&(c->disp.offset), x, y);
            orig.mouse = mp;
            Invalidate();
            return;
        }

        case Pending::DRAGGING_DIM_VALUE:
            DragDimValue(mp, shiftDown);
            // Always repainted, even when it went nowhere: else havePainted
            // stays false, and no mouse move after is ever taken.
            Invalidate();
            return;

        case Pending::DRAGGING_PIN:
            // The pin where the mouse takes it, and its pose after it.
            SS.PinDragTo(PinDraggedTo(mp));
            orig.mouse = mp;
            Invalidate();
            SS.ScheduleShowTW();
            return;

        case Pending::DRAGGING_ALONG_PATH: {
            // S where the path comes nearest the mouse, and the group solved
            // there, as by going to it; nothing pulled toward the mouse.
            Group *g = SK.GetGroup(activeGroup);
            double s = SAlongPath(mp, g->poseS);
            if(fabs(s - g->poseS) > 1e-9) SS.MovePoseTo(g->h, s);
            orig.mouse = mp;
            Invalidate();
            SS.ScheduleShowTW();
            return;
        }

        case Pending::DRAGGING_NEW_LINE_POINT:
            if(!ctrlDown) {
                SS.GW.pending.hasSuggestion =
                    SS.GW.SuggestLineConstraint(SS.GW.pending.request, &SS.GW.pending.suggestion);
            } else {
                SS.GW.pending.hasSuggestion = false;
            }
            // fallthrough
        case Pending::DRAGGING_NEW_POINT:
            UpdateDraggedPoint(pending.point, x, y);
            HitTestMakeSelection(mp);
            SS.MarkGroupDirtyByEntity(pending.point);
            orig.mouse = mp;
            break;

        case Pending::DRAGGING_POINTS:
            if(shiftDown || ctrlDown) {
                // Edit the rotation associated with a POINT_N_ROT_TRANS,
                // either within (ctrlDown) or out of (shiftDown) the plane
                // of the screen. So first get the rotation to apply, in qt.
                Quaternion qt;
                if(ctrlDown) {
                    double d = mp.DistanceTo(orig.mouseOnButtonDown);
                    if(d < 25) {
                        // Don't start dragging the position about the normal
                        // until we're a little ways out, to get a reasonable
                        // reference pos
                        qt = Quaternion::IDENTITY;
                    } else {
                        double theta = atan2(orig.mouse.y-orig.mouseOnButtonDown.y,
                                             orig.mouse.x-orig.mouseOnButtonDown.x);
                        theta -= atan2(y-orig.mouseOnButtonDown.y,
                                       x-orig.mouseOnButtonDown.x);

                        Vector gn = projRight.Cross(projUp);
                        qt = Quaternion::From(gn, -theta);
                    }
                } else {
                    double dx = -(x - orig.mouse.x);
                    double dy = -(y - orig.mouse.y);
                    double s = 0.3*(PI/180); // degrees per pixel
                    qt = Quaternion::From(projUp,   -s*dx).Times(
                         Quaternion::From(projRight, s*dy));
                }

                // Now apply this rotation to the points being dragged.
                List<hEntity> *lhe = &(pending.points);
                for(hEntity *he = lhe->First(); he; he = lhe->NextAfter(he)) {
                    Entity *e = SK.GetEntity(*he);
                    if(e->type != Entity::Type::POINT_N_ROT_TRANS) {
                        if(ctrlDown) {
                            Vector p = e->PointGetNum();
                            p = p.Minus(SS.extraLine.ptA);
                            p = qt.Rotate(p);
                            p = p.Plus(SS.extraLine.ptA);
                            e->PointForceTo(p);
                        } else {
                            UpdateDraggedPoint(*he, x, y);
                        }
                    } else {
                        Quaternion q = e->PointGetQuaternion();
                        Vector     p = e->PointGetNum();
                        q = qt.Times(q);
                        e->PointForceQuaternionTo(q);
                        // Let's rotate about the selected point; so fix up the
                        // translation so that that point didn't move.
                        e->PointForceTo(p);
                    }
                    SS.MarkGroupDirtyByEntity(e->h);
                }
            } else {
                List<hEntity> *lhe = &(pending.points);
                for(hEntity *he = lhe->First(); he; he = lhe->NextAfter(he)) {
                    UpdateDraggedPoint(*he, x, y);
                    SS.MarkGroupDirtyByEntity(*he);
                }
            }
            orig.mouse = mp;
            break;

        case Pending::DRAGGING_NEW_CUBIC_POINT: {
            UpdateDraggedPoint(pending.point, x, y);
            HitTestMakeSelection(mp);

            hRequest hr = pending.point.request();
            if(pending.point == hr.entity(4)) {
                // The very first segment; dragging final point drags both
                // tangent points.
                Vector p0 = SK.GetEntity(hr.entity(1))->PointGetNum(),
                       p3 = SK.GetEntity(hr.entity(4))->PointGetNum(),
                       p1 = p0.ScaledBy(2.0/3).Plus(p3.ScaledBy(1.0/3)),
                       p2 = p0.ScaledBy(1.0/3).Plus(p3.ScaledBy(2.0/3));
                SK.GetEntity(hr.entity(1+1))->PointForceTo(p1);
                SK.GetEntity(hr.entity(1+2))->PointForceTo(p2);
            } else {
                // A subsequent segment; dragging point drags only final
                // tangent point.
                int i = SK.GetEntity(hr.entity(0))->extraPoints;
                Vector pn   = SK.GetEntity(hr.entity(4+i))->PointGetNum(),
                       pnm2 = SK.GetEntity(hr.entity(2+i))->PointGetNum(),
                       pnm1 = (pn.Plus(pnm2)).ScaledBy(0.5);
                SK.GetEntity(hr.entity(3+i))->PointForceTo(pnm1);
            }

            orig.mouse = mp;
            SS.MarkGroupDirtyByEntity(pending.point);
            break;
        }
        case Pending::DRAGGING_NEW_ARC_POINT: {
            UpdateDraggedPoint(pending.point, x, y);
            HitTestMakeSelection(mp);

            hRequest hr = pending.point.request();
            Vector ona = SK.GetEntity(hr.entity(2))->PointGetNum();
            Vector onb = SK.GetEntity(hr.entity(3))->PointGetNum();
            Vector center = (ona.Plus(onb)).ScaledBy(0.5);

            SK.GetEntity(hr.entity(1))->PointForceTo(center);

            orig.mouse = mp;
            SS.MarkGroupDirtyByEntity(pending.point);
            break;
        }
        case Pending::DRAGGING_NEW_RADIUS:
        case Pending::DRAGGING_RADIUS: {
            Entity *circle = SK.GetEntity(pending.circle);
            Vector center = SK.GetEntity(circle->point[0])->PointGetNum();
            Point2d c2 = ProjectPoint(center);
            double r = c2.DistanceTo(mp)/scale;
            SK.GetEntity(circle->distance)->DistanceForceTo(r);

            SS.MarkGroupDirtyByEntity(pending.circle);
            SS.ScheduleShowTW();
            break;
        }

        case Pending::DRAGGING_NORMAL: {
            Entity *normal = SK.GetEntity(pending.normal);
            Vector p = SK.GetEntity(normal->point[0])->PointGetNum();
            Point2d p2 = ProjectPoint(p);

            Quaternion q = normal->NormalGetNum();
            Vector u = q.RotationU(), v = q.RotationV();

            if(ctrlDown) {
                double theta = atan2(orig.mouse.y-p2.y, orig.mouse.x-p2.x);
                theta -= atan2(y-p2.y, x-p2.x);

                Vector normal = projRight.Cross(projUp);
                u = u.RotatedAbout(normal, -theta);
                v = v.RotatedAbout(normal, -theta);
            } else {
                double dx = -(x - orig.mouse.x);
                double dy = -(y - orig.mouse.y);
                double s = 0.3*(PI/180); // degrees per pixel
                u = u.RotatedAbout(projUp, -s*dx);
                u = u.RotatedAbout(projRight, s*dy);
                v = v.RotatedAbout(projUp, -s*dx);
                v = v.RotatedAbout(projRight, s*dy);
            }
            orig.mouse = mp;
            normal->NormalForceTo(Quaternion::From(u, v));

            SS.MarkGroupDirtyByEntity(pending.normal);
            break;
        }

        case Pending::DRAGGING_MARQUEE:
            orig.mouse = mp;
            Invalidate();
            return;

        case Pending::NONE:
        case Pending::COMMAND:
            ssassert(false, "Unexpected pending operation");
    }
}

void GraphicsWindow::ClearPending(bool scheduleShowTW) {
    // A prod dragged, or a pin, let go: the poses as it left them, taught.
    SS.EndProdDrag();
    SS.EndPinDrag();
    pending.points.Clear();
    pending.requests.Clear();
    pending = {};
    // And the push brush, if it was pushing, gone, or left; and waiting to
    // push again.
    if(pushBrush.circle.v) EndBrushPush();
    // What it said it wanted next gone with it; or the brush's, waiting again.
    SS.SetStatus("tool", pending.description ? pending.description : "");
    if(scheduleShowTW) {
        SS.ScheduleShowTW();
    }
}

bool GraphicsWindow::IsFromPending(hRequest r) {
    for(auto &req : pending.requests) {
        if(req == r) return true;
    }
    return false;
}

void GraphicsWindow::AddToPending(hRequest r) {
    pending.requests.Add(&r);
}

void GraphicsWindow::ReplacePending(hRequest before, hRequest after) {
    for(auto &req : pending.requests) {
        if(req == before) {
            req = after;
        }
    }
}

void GraphicsWindow::MouseMiddleOrRightDown(double x, double y) {
    if(window->IsEditorVisible()) return;

    orig.offset = offset;
    orig.projUp = projUp;
    orig.projRight = projRight;
    orig.mouse.x = x;
    orig.mouse.y = y;
    orig.startedMoving = false;
}

void GraphicsWindow::MouseRightUp(double x, double y) {
    SS.extraLine.draw = false;
    Invalidate();

    // Don't show a context menu if the user is right-clicking the toolbar,
    // or if they are finishing a pan.
    if(ToolbarMouseMoved((int)x, (int)y)) return;
    if(orig.startedMoving) return;

    if(context.active) return;

    if(pending.operation == Pending::DRAGGING_NEW_LINE_POINT && pending.hasSuggestion) {
        Constraint::TryConstrain(SS.GW.pending.suggestion,
            Entity::NO_ENTITY, Entity::NO_ENTITY, pending.request.entity(0));
    }

    if(pending.operation == Pending::DRAGGING_NEW_LINE_POINT ||
       pending.operation == Pending::DRAGGING_NEW_CUBIC_POINT ||
       pending.operation == Pending::DRAGGING_NEW_ARC_POINT ||
       pending.operation == Pending::DRAGGING_NEW_RADIUS ||
       pending.operation == Pending::DRAGGING_NEW_POINT
       )
    {
        // Special case; use a right click to stop drawing lines, since
        // a left click would draw another one. This is quicker and more
        // intuitive than hitting escape. Likewise for other entities
        // for consistency.
        ClearPending();
        return;
    }

    // The current mouse location
    Vector v = offset.ScaledBy(-1);
    v = v.Plus(projRight.ScaledBy(x/scale));
    v = v.Plus(projUp.ScaledBy(y/scale));

    Platform::MenuRef menu = Platform::CreateMenu();
    context.active = true;

    if(!hover.IsEmpty()) {
        MakeSelected(&hover);
        SS.ScheduleShowTW();
    }
    GroupSelection();

    bool itemsSelected = (gs.n > 0 || gs.constraints > 0);
    if(itemsSelected) {
        if(gs.stylables > 0) {
            Platform::MenuRef styleMenu = menu->AddSubMenu(_("Assign to Style"));

            bool empty = true;
            for(const Style &s : SK.style) {
                if(s.h.v < Style::FIRST_CUSTOM) continue;

                uint32_t v = s.h.v;

                styleMenu->AddItem(s.DescriptionString(), [v]() {
                    Style::AssignSelectionToStyle(v);
                });
                empty = false;
            }

            if(!empty) styleMenu->AddSeparator();

            styleMenu->AddItem(_("No Style"), []() {
                Style::AssignSelectionToStyle(0);
            });
            styleMenu->AddItem(_("Newly Created Custom Style..."), [this]() {
                uint32_t vs = Style::CreateCustomStyle();
                Style::AssignSelectionToStyle(vs);
                ForceTextWindowShown();
            });
        }
        if(gs.n + gs.constraints == 1) {
            menu->AddItem(_("Group Info"), [this]() {
                hGroup hg;
                if(gs.entities == 1) {
                    hg = SK.GetEntity(gs.entity[0])->group;
                } else if(gs.points == 1) {
                    hg = SK.GetEntity(gs.point[0])->group;
                } else if(gs.constraints == 1) {
                    hg = SK.GetConstraint(gs.constraint[0])->group;
                } else {
                    return;
                }
                ClearSelection();

                SS.TW.GoToScreen(TextWindow::Screen::GROUP_INFO);
                SS.TW.shown.group = hg;
                SS.ScheduleShowTW();
                ForceTextWindowShown();
            });
        }
        if(gs.n + gs.constraints == 1 && gs.stylables == 1) {
            menu->AddItem(_("Style Info"), [this]() {
                hStyle hs;
                if(gs.entities == 1) {
                    hs = Style::ForEntity(gs.entity[0]);
                } else if(gs.points == 1) {
                    hs = Style::ForEntity(gs.point[0]);
                } else if(gs.constraints == 1) {
                    hs = SK.GetConstraint(gs.constraint[0])->GetStyle();
                } else {
                    return;
                }
                ClearSelection();

                SS.TW.GoToScreen(TextWindow::Screen::STYLE_INFO);
                SS.TW.shown.style = hs;
                SS.ScheduleShowTW();
                ForceTextWindowShown();
            });
        }
        if(gs.withEndpoints > 0) {
            menu->AddItem(_("Select Edge Chain"),
                []() { MenuEdit(Command::SELECT_CHAIN); });
        }
        if(gs.constraints == 1 && gs.n == 0) {
            Constraint *c = SK.GetConstraint(gs.constraint[0]);
            if(c->HasLabel() && c->type != Constraint::Type::COMMENT) {
                menu->AddItem(_("Toggle Reference Dimension"),
                    []() { Constraint::MenuConstrain(Command::REFERENCE); });
            }
            if(c->type == Constraint::Type::ANGLE ||
                c->type == Constraint::Type::EQUAL_ANGLE)
            {
                menu->AddItem(_("Other Supplementary Angle"),
                    []() { Constraint::MenuConstrain(Command::OTHER_ANGLE); });
            }
            if(c->CanKeepSense()) {
                menu->AddItem(_("Flip the Other Way Round"),
                    []() { Constraint::MenuConstrain(Command::FLIP_WAY_ROUND); });
            }
            if(c->type == Constraint::Type::RIGID) {
                hConstraint hc = c->h;
                menu->AddItem(_("Select All It Holds Rigid"),
                    [hc]() { SS.SelectRigidBodyOf(hc); });
            }
        }
        if(gs.constraintLabels > 0 || gs.points > 0) {
            menu->AddItem(_("Snap to Grid"),
                []() { MenuEdit(Command::SNAP_TO_GRID); });
        }

        if(gs.points == 1 && gs.point[0].isFromRequest()) {
            Request *r = SK.GetRequest(gs.point[0].request());
            int index = r->IndexOfPoint(gs.point[0]);
            if((r->type == Request::Type::CUBIC && (index > 1 && index < r->extraPoints + 2)) ||
                    r->type == Request::Type::CUBIC_PERIODIC) {
                menu->AddItem(_("Remove Spline Point"), [this, r]() {
                    int index = r->IndexOfPoint(gs.point[0]);
                    ssassert(r->extraPoints != 0,
                             "Expected a bezier with interior control points");

                    SS.UndoRemember();
                    Entity *e = SK.GetEntity(r->h.entity(0));

                    // First, fix point-coincident constraints involving this point.
                    // Then, remove all other constraints, since they would otherwise
                    // jump to an adjacent one and mess up the bezier after generation.
                    FixConstraintsForPointBeingDeleted(e->point[index]);
                    RemoveConstraintsForPointBeingDeleted(e->point[index]);

                    for(int i = index; i < MAX_POINTS_IN_ENTITY - 1; i++) {
                        if(e->point[i + 1].v == 0) break;
                        Entity *p0 = SK.GetEntity(e->point[i]);
                        Entity *p1 = SK.GetEntity(e->point[i + 1]);
                        ReplacePointInConstraints(p1->h, p0->h);
                        p0->PointForceTo(p1->PointGetNum());
                    }
                    r->extraPoints--;
                    SS.MarkGroupDirtyByEntity(gs.point[0]);
                    ClearSelection();
                });
            }
        }
        if(gs.entities == 1 && gs.entity[0].isFromRequest()) {
            Request *r = SK.GetRequest(gs.entity[0].request());
            if(r->type == Request::Type::CUBIC || r->type == Request::Type::CUBIC_PERIODIC) {
                Entity *e = SK.GetEntity(gs.entity[0]);
                int addAfterPoint = e->GetPositionOfPoint(GetCamera(), Point2d::From(x, y));
                ssassert(addAfterPoint != -1, "Expected a nearest bezier point to be located");
                // Skip derivative point.
                if(r->type == Request::Type::CUBIC) addAfterPoint++;
                menu->AddItem(_("Add Spline Point"), [this, r, addAfterPoint, v]() {
                    int pointCount = r->extraPoints +
                                     ((r->type == Request::Type::CUBIC_PERIODIC) ? 3 : 4);
                    if(pointCount >= MAX_POINTS_IN_ENTITY) {
                        Error(_("Cannot add spline point: maximum number of points reached."));
                        return;
                    }

                    SS.UndoRemember();
                    r->extraPoints++;
                    SS.MarkGroupDirtyByEntity(gs.entity[0]);
                    SS.GenerateAll(SolveSpaceUI::Generate::REGEN);

                    Entity *e = SK.GetEntity(r->h.entity(0));
                    for(int i = MAX_POINTS_IN_ENTITY; i > addAfterPoint + 1; i--) {
                        Entity *p0 = SK.entity.FindByIdNoOops(e->point[i]);
                        if(p0 == NULL) continue;
                        Entity *p1 = SK.GetEntity(e->point[i - 1]);
                        ReplacePointInConstraints(p1->h, p0->h);
                        p0->PointForceTo(p1->PointGetNum());
                    }
                    Entity *p = SK.GetEntity(e->point[addAfterPoint + 1]);
                    p->PointForceTo(v);
                    SS.MarkGroupDirtyByEntity(gs.entity[0]);
                    ClearSelection();
                });
            }
        }
        if(gs.entities == gs.n) {
            menu->AddItem(_("Toggle Construction"),
                []() { MenuRequest(Command::CONSTRUCTION); });
        }

        if(gs.points == 1) {
            Entity *p = SK.GetEntity(gs.point[0]);
            Constraint *c = nullptr;
            IdList<Constraint,hConstraint> *lc = &(SK.constraint);
            for(Constraint &ci : *lc) {
                if(ci.type != Constraint::Type::POINTS_COINCIDENT) continue;
                if(ci.ptA == p->h || ci.ptB == p->h) {
                    c = &ci;
                    break;
                }
            }
            if(c) {
                menu->AddItem(_("Delete Point-Coincident Constraint"), [this, p]() {
                    if(!p->IsPoint()) return;

                    SS.UndoRemember();
                    SK.constraint.ClearTags();
                    for(Constraint &c : SK.constraint) {
                        if(c.type != Constraint::Type::POINTS_COINCIDENT) continue;
                        if(c.ptA == p->h || c.ptB == p->h) {
                            c.tag = 1;
                        }
                    }
                    SK.constraint.RemoveTagged();
                    ClearSelection();
                });
            }
        }
        // And what the motion tools can do with it: watch dimensions through
        // the moves, or make them design variables; measure the clearance
        // between two things; preview the paths of points.
        // And in pose mode, lock them against a drag that shapes a pose.
        bool watchable = false, designable = false, signable = false,
             lockable = false, unlockable = false;
        Group *active = SK.group.FindByIdNoOops(activeGroup);
        hEntity line = (gs.lineSegments == 1) ? gs.entity[0] : Entity::NO_ENTITY;
        for(hConstraint hc : gs.constraint) {
            Constraint *c = SK.constraint.FindByIdNoOops(hc);
            if(!c) continue;
            if(c->CanBeWatched() && !c->watched) watchable = true;
            if(c->CanBeDesignVariable() && !c->designVar) designable = true;
            if(gs.constraints == 1 && SS.RailOfDistance(hc, line).v) signable = true;
            if(active && active->poseMode && c->group == active->h && c->CanBeLockedWhileShaping()) {
                if(c->poseLocked) {
                    unlockable = true;
                } else {
                    lockable = true;
                }
            }
        }
        bool clearance = (gs.n == 2 && gs.constraints == 0),
             paths = active && active->PoseModeActive() && gs.points + gs.entities > 0 &&
                     gs.constraints == 0;
        // A point, as an arm's base, with perhaps a line to measure from.
        bool chain = active && !active->PoseModeActive() && gs.points == 1 &&
                     gs.constraints == 0 && gs.n <= 1 + gs.lineSegments && gs.lineSegments <= 1;
        // Points and curves, as a body: to hold rigid, or dimension till its
        // shape is determined; and of a rigid body, to unrigid.
        std::vector<hEntity> bodyEntities = gs.point;
        bodyEntities.insert(bodyEntities.end(), gs.entity.begin(), gs.entity.end());
        SolveSpaceUI::BodyParts parts;
        bool bodyable = gs.constraints == 0 && (gs.entities > 0 || gs.points > 1) &&
                        SS.GatherBody(bodyEntities, &parts, NULL, /*quiet=*/true);
        bool unrigidable = false;
        for(const SolveSpaceUI::RigidBody &b : SS.RigidBodiesOf(activeGroup)) {
            for(hConstraint hc : gs.constraint) {
                if(std::find(b.constraints.begin(), b.constraints.end(), hc) != b.constraints.end()) {
                    unrigidable = true;
                }
            }
            for(hEntity p : b.points) {
                if(std::find(parts.points.begin(), parts.points.end(), p) != parts.points.end()) {
                    unrigidable = true;
                }
            }
        }
        // And points and curves, to find the other arrangements they could be in.
        bool flippable = gs.constraints == 0 && gs.faces == 0 && gs.points + gs.entities > 0;
        // And dimensions of the active group, as a way of driving it: to make
        // a drive set of them, greyed if one can't be, saying why; and of the
        // sets they're in, which drives, greyed likewise.
        bool dimensions = active && active->h != Group::HGROUP_REFERENCES &&
                          gs.n == 0 && gs.constraints > 0;
        for(hConstraint hc : gs.constraint) {
            Constraint *c = SK.constraint.FindByIdNoOops(hc);
            dimensions = dimensions && c && c->group == activeGroup && c->HasLabel() &&
                         c->type != Constraint::Type::COMMENT;
        }
        std::string newSetWhyNot;
        std::vector<SolveSpaceUI::DriveSetChoice> driveChoices;
        if(dimensions) {
            newSetWhyNot = SS.NewDriveSetWhyNot(activeGroup, gs.constraint);
            driveChoices = SS.DriveSetChoices(activeGroup, gs.constraint);
        }
        if(watchable || designable || signable || clearance || paths || chain ||
           lockable || unlockable || bodyable || unrigidable || flippable || dimensions) {
            menu->AddSeparator();
        }
        if(dimensions) {
            hGroup hg = activeGroup;
            std::string label = _("New Drive Set");
            if(!newSetWhyNot.empty()) label += "  (" + newSetWhyNot + ")";
            std::vector<hConstraint> chosen = gs.constraint;
            Platform::MenuItemRef item = menu->AddItem(label, [this, hg, chosen]() {
                if(!SS.NewDriveSet(hg, chosen)) return;
                ClearSelection();
                // Where it's listed, to switch, rename, and so on.
                SS.TW.GoToScreen(TextWindow::Screen::GROUP_INFO);
                SS.TW.shown.group = hg;
                SS.ScheduleShowTW();
                ForceTextWindowShown();
            }, /*mnemonics=*/false);
            item->SetEnabled(newSetWhyNot.empty());
        }
        if(!driveChoices.empty()) {
            hGroup hg = activeGroup;
            std::string title = _("Drive By");
            if(active->PoseModeActive()) {
                title = ssprintf(_("Drive the Move %s By"),
                                 active->PoseMoveName(active->PoseDriversTo(active->poseS) - 1)
                                     .c_str());
            }
            Platform::MenuRef sets = menu->AddSubMenu(title);
            for(const SolveSpaceUI::DriveSetChoice &choice : driveChoices) {
                std::string label = choice.set > 0 ? active->DriveSetName(choice.set - 1)
                                                   : std::string(_("free, to drag"));
                if(!choice.whyNot.empty()) label += "  (" + choice.whyNot + ")";
                int set = choice.set;
                Platform::MenuItemRef item = sets->AddItem(label, [hg, set]() {
                    SS.SwitchDriveSet(hg, set);
                }, /*mnemonics=*/false);
                item->SetIndicator(Platform::MenuItem::Indicator::RADIO_MARK);
                item->SetActive(choice.driving);
                item->SetEnabled(choice.whyNot.empty());
            }
        }
        if(lockable) {
            menu->AddItem(_("Lock Against Pose Drags"),
                []() { MotionWindow::MenuMotion(Command::MOTION_LOCK); });
        }
        if(unlockable) {
            menu->AddItem(_("Unlock for Pose Drags"),
                []() { MotionWindow::MenuMotion(Command::MOTION_UNLOCK); });
        }
        if(signable) {
            menu->AddItem(_("Make Signed Along Its Line"),
                []() { MotionWindow::MenuMotion(Command::MOTION_MAKE_SIGNED); });
        }
        if(chain) {
            menu->AddItem(_("Dimension Arm as a Chain From Here"),
                []() { MotionWindow::MenuMotion(Command::MOTION_MAKE_CHAIN); });
        }
        if(bodyable) {
            menu->AddItem(_("Make Rigid"),
                []() { MotionWindow::MenuMotion(Command::MOTION_MAKE_RIGID); });
        }
        if(unrigidable) {
            menu->AddItem(_("Unrigid"),
                []() { MotionWindow::MenuMotion(Command::MOTION_UNRIGID); });
        }
        if(bodyable && !unrigidable) {
            menu->AddItem(_("Fully Dimension"),
                []() { MotionWindow::MenuMotion(Command::MOTION_FULLY_DIMENSION); });
        }
        if(flippable) {
            menu->AddItem(_("Find Branch Flips"),
                []() { MotionWindow::MenuMotion(Command::MOTION_BRANCH_FLIPS); });
        }
        // Of one line, in pose mode: the motion set's poses mirrored across it.
        if(gs.n == 1 && gs.lineSegments == 1 && gs.constraints == 0) {
            Group *pg = SK.group.FindByIdNoOops(activeGroup);
            if(pg && pg->PoseModeActive()) {
                menu->AddItem(_("Mirror Motion Set Across This Line"),
                    []() { MotionWindow::MenuMotion(Command::MOTION_MIRROR); });
            }
        }
        if(watchable) {
            menu->AddItem(_("Watch Through the Moves"),
                []() { MotionWindow::MenuMotion(Command::MOTION_WATCH); });
        }
        if(designable) {
            menu->AddItem(_("Make Design Variable"),
                []() { MotionWindow::MenuMotion(Command::MOTION_DESIGN_VAR); });
        }
        if(clearance) {
            // But not of a body picked from the envelope, which only a rule
            // can be of.
            if(gs.bodies == 0) {
                menu->AddItem(_("Measure Clearance"),
                    []() { Constraint::MenuConstrain(Command::CLEARANCE); });
            }
            // Or kept to an overlap rule: the first selected to the second.
            Platform::MenuRef rules = menu->AddSubMenu(_("Overlap Rule"));
            rules->AddItem(_("Keep Inside"),
                []() { Constraint::MenuConstrain(Command::KEEP_INSIDE); });
            rules->AddItem(_("Keep Overlapping"),
                []() { Constraint::MenuConstrain(Command::KEEP_OVERLAPPING); });
            rules->AddItem(_("Keep Apart"),
                []() { Constraint::MenuConstrain(Command::KEEP_APART); });
            rules->AddItem(_("Keep Not Inside"),
                []() { Constraint::MenuConstrain(Command::KEEP_NOT_INSIDE); });
        }
        if(paths) {
            // Of these, instead of any previewed already; the group's paths
            // drawn, if they weren't, as one step.
            menu->AddItem(_("Preview Paths"), [this]() {
                GroupSelection();
                std::vector<hEntity> of = gs.point;
                of.insert(of.end(), gs.entity.begin(), gs.entity.end());
                if(Act::PreviewPaths(activeGroup, /*on=*/true, of)) ClearSelection();
            });
        }

        menu->AddSeparator();
        if(LockedInWorkplane()) {
            menu->AddItem(_("Cut"),
                []() { MenuClipboard(Command::CUT); });
            menu->AddItem(_("Copy"),
                []() { MenuClipboard(Command::COPY); });
        }
    } else {
        menu->AddItem(_("Select All"),
            []() { MenuEdit(Command::SELECT_ALL); });
    }

    if((!SS.clipboard.r.IsEmpty() || !SS.clipboard.c.IsEmpty()) && LockedInWorkplane()) {
        menu->AddItem(_("Paste"),
            []() { MenuClipboard(Command::PASTE); });
        menu->AddItem(_("Paste Transformed..."),
            []() { MenuClipboard(Command::PASTE_TRANSFORM); });
    }

    if(itemsSelected) {
        menu->AddItem(_("Delete"),
            []() { MenuClipboard(Command::DELETE); });
        menu->AddSeparator();
        menu->AddItem(_("Unselect All"),
            []() { MenuEdit(Command::UNSELECT_ALL); });
    }
    // If only one item is selected, then it must be the one that we just
    // selected from the hovered item; in which case unselect all and hovered
    // are equivalent.
    if(!hover.IsEmpty() && selection.n > 1) {
        menu->AddItem(_("Unselect Hovered"), [this] {
            if(!hover.IsEmpty()) {
                MakeUnselected(&hover, /*coincidentPointTrick=*/true);
            }
        });
    }

    if(itemsSelected) {
        menu->AddSeparator();
        menu->AddItem(_("Zoom to Fit"),
            []() { MenuView(Command::ZOOM_TO_FIT); });
    }

    {
        // As a dialog is: its items hold what's in the sketch as it is now.
        Platform::DialogUp up;
        menu->PopUp();
    }

    context.active = false;
    SS.ScheduleShowTW();
}

hRequest GraphicsWindow::AddRequest(Request::Type type) {
    return AddRequest(type, /*rememberForUndo=*/true);
}
hRequest GraphicsWindow::AddRequest(Request::Type type, bool rememberForUndo) {
    if(rememberForUndo) SS.UndoRemember();

    Request r = {};
    r.group = activeGroup;
    Group *g = SK.GetGroup(activeGroup);
    if(g->type == Group::Type::DRAWING_3D || g->type == Group::Type::DRAWING_WORKPLANE
       || type == Request::Type::DATUM_POINT) {
        r.construction = false;
    } else {
        r.construction = true;
    }
    r.workplane = ActiveWorkplane();
    r.type = type;
    SK.request.AddAndAssignId(&r);

    // We must regenerate the parameters, so that the code that tries to
    // place this request's entities where the mouse is can do so. But
    // we mustn't try to solve until reasonable values have been supplied
    // for these new parameters, or else we'll get a numerical blowup.
    r.Generate(&SK.entity, &SK.param);
    SS.MarkGroupDirty(r.group);
    return r.h;
}

Vector GraphicsWindow::SnapToEntityByScreenPoint(Point2d pp, hEntity he) {
    Entity *e = SK.GetEntity(he);
    if(e->IsPoint()) return e->PointGetNum();
    SEdgeList *edges = e->GetOrGenerateEdges();

    double minD = -1.0f;
    double k = 0.0;
    const SEdge *edge = NULL;
    for(const auto &e : edges->l) {
        Point2d p0 = ProjectPoint(e.a);
        Point2d p1 = ProjectPoint(e.b);
        Point2d dir = p1.Minus(p0);
        double d = pp.DistanceToLine(p0, dir, /*asSegment=*/true);
        if(minD > 0.0 && d > minD) continue;
        minD = d;
        k = pp.Minus(p0).Dot(dir) / dir.Dot(dir);
        edge = &e;
    }
    if(edge == NULL) return UnProjectPoint(pp);
    return edge->a.Plus(edge->b.Minus(edge->a).ScaledBy(k));
}

bool GraphicsWindow::ConstrainPointByHovered(hEntity pt, const Point2d *projected) {
    // Not onto a body hovered in the envelope, which is no one curve.
    if(!hover.entity.v || hover.body) return false;

    Entity *point = SK.GetEntity(pt);
    Entity *e = SK.GetEntity(hover.entity);
    if(e->IsPoint()) {
        point->PointForceTo(e->PointGetNum());
        Constraint::ConstrainCoincident(e->h, pt);
        return true;
    }
    if(e->IsCircle()) {
        if(projected != NULL) {
            Vector snapPos = SnapToEntityByScreenPoint(*projected, e->h);
            point->PointForceTo(snapPos);
        }
        Constraint::Constrain(Constraint::Type::PT_ON_CIRCLE,
            pt, Entity::NO_ENTITY, e->h);
        return true;
    }
    if(e->type == Entity::Type::LINE_SEGMENT) {
        if(projected != NULL) {
            Vector snapPos = SnapToEntityByScreenPoint(*projected, e->h);
            point->PointForceTo(snapPos);
        }
        Constraint::Constrain(Constraint::Type::PT_ON_LINE,
            pt, Entity::NO_ENTITY, e->h);
        return true;
    }
    if(e->type == Entity::Type::CUBIC || e->type == Entity::Type::CUBIC_PERIODIC) {
        if(projected != NULL) {
            Vector snapPos = SnapToEntityByScreenPoint(*projected, e->h);
            point->PointForceTo(snapPos);
        }
        Constraint::Constrain(Constraint::Type::PT_ON_CUBIC,
            pt, Entity::NO_ENTITY, e->h);
        return true;
    }

    return false;
}

bool GraphicsWindow::MouseEvent(Platform::MouseEvent event) {
    using Platform::MouseEvent;
    double width, height;
    window->GetContentSize(&width, &height);

    event.x = event.x - width / 2;
    event.y = height / 2 - event.y;

    switch(event.type) {
        case MouseEvent::Type::MOTION:
            // Moved with none held, neither is, wherever it was let go; but
            // with the left held too, which is what's said of the two, the
            // middle may still be.
            if(event.button == MouseEvent::Button::NONE) orig.middleOrRightDown = false;
            this->MouseMoved(event.x, event.y,
                             event.button == MouseEvent::Button::LEFT,
                             event.button == MouseEvent::Button::MIDDLE,
                             event.button == MouseEvent::Button::RIGHT,
                             event.shiftDown,
                             event.controlDown);
            break;

        case MouseEvent::Type::PRESS:
            if(event.button == MouseEvent::Button::LEFT) {
                this->MouseLeftDown(event.x, event.y, event.shiftDown, event.controlDown);
            } else if(event.button == MouseEvent::Button::MIDDLE ||
                      event.button == MouseEvent::Button::RIGHT) {
                orig.middleOrRightDown = true;
                this->MouseMiddleOrRightDown(event.x, event.y);
            }
            break;

        case MouseEvent::Type::DBL_PRESS:
            if(event.button == MouseEvent::Button::LEFT) {
                this->MouseLeftDoubleClick(event.x, event.y);
            }
            break;

        case MouseEvent::Type::RELEASE:
            if(event.button != MouseEvent::Button::LEFT) orig.middleOrRightDown = false;
            if(event.button == MouseEvent::Button::LEFT) {
                this->MouseLeftUp(event.x, event.y, event.shiftDown, event.controlDown);
            } else if(event.button == MouseEvent::Button::RIGHT) {
                this->MouseRightUp(event.x, event.y);
            }
            break;

        case MouseEvent::Type::SCROLL_VERT:
            // With the push brush, its size, unless it's to zoom.
            if(!event.controlDown && (pushBrush.circle.v ||
               (pending.operation == Pending::COMMAND &&
                pending.command == Command::PUSH_BRUSH))) {
                SizePushBrush(event.shiftDown ? event.scrollDelta / 10 : event.scrollDelta);
                break;
            }
            // Over the label of a dimension that's selected, it steps it, as
            // its spinners do; a tenth as far with Shift. Not one that's held
            // in every move, whose value is the same in every pose, which
            // scrolling past would change in all of them. The rest of a turn
            // of the wheel steps the same one, though stepping it has taken
            // its label from under the mouse, and doesn't zoom.
            if(!event.controlDown && event.scrollDelta != 0) {
                int64_t now = GetMilliseconds();
                hConstraint which = hover.constraint;
                if(!which.v && wheelOf.v && now - wheelAt < 400) which = wheelOf;
                Constraint *c = SK.constraint.FindByIdNoOops(which);
                bool selected = false;
                for(Selection *s = selection.First(); s; s = selection.NextAfter(s)) {
                    selected = selected || (c && s->constraint.v == c->h.v);
                }
                if(selected && c->CanNudge() && !c->HeldInEveryPose()) {
                    double by = (event.scrollDelta > 0) ? 1 : -1;
                    wheelOf = c->h;
                    if(c->Nudge(event.shiftDown ? by / 10 : by)) SS.GenerateAll();
                    wheelAt = GetMilliseconds();
                    SS.ScheduleShowTW();
                    Invalidate();
                    break;
                }
            }
            this->MouseScroll(event.shiftDown ? event.scrollDelta / 10 : event.scrollDelta);
            break;

        case MouseEvent::Type::LEAVE:
            // Nor, gone from the window, which then hears nothing of it, as
            // where it's let go; as the motion window's scrubbing isn't.
            orig.middleOrRightDown = false;
            this->MouseLeave();
            break;
    }

    return true;
}

void GraphicsWindow::MouseLeftDown(double mx, double my, bool shiftDown, bool ctrlDown) {
    orig.mouseDown = true;

    if(window->IsEditorVisible()) {
        orig.mouse = Point2d::From(mx, my);
        orig.mouseOnButtonDown = orig.mouse;
        window->HideEditor();
        return;
    }
    SS.TW.HideEditControl();

    if(SS.showToolbar) {
        if(ToolbarMouseDown((int)mx, (int)my)) return;
    }

    // This will be clobbered by MouseMoved below.
    bool hasConstraintSuggestion = pending.hasSuggestion;
    Constraint::Type constraintSuggestion = pending.suggestion;

    // Make sure the hover is up to date.
    MouseMoved(mx, my, /*leftDown=*/false, /*middleDown=*/false, /*rightDown=*/false,
        /*shiftDown=*/false, /*ctrlDown=*/false);
    orig.mouse.x = mx;
    orig.mouse.y = my;
    orig.mouseOnButtonDown = orig.mouse;
    Point2d mouse = Point2d::From(mx, my);

    // The current mouse location
    Vector v = offset.ScaledBy(-1);
    v = v.Plus(projRight.ScaledBy(mx/scale));
    v = v.Plus(projUp.ScaledBy(my/scale));

    hRequest hr = {};
    hConstraint hc = {};
    switch(pending.operation) {
        case Pending::COMMAND:
            // What's drawn from here may snap to an image under it.
            SS.StartImageSnap();
            switch(pending.command) {
                case Command::DATUM_POINT:
                    hr = AddRequest(Request::Type::DATUM_POINT);
                    SK.GetEntity(hr.entity(0))->PointForceTo(v);
                    ConstrainPointByHovered(hr.entity(0), &mouse);

                    ClearSuper();
                    break;

                case Command::LINE_SEGMENT:
                case Command::CONSTR_SEGMENT:
                    hr = AddRequest(Request::Type::LINE_SEGMENT);
                    SK.GetRequest(hr)->construction = (pending.command == Command::CONSTR_SEGMENT);
                    SK.GetEntity(hr.entity(1))->PointForceTo(v);
                    ConstrainPointByHovered(hr.entity(1), &mouse);

                    ClearSuper();
                    AddToPending(hr);

                    pending.operation = Pending::DRAGGING_NEW_LINE_POINT;
                    pending.request = hr;
                    pending.point = hr.entity(2);
                    pending.description = _("click next point of line, or press Esc");
                    SK.GetEntity(pending.point)->PointForceTo(v);
                    break;

                case Command::RECTANGLE: {
                    if(!SS.GW.LockedInWorkplane()) {
                        Error(_("Can't draw rectangle in 3d; first, activate a workplane "
                                "with Sketch -> In Workplane."));
                        ClearSuper();
                        break;
                    }
                    hRequest lns[4];
                    int i;
                    SS.UndoRemember();
                    for(i = 0; i < 4; i++) {
                        lns[i] = AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
                        AddToPending(lns[i]);
                    }
                    for(i = 0; i < 4; i++) {
                        Constraint::ConstrainCoincident(
                            lns[i].entity(1), lns[(i+1)%4].entity(2));
                        SK.GetEntity(lns[i].entity(1))->PointForceTo(v);
                        SK.GetEntity(lns[i].entity(2))->PointForceTo(v);
                    }
                    for(i = 0; i < 4; i++) {
                        Constraint::Constrain(
                            (i % 2) ? Constraint::Type::HORIZONTAL : Constraint::Type::VERTICAL,
                            Entity::NO_ENTITY, Entity::NO_ENTITY,
                            lns[i].entity(0));
                    }
                    if(ConstrainPointByHovered(lns[2].entity(1), &mouse)) {
                        Vector pos = SK.GetEntity(lns[2].entity(1))->PointGetNum();
                        for(i = 0; i < 4; i++) {
                            SK.GetEntity(lns[i].entity(1))->PointForceTo(pos);
                            SK.GetEntity(lns[i].entity(2))->PointForceTo(pos);
                        }
                    }

                    pending.operation = Pending::DRAGGING_NEW_POINT;
                    pending.point = lns[1].entity(2);
                    pending.description = _("click to place other corner of rectangle");
                    hr = lns[0];
                    break;
                }
                case Command::CIRCLE:
                    hr = AddRequest(Request::Type::CIRCLE);
                    // Centered where we clicked
                    SK.GetEntity(hr.entity(1))->PointForceTo(v);
                    // Normal to the screen
                    SK.GetEntity(hr.entity(32))->NormalForceTo(
                        Quaternion::From(SS.GW.projRight, SS.GW.projUp));
                    // Initial radius zero
                    SK.GetEntity(hr.entity(64))->DistanceForceTo(0);

                    ConstrainPointByHovered(hr.entity(1), &mouse);

                    ClearSuper();
                    AddToPending(hr);

                    pending.operation = Pending::DRAGGING_NEW_RADIUS;
                    pending.circle = hr.entity(0);
                    pending.description = _("click to set radius");
                    break;

                case Command::ARC: {
                    if(!SS.GW.LockedInWorkplane()) {
                        Error(_("Can't draw arc in 3d; first, activate a workplane "
                                "with Sketch -> In Workplane."));
                        ClearPending();
                        break;
                    }
                    hr = AddRequest(Request::Type::ARC_OF_CIRCLE);
                    // This fudge factor stops us from immediately failing to solve
                    // because of the arc's implicit (equal radius) tangent.
                    Vector adj = SS.GW.projRight.WithMagnitude(2/SS.GW.scale);
                    SK.GetEntity(hr.entity(1))->PointForceTo(v.Minus(adj));
                    SK.GetEntity(hr.entity(2))->PointForceTo(v);
                    SK.GetEntity(hr.entity(3))->PointForceTo(v);
                    ConstrainPointByHovered(hr.entity(2), &mouse);

                    ClearSuper();
                    AddToPending(hr);

                    pending.operation = Pending::DRAGGING_NEW_ARC_POINT;
                    pending.point = hr.entity(3);
                    pending.description = _("click to place point");
                    break;
                }
                case Command::CUBIC:
                    hr = AddRequest(Request::Type::CUBIC);
                    SK.GetEntity(hr.entity(1))->PointForceTo(v);
                    SK.GetEntity(hr.entity(2))->PointForceTo(v);
                    SK.GetEntity(hr.entity(3))->PointForceTo(v);
                    SK.GetEntity(hr.entity(4))->PointForceTo(v);
                    ConstrainPointByHovered(hr.entity(1), &mouse);

                    ClearSuper();
                    AddToPending(hr);

                    pending.operation = Pending::DRAGGING_NEW_CUBIC_POINT;
                    pending.point = hr.entity(4);
                    pending.description = _("click next point of cubic, or press Esc");
                    break;

                case Command::WORKPLANE:
                    if(LockedInWorkplane()) {
                        Error(_("Sketching in a workplane already; sketch in 3d before "
                                "creating new workplane."));
                        ClearSuper();
                        break;
                    }
                    hr = AddRequest(Request::Type::WORKPLANE);
                    SK.GetEntity(hr.entity(1))->PointForceTo(v);
                    SK.GetEntity(hr.entity(32))->NormalForceTo(
                        Quaternion::From(SS.GW.projRight, SS.GW.projUp));
                    ConstrainPointByHovered(hr.entity(1), &mouse);

                    ClearSuper();
                    break;

                case Command::TTF_TEXT: {
                    if(!SS.GW.LockedInWorkplane()) {
                        Error(_("Can't draw text in 3d; first, activate a workplane "
                                "with Sketch -> In Workplane."));
                        ClearSuper();
                        break;
                    }
                    hr = AddRequest(Request::Type::TTF_TEXT);
                    AddToPending(hr);
                    Request *r = SK.GetRequest(hr);
                    r->str = "Abc";
                    r->font = Platform::embeddedFont;

                    for(int i = 1; i <= 4; i++) {
                        SK.GetEntity(hr.entity(i))->PointForceTo(v);
                    }

                    pending.operation = Pending::DRAGGING_NEW_POINT;
                    pending.point = hr.entity(3);
                    pending.description = _("click to place bottom right of text");
                    break;
                }

                case Command::IMAGE: {
                    if(!SS.GW.LockedInWorkplane()) {
                        Error(_("Can't draw image in 3d; first, activate a workplane "
                                "with Sketch -> In Workplane."));
                        ClearSuper();
                        break;
                    }
                    hr = AddRequest(Request::Type::IMAGE);
                    AddToPending(hr);
                    Request *r = SK.GetRequest(hr);
                    r->file = pending.filename;
                    r->construction = true;

                    for(int i = 1; i <= 4; i++) {
                        SK.GetEntity(hr.entity(i))->PointForceTo(v);
                    }

                    pending.operation = Pending::DRAGGING_NEW_POINT;
                    pending.point = hr.entity(3);
                    pending.description = "click to place bottom right of image";
                    break;
                }

                case Command::IMAGE_FIT_PICK:
                    SS.PickImageFitPoint(v, hover.body ? Entity::NO_ENTITY : hover.entity);
                    break;

                case Command::PUSH_BRUSH:
                    BeginBrushPush(PushBrushAt(mouse));
                    break;

                case Command::COMMENT: {
                    ClearSuper();
                    Constraint c = {};
                    c.group       = SS.GW.activeGroup;
                    c.workplane   = SS.GW.ActiveWorkplane();
                    c.type        = Constraint::Type::COMMENT;
                    c.disp.offset = v;
                    c.comment     = _("NEW COMMENT -- DOUBLE-CLICK TO EDIT");
                    hc = Constraint::AddConstraint(&c);
                    break;
                }
                default: ssassert(false, "Unexpected pending menu id");
            }
            break;

        case Pending::DRAGGING_RADIUS:
            ClearPending();
            break;

        case Pending::DRAGGING_NEW_POINT:
        case Pending::DRAGGING_NEW_ARC_POINT: {
            ConstrainPointByHovered(pending.point, &mouse);
            std::vector<hRequest> drawn = SS.BeingDrawn();
            ClearPending();
            SS.SnapDrawnToImage(drawn);
            break;
        }

        case Pending::DRAGGING_NEW_RADIUS: {
            std::vector<hRequest> drawn = SS.BeingDrawn();
            ClearPending();
            SS.SnapDrawnToImage(drawn);
            break;
        }

        case Pending::DRAGGING_NEW_CUBIC_POINT: {
            hRequest hr = pending.point.request();
            Request *r = SK.GetRequest(hr);

            if(hover.entity == hr.entity(1) && r->extraPoints >= 2) {
                // They want the endpoints coincident, which means a periodic
                // spline instead.
                r->type = Request::Type::CUBIC_PERIODIC;
                // Remove the off-curve control points, which are no longer
                // needed here; so move [2,ep+1] down, skipping first pt.
                int i;
                for(i = 2; i <= r->extraPoints+1; i++) {
                    SK.GetEntity(hr.entity((i-1)+1))->PointForceTo(
                        SK.GetEntity(hr.entity(i+1))->PointGetNum());
                }
                // and move ep+3 down by two, skipping both
                SK.GetEntity(hr.entity((r->extraPoints+1)+1))->PointForceTo(
                  SK.GetEntity(hr.entity((r->extraPoints+3)+1))->PointGetNum());
                r->extraPoints -= 2;
                // And we're done.
                SS.MarkGroupDirty(r->group);
                ClearPending();
                break;
            }

            if(ConstrainPointByHovered(pending.point, &mouse)) {
                ClearPending();
                break;
            }

            Entity e;
            if(r->extraPoints >= (int)arraylen(e.point) - 4) {
                ClearPending();
                break;
            }

            (SK.GetRequest(hr)->extraPoints)++;
            SS.GenerateAll(SolveSpaceUI::Generate::REGEN);

            int ep = r->extraPoints;
            Vector last = SK.GetEntity(hr.entity(3+ep))->PointGetNum();

            SK.GetEntity(hr.entity(2+ep))->PointForceTo(last);
            SK.GetEntity(hr.entity(3+ep))->PointForceTo(v);
            SK.GetEntity(hr.entity(4+ep))->PointForceTo(v);
            pending.point = hr.entity(4+ep);
            break;
        }

        case Pending::DRAGGING_NEW_LINE_POINT: {
            if(hover.entity.v) {
                Entity *e = SK.GetEntity(hover.entity);
                if(e->IsPoint()) {
                    hRequest hrl = pending.point.request();
                    Entity *sp = SK.GetEntity(hrl.entity(1));
                    if(( e->PointGetNum()).Equals(
                       (sp->PointGetNum())))
                    {
                        // If we constrained by the hovered point, then we
                        // would create a zero-length line segment. That's
                        // not good, so just stop drawing.
                        ClearPending();
                        break;
                    }
                }
            }

            bool doneDragging = ConstrainPointByHovered(pending.point, &mouse);

            // Constrain the line segment horizontal or vertical if close enough
            if(hasConstraintSuggestion) {
                Constraint::TryConstrain(constraintSuggestion,
                    Entity::NO_ENTITY, Entity::NO_ENTITY, pending.request.entity(0));
            }

            // Onto a line of the image under it, if there's one it follows.
            SS.SnapDrawnToImage({ pending.request });

            if(doneDragging) {
                ClearPending();
                break;
            }

            // Create a new line segment, so that we continue drawing.
            hRequest hr = AddRequest(Request::Type::LINE_SEGMENT);
            ReplacePending(pending.request, hr);
            SK.GetRequest(hr)->construction = SK.GetRequest(pending.request)->construction;
            // Displace the second point of the new line segment slightly,
            // to avoid creating zero-length edge warnings.
            SK.GetEntity(hr.entity(2))->PointForceTo(
                v.Plus(projRight.ScaledBy(0.5/scale)));

            // Constrain the line segments to share an endpoint
            Constraint::ConstrainCoincident(pending.point, hr.entity(1));
            Vector pendingPos = SK.GetEntity(pending.point)->PointGetNum();
            SK.GetEntity(hr.entity(1))->PointForceTo(pendingPos);

            // And drag an endpoint of the new line segment
            pending.operation = Pending::DRAGGING_NEW_LINE_POINT;
            pending.request = hr;
            pending.point = hr.entity(2);
            pending.description = _("click next point of line, or press Esc");

            break;
        }

        case Pending::NONE:
        default:
            ClearPending();
            if(!hover.IsEmpty()) {
                if(!ctrlDown) {
                    hoverWasSelectedOnMousedown = IsSelected(&hover);
                    MakeSelected(&hover);
                } else {
                    MakeUnselected(&hover, /*coincidentPointTrick=*/true);
                }
            }
            break;
    }

    // Activate group with newly created request/constraint
    Group *g = NULL;
    if(hr.v != 0) {
        g = SK.GetGroup(SK.GetRequest(hr)->group);
    }
    if(hc.v != 0) {
        g = SK.GetGroup(SK.GetConstraint(hc)->group);
    }
    if(g != NULL) {
        g->visible = true;
    }

    SS.ScheduleShowTW();
    Invalidate();
}

void GraphicsWindow::MouseLeftUp(double mx, double my, bool shiftDown, bool ctrlDown) {
    orig.mouseDown = false;

    switch(pending.operation) {
        case Pending::DRAGGING_ALONG_PATH:
            // Only S moved, so the moves are as they were.
            if(!hoverWasSelectedOnMousedown) ClearSelection();
            hoverWasSelectedOnMousedown = false;
            ClearPending();
            Invalidate();
            break;

        case Pending::DRAGGING_DIM_VALUE:
            // Where it was taken stays; the grip stays too, as hovered.
            SS.lastNudge.h = {};
            ClearPending();
            SS.ScheduleShowTW();
            Invalidate();
            break;

        case Pending::DRAGGING_POINTS:
        case Pending::DRAGGING_CONSTRAINT:
        case Pending::DRAGGING_NORMAL:
        case Pending::DRAGGING_RADIUS:
            // The push brush, let go with Shift, left where it is.
            if(pushBrush.circle.v) pushBrush.leave = shiftDown;
            if(!hoverWasSelectedOnMousedown) {
                // And then clear the selection again, since they
                // probably didn't want that selected if they just
                // were dragging it.
                ClearSelection();
            }
            hoverWasSelectedOnMousedown = false;
            SS.extraLine.draw = false;
            ClearPending();
            // In pose mode, S was free while dragging, but now is fixed again
            // where the drag left it; or the joints were, shaping a pose, and
            // now hold where it left them. Solve for that, and for the paths.
            if(SK.GetGroup(activeGroup)->poseMode) {
                SS.MarkGroupDirty(activeGroup);
            }
            Invalidate();
            break;

        case Pending::DRAGGING_MARQUEE:
            SelectByMarquee();
            ClearPending();
            Invalidate();
            break;

        case Pending::DRAGGING_PIN:
            // Let go: the poses taught as it left them, and solved.
            hoverWasSelectedOnMousedown = false;
            ClearPending();
            SS.MarkGroupDirty(activeGroup);
            Invalidate();
            break;

        case Pending::NONE:
            if(hover.IsEmpty() && !ctrlDown) {
                ClearSelection();
            }
            break;

        default:
            break;  // do nothing
    }
}

// Whether the value is a distance, so in the units that the user has chosen.
bool Constraint::ValueIsDistance() const {
    switch(type) {
        case Type::ANGLE:
        case Type::LENGTH_RATIO:
        case Type::ARC_ARC_LEN_RATIO:
        case Type::ARC_LINE_LEN_RATIO:
            return false;
        default:
            return true;
    }
}

// Whether what it measures can be negative: a length or a diameter can't, nor
// can a ratio of lengths, nor the distance from a point to a line in 3d, which
// is only signed in a workplane. A plain angle is solved by its cosine, so it
// can be solved for with a negative value, just as for the positive one.
bool Constraint::ValueCanBeNegative() const {
    switch(type) {
        case Type::PT_PT_DISTANCE:
        case Type::CLEARANCE:
        case Type::OVERLAP_INSIDE:
        case Type::OVERLAP_OVERLAPS:
        case Type::OVERLAP_APART:
        case Type::OVERLAP_NOT_INSIDE:
        case Type::DIAMETER:
        case Type::LENGTH_RATIO:
        case Type::ARC_ARC_LEN_RATIO:
        case Type::ARC_LINE_LEN_RATIO:
            return false;
        case Type::PT_LINE_DISTANCE:
            return workplane != Entity::FREE_IN_3D;
        default:
            return true;
    }
}

std::string Constraint::EditValueString() const {
    // A dimension that follows a joint angle has no value of its own to edit;
    // what's edited is how it follows it: its offset in degrees, or its ratio,
    // for a distance per degree, and its value when the joint is at zero.
    if(JointLeader()) {
        if(FollowsByOffset()) return SS.DegreeToString(jointOffset);
        double scale = ValueIsDistance() ? SS.MmPerUnit() : 1;
        if(EXACT(jointOffset == 0)) return ssprintf("%.6g", jointRatio / scale);
        return ssprintf("%.6g, %.6g", jointRatio / scale, jointOffset / scale);
    }

    // A joint angle is signed, and so is a signed distance made to show its
    // sign; everything else is edited as a magnitude.
    double value = (jointAngle || ShowsSign()) ? valA : fabs(valA);

    // If displayed as radius, also edit as radius.
    if(type == Type::DIAMETER && other)
        value /= 2;

    // Try showing value with default number of digits after decimal first.
    std::string editValue;
    if(type == Type::LENGTH_RATIO || type == Type::ARC_ARC_LEN_RATIO || type == Type::ARC_LINE_LEN_RATIO) {
        editValue = ssprintf("%.3f", value);
    } else if(type == Type::ANGLE) {
        editValue = SS.DegreeToString(value);
    } else {
        editValue = SS.MmToString(value, true);
        value /= SS.MmPerUnit();
    }
    // If that's not enough to represent it exactly, show the value with as many
    // digits after decimal as required, up to 10.
    int digits = 0;
    while(fabs(std::stod(editValue) - value) > 1e-10) {
        editValue = ssprintf("%.*f", digits, value);
        digits++;
    }
    return editValue;
}

void Constraint::SetValueFromExpr(Expr *e) {
    if(JointLeader()) {
        if(FollowsByOffset()) {
            jointOffset = e->Eval();
        } else {
            jointRatio = ValueIsDistance() ? SS.ExprToMm(e) : e->Eval();
        }
        return;
    }

    switch(type) {
        case Type::PROJ_PT_DISTANCE:
        case Type::PT_LINE_DISTANCE:
        case Type::PT_FACE_DISTANCE:
        case Type::PT_PLANE_DISTANCE:
        case Type::LENGTH_DIFFERENCE:
        case Type::ARC_ARC_DIFFERENCE:
        case Type::ARC_LINE_DIFFERENCE: {
            // The sign is not displayed to the user, but this is a signed
            // distance internally. To flip the sign, the user enters a
            // negative distance. Unless it's shown with its sign, when it's
            // just as typed.
            bool wasNeg = (valA < 0);
            if(ShowsSign()) {
                valA = SS.ExprToMm(e);
            } else if(wasNeg) {
                valA = -SS.ExprToMm(e);
            } else {
                valA = SS.ExprToMm(e);
            }
            break;
        }
        case Type::ANGLE:
            // No units conversion; a joint angle is signed and can be any
            // number of turns, but a plain angle is always positive.
            valA = jointAngle ? e->Eval() : fabs(e->Eval());
            break;

        case Type::LENGTH_RATIO:
        case Type::ARC_ARC_LEN_RATIO:
        case Type::ARC_LINE_LEN_RATIO:
            // These don't get the units conversion for distance, and
            // they're always positive
            valA = fabs(e->Eval());
            break;

        case Type::DIAMETER:
            valA = fabs(SS.ExprToMm(e));

            // If displayed and edited as radius, convert back
            // to diameter
            if(other)
                valA *= 2;
            break;

        default:
            // These are always positive, and they get the units conversion.
            valA = fabs(SS.ExprToMm(e));
            break;
    }
}

// In pose mode, one that's held in every move has the one value, in every
// pose, so that's where a new one goes.
bool Constraint::HeldInEveryPose() const {
    if(!CanChoosePoseDriver()) return false;
    int n = SK.GetGroup(group)->PoseCount();
    if(n < 2) return false;
    for(int to = 1; to < n; to++) {
        if(PoseStateIn(to) != Constraint::POSE_HELD) return false;
    }
    return true;
}

static void HoldInEveryPose(hConstraint hc) {
    Constraint *c = SK.constraint.FindByIdNoOops(hc);
    if(!c || !c->CanChoosePoseDriver()) return;
    int n = SK.GetGroup(c->group)->PoseCount();
    for(int to = 1; to < n; to++) {
        if(c->PoseStateIn(to) != Constraint::POSE_HELD) return;
    }
    for(int i = 0; i < n; i++) c->poseValue[i] = c->IsJointAngle() ? c->JointAngleValue() : c->valA;
}

// Whether its spinners can step it now: it has a value of its own, that it
// holds, not measures, or it measures at a pose, where what drives the pose
// is changed for it; and it isn't driving a move between poses with S in the
// middle of it, where a new value would turn pose mode off.
bool Constraint::CanNudge() const {
    if(!HasLabel() || type == Type::COMMENT || JointLeader()) return false;
    // With poses ticked, at each, wherever the group is.
    if(SS.AppliesAtTickedPoses(this)) return true;
    if(ActsAsReference()) return JogsDrivers();
    if(IsPoseDriver()) {
        double s = SK.GetGroup(group)->poseS;
        return fabs(s - floor(s + 0.5)) < 1e-6;
    }
    return true;
}

// Whether what's typed for it is taken, however it's typed: a comment's text;
// or a value, that it holds, not measures; or measures at a pose, where what
// drives the pose is changed for it; or at poses ticked.
bool Constraint::CanBeTyped() const {
    if(!HasLabel()) return false;
    if(type == Type::COMMENT) return true;
    return !ActsAsReference() || JogsDrivers() || SS.AppliesAtTickedPoses(this);
}

// Its value as it's typed: in the units shown, and as a radius, if shown so;
// and how far one step of its spinners takes that.
double Constraint::TypedValueNow(double *step) const {
    double value, by;
    switch(type) {
        case Type::ANGLE:
            value = jointAngle ? valA : fabs(valA);
            by = SS.nudgeAngle;
            break;
        case Type::LENGTH_RATIO:
        case Type::ARC_ARC_LEN_RATIO:
        case Type::ARC_LINE_LEN_RATIO:
            value = fabs(valA);
            by = 0.01;
            break;
        default:
            value = (ShowsSign() ? valA : fabs(valA)) / SS.MmPerUnit();
            if(type == Type::DIAMETER && other) value /= 2;
            by = SS.nudgeLength / SS.MmPerUnit();
            break;
    }
    if(step) *step = by;
    return value;
}

// What's typed for valA to be value: in the units shown, and as a radius, if
// shown so; and of a distance whose sign isn't shown, negative only to turn
// it to the other side, as typing does.
std::string Constraint::TypedTextFor(double value) const {
    double typed;
    switch(type) {
        case Type::ANGLE:
            typed = jointAngle ? value : fabs(value);
            break;
        case Type::LENGTH_RATIO:
        case Type::ARC_ARC_LEN_RATIO:
        case Type::ARC_LINE_LEN_RATIO:
            typed = fabs(value);
            break;
        default:
            if(ShowsSign()) {
                typed = value;
            } else {
                typed = ((value < 0) == (valA < 0)) ? fabs(value) : -fabs(value);
            }
            typed /= SS.MmPerUnit();
            if(type == Type::DIAMETER && other) typed /= 2;
            break;
    }
    return ssprintf("%.17g", typed);
}

// Whether what's typed for it is how much, its sign not its own: so a
// negative value typed is refused, not taken as its opposite. A distance
// whose sign isn't shown is negative to turn it to the other side, and a
// joint angle is signed.
static bool TypedAsHowMuch(const Constraint *c) {
    switch(c->type) {
        case Constraint::Type::PROJ_PT_DISTANCE:
        case Constraint::Type::PT_LINE_DISTANCE:
        case Constraint::Type::PT_FACE_DISTANCE:
        case Constraint::Type::PT_PLANE_DISTANCE:
        case Constraint::Type::LENGTH_DIFFERENCE:
        case Constraint::Type::ARC_ARC_DIFFERENCE:
        case Constraint::Type::ARC_LINE_DIFFERENCE:
            return false;
        case Constraint::Type::ANGLE:
            return !c->jointAngle;
        default:
            return true;
    }
}

// Why it can't be the value typed, in the units shown, as its spinners and
// typing both say.
static void SayCantBeNegative(const Constraint *c, double typed) {
    std::string what = c->ValueIsDistance() ? SS.MmToString(typed * SS.MmPerUnit(), true)
                                            : ssprintf("%.6g", typed);
    Error(_("This would make %s %s, but what it measures can't be zero or negative.%s"),
          c->DescriptionString().c_str(), what.c_str(), SS.HowToMakeSigned(c->h).c_str());
}

// Whether what it measures stepped to a typed value would be zero or less,
// which can't be.
static bool SteppedPastZero(const Constraint *c, double to) {
    bool plainAngle = (c->type == Constraint::Type::ANGLE && !c->jointAngle);
    return (!c->ValueCanBeNegative() || plainAngle) && to <= 1e-9;
}

// What's typed for it stepped that way, by that many steps; or nothing, if
// that would make what can't be negative zero or less.
std::string Constraint::NudgedText(double direction) const {
    double step, to = TypedValueNow(&step) + direction * step;
    if(SteppedPastZero(this, to)) return "";
    return ssprintf("%.12g", to);
}

// What valA would be, for that typed: in the units shown, and as a radius, if
// shown so, and on the side it is, for a distance whose sign isn't shown; or
// false, having said why, for how much it is typed negative, as typing it
// into its box is refused.
bool Constraint::ValueTyped(Expr *e, double *value) const {
    if(!JointLeader() && TypedAsHowMuch(this) && e->Eval() < 0) {
        SayCantBeNegative(this, e->Eval());
        return false;
    }
    Constraint c = *this;
    c.SetValueFromExpr(e);
    *value = c.valA;
    return true;
}

// Its value dragged with the mouse, as the wheel steps it: as far as the mouse
// has gone along the window, a pixel being a pixel of the sketch for a length,
// half a degree for an angle, and so much for a ratio; a tenth as far with
// Shift. As typed, to as many digits as are shown, so that what comes of it is
// a value as typed. What would make it zero or less, or can't be solved with
// what else is held, isn't taken: it stays where it last went, said along the
// foot of the window, and goes on once the mouse is back where it can.
void GraphicsWindow::DragDimValue(Point2d mp, bool fine) {
    Constraint *c = SK.constraint.FindByIdNoOops(pending.constraint);
    if(!c) {
        ClearPending();
        return;
    }
    double perPixel;
    int digits;
    if(c->type == Constraint::Type::ANGLE) {
        perPixel = 0.5;
        digits = SS.afterDecimalDegree;
    } else if(!c->ValueIsDistance()) {
        perPixel = 0.005;
        digits = 3;
    } else {
        perPixel = 1 / (scale * SS.MmPerUnit());
        digits = SS.UnitDigitsAfterDecimal();
    }
    if(fine) {
        perPixel /= 10;
        digits++;
    }
    dimDrag.taken += (mp.x - orig.mouse.x) * perPixel;
    orig.mouse = mp;
    double places = pow(10, digits);
    double target = floor((dimDrag.start + dimDrag.taken) * places + 0.5) / places;
    double step, now = c->TypedValueNow(&step);
    if(fabs(target - now) < 0.5 / places) return;
    double direction = (target - now) / step;
    hConstraint hc = c->h;
    if(c->NudgedText(direction).empty()) {
        SS.SetStatus("dim", "what it measures can't be zero or negative");
        return;
    }
    SS.SetStatus("dim", "");
    // One step for undo, however long it takes: the drag's, as it began.
    SS.lastNudge.h = hc;
    SS.lastNudge.at = GetMilliseconds();
    bool done = c->Nudge(direction);
    SS.GenerateAll();
    if(!done || !SS.ActiveGroupsOkay()) {
        if(done) {
            c = SK.constraint.FindByIdNoOops(hc);
            SS.lastNudge.h = hc;
            SS.lastNudge.at = GetMilliseconds();
            if(c) c->Nudge(-direction);
            SS.GenerateAll();
            SS.SetStatus("dim", "it can't go further: what's held doesn't let it");
        } else {
            // Refused, and said already, by what refused it; or not said.
            bool said = false;
            for(const auto &st : SS.status) said = said || st.key == "dim";
            if(!said) SS.SetStatus("dim", "it can't go further");
        }
    }
    SS.ScheduleShowTW();
    Invalidate();
}

// Step it up or down, as its spinners do, by the step for its kind, as if the
// value one step on had been typed; so a joint angle turns on through it, and
// at a pose, the pose is edited. Nothing that can't be negative is stepped
// to zero or below. Returns whether it was.
bool Constraint::Nudge(double direction) {
    if(!CanNudge()) return false;
    // Held down, or by the wheel, one step on from the last is undone with
    // it, as one; but not one asked for by a tool, which may ask for them
    // as fast as it likes, each its own step, nor the user's after it.
    int64_t now = GetMilliseconds();
    bool continues = SS.lastNudge.h.v == h.v && now - SS.lastNudge.at < 1000 &&
                     !SS.bridge.Answering();
    SS.lastNudge.h = h;
    hConstraint hc = h;
    SS.nudgeContinues = continues;
    bool done;
    if(SS.AppliesAtTickedPoses(this)) {
        // At each pose ticked, on from what it is there.
        done = SS.ChangeAtTickedPoses(h, [direction](Constraint *c) {
            return c->NudgedText(direction);
        });
    } else {
        // Not past zero, which it says, as typing does.
        std::string to = NudgedText(direction);
        if(to.empty()) {
            double step, would = TypedValueNow(&step) + direction * step;
            SayCantBeNegative(this, would);
        }
        done = !to.empty() && ApplyEditedValue(to);
    }
    SS.nudgeContinues = false;
    // And the prods it concerns pushed clear, as when it's typed.
    if(done) SS.PushProdsAfterEdit(hc);
    SS.lastNudge.h = SS.bridge.Answering() ? hConstraint{} : hc;
    SS.lastNudge.at = GetMilliseconds();
    return done;
}

// Set the value that the user typed, and solve. A joint angle is turned to its
// new value through the values in between, a step at a time, so that it turns
// the way the value says and as many times: from 90 to -90 turns clockwise,
// and from 0 to 720 turns twice, which matters when the result depends on the
// path. That also never asks the solver to start from the opposite of where it
// must end, from where it could turn either way.
//
// For a dimension that follows a joint angle by a ratio, that can be typed as
// "ratio" or "ratio, value at zero". Returns false, having changed nothing, if
// it can't be parsed, or if it would ask a dimension that can't be negative,
// like a length, to be.
bool Constraint::ApplyEditedValue(const std::string &typed) {
    // With poses ticked, at each of those.
    if(SS.AppliesAtTickedPoses(this)) {
        return SS.ChangeAtTickedPoses(h, [typed](Constraint *) { return typed; });
    }
    // Typed as += or -= so much, so much more or less than it is; not past
    // zero, for what can't be, as its spinners don't step it there.
    std::string s = typed;
    if(s.size() >= 2 && (s[0] == '+' || s[0] == '-') && s[1] == '=') {
        Expr *by = Expr::From(s.substr(2), /*popUpError=*/true);
        if(!by) return false;
        double delta = ValueIsDistance() ? SS.ExprToMm(by) / SS.MmPerUnit() : by->Eval();
        double to = TypedValueNow(NULL) + ((s[0] == '+') ? delta : -delta);
        if(!JointLeader() && SteppedPastZero(this, to)) {
            SayCantBeNegative(this, to);
            return false;
        }
        s = ssprintf("%.12g", to);
    }
    bool isJoint = (type == Type::ANGLE && jointAngle != 0);
    // What the joint angle is now, and the fields that decide it.
    double from = FollowedValue();
    double valA0 = valA, ratio0 = jointRatio, offset0 = jointOffset;

    size_t comma = s.find(',');
    if(JointLeader() && !FollowsByOffset() && comma != std::string::npos) {
        Expr *ratio  = Expr::From(s.substr(0, comma), /*popUpError=*/true);
        if(!ratio) return false;
        Expr *offset = Expr::From(s.substr(comma + 1), /*popUpError=*/true);
        if(!offset) return false;
        jointRatio  = ValueIsDistance() ? SS.ExprToMm(ratio)  : ratio->Eval();
        jointOffset = ValueIsDistance() ? SS.ExprToMm(offset) : offset->Eval();
    } else {
        Expr *e = Expr::From(s, /*popUpError=*/true);
        if(!e) return false;
        // How much it is, typed negative, refused, not taken as positive.
        if(!JointLeader() && TypedAsHowMuch(this) && e->Eval() < 0) {
            SayCantBeNegative(this, e->Eval());
            return false;
        }
        SetValueFromExpr(e);
    }

    // Nothing that can't be negative may be asked to be, whether it is this
    // one or one that follows it.
    auto refuse = [&](const Constraint *c, double value) {
        if(c->ValueCanBeNegative() || value > LENGTH_EPS) return false;
        std::string what = c->ValueIsDistance() ? SS.MmToString(value, true)
                                                : ssprintf("%.6g", value);
        Error(_("This would make %s %s, but what it measures can't be zero or "
                "negative. For a line segment that must move back past where it "
                "starts, make the line segment itself follow the joint angle: "
                "select it, not its length, which then follows by a distance "
                "along a rail, that can be negative."),
              c->DescriptionString().c_str(), what.c_str());
        valA = valA0;
        jointRatio = ratio0;
        jointOffset = offset0;
        return true;
    };
    if(JointLeader() && refuse(this, FollowedValue())) return false;
    // And one taking part in poses, which would be refused when moved to,
    // isn't put there: how far apart two points are can't be zero.
    if(!JointLeader() && poseTaught != 0 && !ValueCanBeNegative() && valA <= LENGTH_EPS) {
        std::string what = ValueIsDistance() ? SS.MmToString(valA, true)
                                             : ssprintf("%.6g", valA);
        Error(_("This would make %s %s, but what it measures can't be zero or negative.%s"),
              DescriptionString().c_str(), what.c_str(), SS.HowToMakeSigned(h).c_str());
        valA = valA0;
        return false;
    }
    if(isJoint) {
        double theta = FollowedValue();
        for(const Constraint &c : SK.constraint) {
            if(c.JointLeader() == this &&
               refuse(&c, c.jointRatio * theta + c.jointOffset)) return false;
        }
    }
    // Nor past its limits, whether this or one that follows it.
    auto pastLimits = [&](const Constraint *c, double value) {
        if(c->LimitsAllow(value)) return false;
        Error(_("This would make %s %s, which is outside its limits: %s."),
              c->DescriptionString().c_str(), c->LimitValueString(value).c_str(),
              c->LimitsString().c_str());
        valA = valA0;
        jointRatio = ratio0;
        jointOffset = offset0;
        return true;
    };
    if(pastLimits(this, FollowedValue())) return false;
    if(isJoint) {
        double theta = FollowedValue();
        for(const Constraint &c : SK.constraint) {
            if(c.JointLeader() == this &&
               pastLimits(&c, c.jointRatio * theta + c.jointOffset)) return false;
        }
    }

    // Only once it's known to be taken: a dimension driving its group's move
    // holds the value at S; to give it another at a pose, that pose is
    // edited, so that the value is recorded in it. Between the poses, pose
    // mode goes off instead, with every dimension where it is, and a pose
    // can then be taught. One that's held just holds its new value. Each
    // remembered for undo with the value, as one step, as it was before.
    bool remembered = false;
    if(IsPoseDriver()) {
        double valT = valA, ratioT = jointRatio, offsetT = jointOffset;
        valA = valA0;
        jointRatio = ratio0;
        jointOffset = offset0;
        hConstraint hc = h;
        hGroup hg = group;
        Group *g = SK.GetGroup(hg);
        int nearest = (int)floor(g->poseS + 0.5);
        bool remember = !SS.nudgeContinues;
        if(fabs(g->poseS - nearest) < 1e-6) {
            SS.EditPose(hg, nearest, remember);
            remembered = remember;
        }
        g = SK.GetGroup(hg);
        if(g->PoseEditing() < 0) {
            if(remember && !remembered) SS.UndoRemember();
            remembered = remember;
            g = SK.GetGroup(hg);
            g->poseMode = 0;
            g->poseEditing = 0;
            SS.StopPosePlay();
            Message(_("Pose mode is now off, so that this dimension can be changed, "
                      "since the group was between two poses. To change a pose "
                      "instead, choose edit beside it, in the poses in the Property "
                      "Browser."));
        }
        // From where it is now, as the pose has it.
        Constraint *c = SK.GetConstraint(hc);
        from = c->FollowedValue();
        valA0 = c->valA;
        ratio0 = c->jointRatio;
        offset0 = c->jointOffset;
        c->valA = valT;
        c->jointRatio = ratioT;
        c->jointOffset = offsetT;
    }

    // One that measures at a pose, or is held there, is met by what drives
    // the pose, unless the rest can follow it as it is; and one that drives
    // it, keeping what's locked or pinned there, as a drag does.
    if(JogsDrivers()) {
        double want = valA;
        valA = valA0;
        hConstraint hc = h;
        // A joint angle that drives turns through the values in between, a
        // step at a time, as below, so that what's kept is kept on the way,
        // and the rest turn on from where the step before left them. Shorter
        // steps than below: each is first taken with the rest as they were,
        // and then they're changed to keep what's kept, which from too far
        // may find the elbow bent the other way.
        const double MAX_STEP = 10;
        int steps = 1;
        if(isJoint && !ActsAsReference() &&
           (IsJointLeader() || fabs(remainder(want - valA0, 360.0)) >= 1e-9)) {
            steps = max(1, (int)ceil(fabs(want - valA0) / MAX_STEP));
        }
        // Said once, as the last step left it, not at each.
        std::vector<std::string> said, *saidWas = SS.jogSaid;
        if(steps > 1) SS.jogSaid = &said;
        bool jogged = false, done = true;
        for(int i = 1; i <= steps && done; i++) {
            double at = (i == steps) ? want : valA0 + (want - valA0) * i / steps;
            SolveSpaceUI::Jog jog = SS.JogDimension(hc, at, remembered);
            if(jog == SolveSpaceUI::Jog::REFUSED) {
                done = false;
            } else if(jog == SolveSpaceUI::Jog::DONE) {
                jogged = true;
            } else if(i < steps || jogged) {
                // The rest followed as they were; but on the way, or after a
                // step that changed them, put there here.
                if(!remembered && !SS.nudgeContinues) SS.UndoRemember();
                Constraint *c = SK.GetConstraint(hc);
                c->valA = at;
                SS.MarkGroupDirty(c->group);
                SS.GenerateAll();
                jogged = true;
            }
            remembered = remembered || jogged || !done;
        }
        SS.jogSaid = saidWas;
        if(!said.empty()) {
            if(saidWas) {
                saidWas->push_back(said.back());
            } else {
                Message("%s", said.back().c_str());
            }
        }
        if(jogged || !done) {
            if(done) HoldInEveryPose(hc);
            return done;
        }
        SK.GetConstraint(hc)->valA = want;
    }

    // Remembered for undo as it was before it was typed, which is put back
    // for that, and then as typed again.
    if(!SS.nudgeContinues && !remembered) {
        double valT = valA, ratioT = jointRatio, offsetT = jointOffset;
        valA = valA0;
        jointRatio = ratio0;
        jointOffset = offset0;
        SS.UndoRemember();
        valA = valT;
        jointRatio = ratioT;
        jointOffset = offsetT;
    }
    if(!isJoint) {
        HoldInEveryPose(h);
        SS.MarkGroupDirty(group);
        return true;
    }
    double to = FollowedValue();
    double valA1 = valA, ratio1 = jointRatio, offset1 = jointOffset;

    // Everything that decides the angle is changed together, in proportion,
    // whether it's the value itself or how it follows another joint.
    const double MAX_STEP = 30;
    hConstraint hc = h;
    hGroup hg = group;
    int steps = max(1, (int)ceil(fabs(to - from) / MAX_STEP));
    // But just a count of turns, the same angle, moves nothing, unless others
    // follow it; so it's changed at once, which a linkage that can't turn all
    // the way round couldn't be stepped through.
    if(!JointLeader() && !IsJointLeader() && fabs(remainder(to - from, 360.0)) < 1e-9) {
        steps = 1;
    }
    for(int i = 1; i <= steps; i++) {
        Constraint *c = SK.constraint.FindByIdNoOops(hc);
        if(!c) return true;
        double t = (double)i / steps;
        c->valA        = (i == steps) ? valA1   : valA0   + (valA1   - valA0)   * t;
        c->jointRatio  = (i == steps) ? ratio1  : ratio0  + (ratio1  - ratio0)  * t;
        c->jointOffset = (i == steps) ? offset1 : offset0 + (offset1 - offset0) * t;
        SS.MarkGroupDirty(hg);
        SS.GenerateAll();
    }
    HoldInEveryPose(hc);
    return true;
}

void GraphicsWindow::EditConstraint(hConstraint constraint) {
    constraintBeingEdited = constraint;
    ClearSuper();

    Constraint *c = SK.GetConstraint(constraintBeingEdited);
    if(!c->HasLabel()) {
        // Not meaningful to edit a constraint without a dimension
        return;
    }
    if(!c->CanBeTyped()) {
        // Not meaningful to edit a reference dimension, or one that only
        // measures during the move between poses that its group is in,
        // unless at a pose, where what drives it is changed for it
        return;
    }

    Vector p3 = c->GetLabelPos(GetCamera());
    Point2d p2 = ProjectPoint(p3);

    std::string editValue;
    std::string editPlaceholder;
    switch(c->type) {
        case Constraint::Type::COMMENT:
            editValue = c->comment;
            editPlaceholder = "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaa";
            break;

        default: {
            editValue = c->EditValueString();
            editPlaceholder = "10.000000";
            break;
        }
    }

    double width, height;
    window->GetContentSize(&width, &height);
    hStyle hs = c->disp.style;
    if(hs.v == 0) hs.v = Style::CONSTRAINT;
    double capHeight = Style::TextHeight(hs);
    double fontHeight = VectorFont::Builtin()->GetHeight(capHeight);
    double editMinWidth = VectorFont::Builtin()->GetWidth(capHeight, editPlaceholder);
    window->ShowEditor(p2.x + width / 2, height / 2 - p2.y,
                        fontHeight, editMinWidth,
                        /*isMonospace=*/false, editValue);
}

void GraphicsWindow::MouseLeftDoubleClick(double mx, double my) {
    if(window->IsEditorVisible()) return;
    SS.TW.HideEditControl();

    if(hover.constraint.v) {
        EditConstraint(hover.constraint);
    }
}

void GraphicsWindow::EditControlDone(const std::string &s) {
    window->HideEditor();
    window->Invalidate();

    Constraint *c = SK.GetConstraint(constraintBeingEdited);

    if(c->type == Constraint::Type::COMMENT) {
        SS.UndoRemember();
        c->comment = s;
        return;
    }

    hConstraint hc = c->h;
    if(c->ApplyEditedValue(s)) SS.PushProdsAfterEdit(hc);
}

void GraphicsWindow::MouseScroll(double zoomMultiplyer) {
    // To support smooth scrolling where scroll wheel events come in increments
    // smaller (or larger) than 1 we do:
    //     scale *= exp(ln(1.2) * zoomMultiplyer);
    // to ensure that the same total scroll delta always results in the same
    // total zoom irrespective of in how many increments the zoom was applied.
    // For example if we scroll a total delta of a+b in two events vs. one then
    //     scale * e^a * e^b == scale * e^(a+b)
    // while
    //     scale * a * b != scale * (a+b)
    // So this constant is ln(1.2) = 0.1823216 to make the default zoom 1.2x
    ZoomToMouse(zoomMultiplyer);
}

static const char *PushBrushSays() {
    return _("press and drag into the moves to push them; scroll to size the brush, "
             "Ctrl to zoom; Shift as it's let go leaves a post; Esc to stop");
}

void GraphicsWindow::StartPushBrush() {
    Group *g = SK.group.FindByIdNoOops(activeGroup);
    if(!g || !g->PosesMove()) {
        Error(_("The push brush pushes the moves between poses: in pose mode, with two "
                "poses or more, and none being edited."));
        return;
    }
    ClearSuper();
    // To begin with, about so big on the screen.
    if(!(pushBrush.radius > 0)) pushBrush.radius = 30 / scale;
    pending.operation = Pending::COMMAND;
    pending.command = Command::PUSH_BRUSH;
    pending.description = PushBrushSays();
    SS.ScheduleShowTW();
    Invalidate();
}

Vector GraphicsWindow::PushBrushAt(Point2d mouse) {
    Vector at = UnProjectPoint(mouse);
    if(LockedInWorkplane()) at = at.ProjectInto(ActiveWorkplane());
    return at;
}

bool GraphicsWindow::BeginBrushPush(Vector at) {
    Group *g = SK.group.FindByIdNoOops(activeGroup);
    if(!g || !g->PosesMove()) return false;
    if(!(pushBrush.radius > 0)) pushBrush.radius = 30 / scale;
    // Undone, all of it, as one, back to before it was pressed.
    SS.UndoRemember();
    // Dragged from now on, so that the bodies of the moves aren't found
    // again for it, as the sketch is made again with it.
    pending.points.Clear();
    pending.operation = Pending::DRAGGING_POINTS;
    pending.description = PushBrushSays();
    hRequest hr = AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
    Request *r = SK.GetRequest(hr);
    r->obstacle = Request::OBSTACLE;
    r->obstacleClearance = 0;
    // Made again as an obstacle, with what it keeps; then put there.
    SS.GenerateAll(SolveSpaceUI::Generate::REGEN);
    SK.GetEntity(hr.entity(1))->PointForceTo(at);
    SK.GetEntity(hr.entity(32))->NormalForceTo(Quaternion::From(projRight, projUp));
    SK.GetEntity(hr.entity(64))->DistanceForceTo(pushBrush.radius);
    pushBrush.circle = hr;
    pushBrush.leave = false;
    // Dragged by its centre, as a point is, which a drag of a prod pushes the
    // poses for.
    hEntity centre = hr.entity(1);
    pending.points.Add(&centre);
    SS.MarkGroupDirty(activeGroup);
    SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
    SS.StartProdDrag({ centre });
    if(!SS.prodDrag.active) {
        // Nothing it could push, as when nothing moves: gone again, with
        // nothing to undo, and waiting to push again.
        pushBrush.circle = {};
        SK.request.RemoveById(hr);
        SS.UndoUnremember();
        pending.points.Clear();
        pending.operation = Pending::COMMAND;
        pending.command = Command::PUSH_BRUSH;
        pending.description = PushBrushSays();
        SS.MarkGroupDirty(activeGroup);
        SS.GenerateAll(SolveSpaceUI::Generate::DIRTY);
        return false;
    }
    return true;
}

void GraphicsWindow::EndBrushPush() {
    hRequest hr = pushBrush.circle;
    bool leave = pushBrush.leave;
    pushBrush.circle = {};
    pushBrush.leave = false;
    if(!hr.v || !SK.request.FindByIdNoOops(hr)) return;
    // Its size as it's left, which a step of the drag that couldn't push may
    // have put back, from what it was sized to since.
    Entity *e = SK.entity.FindByIdNoOops(hr.entity(0));
    if(e) pushBrush.radius = e->CircleGetRadiusNum();
    if(leave) {
        // Left where it is, as a post: fixed there, of its size.
        hEntity centre = hr.entity(1), circle = hr.entity(0);
        Constraint::Constrain(Constraint::Type::WHERE_DRAGGED, centre, Entity::NO_ENTITY,
                              Entity::NO_ENTITY);
        hConstraint d = Constraint::Constrain(Constraint::Type::DIAMETER, Entity::NO_ENTITY,
                                              Entity::NO_ENTITY, circle);
        if(Constraint *c = SK.constraint.FindByIdNoOops(d)) c->valA = 2 * pushBrush.radius;
    } else {
        SK.request.RemoveById(hr);
    }
    SS.MarkGroupDirty(activeGroup);
    // And waiting to push again.
    pending.operation = Pending::COMMAND;
    pending.command = Command::PUSH_BRUSH;
    pending.description = PushBrushSays();
}

void GraphicsWindow::SizePushBrush(double steps) {
    // Pushing, from the size the obstacle is, which a step of the drag that
    // couldn't push may have put back; and then it that size.
    bool pushing = pushBrush.circle.v && SK.request.FindByIdNoOops(pushBrush.circle);
    if(pushing) pushBrush.radius = SK.GetEntity(pushBrush.circle.entity(0))->CircleGetRadiusNum();
    pushBrush.radius *= pow(1.2, steps);
    pushBrush.radius = max(pushBrush.radius, 2 / scale);
    if(pushing) {
        SK.GetEntity(pushBrush.circle.entity(64))->DistanceForceTo(pushBrush.radius);
        SS.MarkGroupDirty(activeGroup);
    }
    Invalidate();
}

void GraphicsWindow::MouseLeave() {
    // Un-hover everything when the mouse leaves our window, unless there's
    // currently a context menu shown.
    if(!context.active) {
        hover.Clear();
        toolbarHovered = Command::NONE;
        SetGroupPathHover(-1, -1, Point2d::From(0, 0));
        Invalidate();
    }
    SS.extraLine.draw = false;
}

void GraphicsWindow::SixDofEvent(Platform::SixDofEvent event) {
    if(event.type == Platform::SixDofEvent::Type::RELEASE) {
        ZoomToFit(/*includingInvisibles=*/false, /*useSelection=*/true);
        Invalidate();
        return;
    }

    if(!havePainted) return;
    Vector out = projRight.Cross(projUp);

    // rotation vector is axis of rotation, and its magnitude is angle
    Vector aa = {event.rotationX, event.rotationY, event.rotationZ};
    // but it's given with respect to screen projection frame
    aa = aa.ScaleOutOfCsys(projRight, projUp, out);
    double aam = aa.Magnitude();
    if(aam > 0.0) aa = aa.WithMagnitude(1);

    // This can either transform our view, or transform a linked part.
    GroupSelection();
    Entity *e = NULL;
    Group *g = NULL;
    if(gs.points == 1   && gs.n == 1) e = SK.GetEntity(gs.point [0]);
    if(gs.entities == 1 && gs.n == 1) e = SK.GetEntity(gs.entity[0]);
    if(e) g = SK.GetGroup(e->group);
    if(g && g->type == Group::Type::LINKED && !event.shiftDown) {
        // Apply the transformation to a linked part. Gain down the Z
        // axis, since it's hard to see what you're doing on that one since
        // it's normal to the screen.
        Vector t = projRight.ScaledBy(event.translationX/scale).Plus(
                   projUp   .ScaledBy(event.translationY/scale).Plus(
                   out      .ScaledBy(0.1*event.translationZ/scale)));
        Quaternion q = Quaternion::From(aa, aam);

        // If we go five seconds without SpaceNavigator input, or if we've
        // switched groups, then consider that a new action and save an undo
        // point.
        int64_t now = GetMilliseconds();
        if(now - last6DofTime > 5000 ||
           last6DofGroup != g->h)
        {
            SS.UndoRemember();
        }

        g->TransformImportedBy(t, q);

        last6DofTime = now;
        last6DofGroup = g->h;
        SS.MarkGroupDirty(g->h);
    } else {
        // Apply the transformation to the view of the everything. The
        // x and y components are translation; but z component is scale,
        // not translation, or else it would do nothing in a parallel
        // projection
        offset = offset.Plus(projRight.ScaledBy(event.translationX/scale));
        offset = offset.Plus(projUp.ScaledBy(event.translationY/scale));
        scale *= exp(0.001*event.translationZ);

        if(aam > 0.0) {
            projRight = projRight.RotatedAbout(aa, -aam);
            projUp    = projUp.   RotatedAbout(aa, -aam);
            NormalizeProjectionVectors();
        }
    }

    havePainted = false;
    Invalidate();
}

} // namespace SolveSpace
