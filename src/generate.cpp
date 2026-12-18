//-----------------------------------------------------------------------------
// Generate our model based on its parametric description, by solving each
// sketch, generating surfaces from the resulting entities, performing any
// requested surface operations (e.g. Booleans) with our model so far, and
// then repeating this process for each subsequent group.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

void SolveSpaceUI::MarkGroupDirtyByEntity(hEntity he) {
    Entity *e = SK.GetEntity(he);
    MarkGroupDirty(e->group);
}

void SolveSpaceUI::MarkGroupDirty(hGroup hg, bool onlyThis) {
    bool go = false;
    for(auto const &gh : SK.groupOrder) {
        Group *g = SK.GetGroup(gh);
        if(g->h == hg) {
            go = true;
        }
        if(go) {
            g->clean = false;
            if(onlyThis) break;
        }
    }
    unsaved = true;
    // Anything but moving between the poses may change the paths previewed.
    if(!poseWalk.hold) poseWalk.dirty = true;
    ScheduleGenerateAll();
}

bool SolveSpaceUI::PruneOrphans() {
    const int requests = SK.request.n;
    SK.request.ClearTags();
    for(Request &r : SK.request) {
        if(!GroupExists(r.group))
            r.tag = 1;
    }
    SK.request.RemoveTagged();
    deleted.requests += requests - SK.request.n;

    const int constraints = SK.constraint.n;
    // What obstacles keep by themselves, which go with them, untold.
    int kept = 0;
    SK.constraint.ClearTags();
    for(Constraint &c : SK.constraint) {
        if(!GroupExists(c.group)) {
            c.tag = 1;
            if(c.IsObstacleRule()) kept++;
        }
    }
    SK.constraint.RemoveTagged();
    deleted.constraints += constraints - SK.constraint.n - kept;
    deleted.nonTrivialConstraints += constraints - SK.constraint.n - kept;

    return (requests > SK.request.n) || (constraints > SK.constraint.n);
}

bool SolveSpaceUI::GroupsInOrder(hGroup before, hGroup after) {
    if(before.v == 0) return true;
    if(after.v  == 0) return true;
    if(!GroupExists(before)) return false;
    if(!GroupExists(after)) return false;
    int beforep = SK.GetGroup(before)->order;
    int afterp = SK.GetGroup(after)->order;
    if(beforep >= afterp) return false;
    return true;
}

bool SolveSpaceUI::GroupExists(hGroup hg) {
    // A nonexistent group is not acceptable
    return SK.group.FindByIdNoOops(hg) ? true : false;
}
bool SolveSpaceUI::EntityExists(hEntity he) {
    // A nonexstient entity is acceptable, though, usually just means it
    // doesn't apply.
    if(he == Entity::NO_ENTITY) return true;
    return SK.entity.FindByIdNoOops(he) ? true : false;
}

bool SolveSpaceUI::PruneGroups(hGroup hg) {
    Group *g = SK.GetGroup(hg);
    if(GroupsInOrder(g->opA, hg) &&
       EntityExists(g->predef.origin) &&
       EntityExists(g->predef.entityB) &&
       EntityExists(g->predef.entityC))
    {
        return false;
    }
    (deleted.groups)++;
    SK.group.RemoveById(g->h);
    return true;
}

bool SolveSpaceUI::PruneRequestsAndConstraints(hGroup hg) {
    auto entityRequestExists = [](hEntity he, bool checkEntity = false) {
        if(he == Entity::NO_ENTITY) {
            return true;
        }

        if(he.isFromRequest()) {
            if(SK.request.FindByIdNoOops(he.request()) != nullptr) {
                return true;
            }
        } else if(!checkEntity || SK.entity.FindByIdNoOops(he) != nullptr) {
            return true;
        }

        return false;
    };

    const int requests = SK.request.n;
    SK.request.ClearTags();
    for(Request &r : SK.request) {
        if(r.group != hg) {
            continue;
        }

        if(entityRequestExists(r.workplane)) {
            continue;
        }

        r.tag = 1;
    }
    SK.request.RemoveTagged();
    deleted.requests += requests - SK.request.n;

    const int constraints = SK.constraint.n;
    // What obstacles keep by themselves, which go with them, untold.
    int kept = 0;
    SK.constraint.ClearTags();
    for(Constraint &c : SK.constraint) {
        if(c.group != hg)
            continue;

        if(entityRequestExists(c.workplane, true) &&
           entityRequestExists(c.ptA, true) &&
           entityRequestExists(c.ptB, true) &&
           entityRequestExists(c.entityA, true) &&
           entityRequestExists(c.entityB, true) &&
           entityRequestExists(c.entityC, true) &&
           entityRequestExists(c.entityD, true)) {
            continue;
        }

        if(c.IsObstacleRule()) {
            kept++;
        } else if(c.type != Constraint::Type::POINTS_COINCIDENT &&
                  c.type != Constraint::Type::HORIZONTAL &&
                  c.type != Constraint::Type::VERTICAL) {
            (deleted.nonTrivialConstraints)++;
        }

        c.tag = 1;
    }
    SK.constraint.RemoveTagged();
    deleted.constraints += constraints - SK.constraint.n - kept;

    return (requests > SK.request.n) || (constraints > SK.constraint.n);
}

void SolveSpaceUI::GenerateAll(Generate type, bool andFindFree, bool genForBBox) {
    // Whatever a freedom shaken has moved put back first, so it isn't solved
    // from there.
    SettleFreedomShake();
    int first = 0, last = 0, i;

    uint64_t startMillis = GetMilliseconds(),
             endMillis;

    // What the obstacles keep by themselves, as they are now, first, which
    // the groups that keep them are then solved with.
    SyncObstacleRules();

    SK.groupOrder.Clear();
    for(auto &g : SK.group) { SK.groupOrder.Add(&g.h); }
    std::sort(SK.groupOrder.begin(), SK.groupOrder.end(),
        [](const hGroup &ha, const hGroup &hb) {
            return SK.GetGroup(ha)->order < SK.GetGroup(hb)->order;
        });
    // Which of the groups after the active one aren't built on it, to be
    // solved too; once, as both passes below solve the same.
    if(!genForBBox) FindLaterGroups();

    switch(type) {
        case Generate::DIRTY: {
            first = INT_MAX;
            last  = 0;

            // Start from the first dirty group, and solve until the active group,
            // since all groups after the active group are hidden.
            // Not using range-for because we're tracking the indices.
            for(i = 0; i < SK.groupOrder.n; i++) {
                Group *g = SK.GetGroup(SK.groupOrder[i]);
                if((!g->clean) || !g->IsSolvedOkay()) {
                    first = min(first, i);
                }
                if(g->h == SS.GW.activeGroup) {
                    last = i;
                }
            }
            if(first == INT_MAX || last == 0) {
                // All clean; so just regenerate the entities, and don't solve anything.
                first = -1;
                last  = -1;
            } else {
                SS.nakedEdges.Clear();
            }
            break;
        }

        case Generate::ALL:
            first = 0;
            last  = INT_MAX;
            break;

        case Generate::REGEN:
            first = -1;
            last  = -1;
            break;

        case Generate::UNTIL_ACTIVE: {
            for(i = 0; i < SK.groupOrder.n; i++) {
                if(SK.groupOrder[i] == SS.GW.activeGroup)
                    break;
            }

            first = 0;
            last  = i;
            break;
        }
    }

    // If we're generating entities for display, first we need to find
    // the bounding box to turn relative chord tolerance to absolute. Of the
    // linked groups whose entities are kept, the box round them was found
    // once, and is the same as long as they are.
    if(!SS.exportMode && !genForBBox) {
        GenerateAll(type, andFindFree, /*genForBBox=*/true);
        bool found;
        BBox box = SK.CalculateEntityBBox(/*includeInvisibles=*/true, nullptr, &found,
                                          SK.KeptEntityHandles());
        for(hGroup hg : SK.groupOrder) {
            Group *g = SK.GetGroup(hg);
            if(!g->entitiesKept) continue;
            if(!g->boxKnown) {
                g->box = SK.CalculateEntityBBox(/*includeInvisibles=*/true,
                    [&](const Entity &e) { return e.group != hg; }, &g->boxFound);
                g->boxKnown = true;
            }
            if(!g->boxFound) continue;
            if(found) {
                box.Include(g->box.minp);
                box.Include(g->box.maxp);
            } else {
                box = g->box;
                found = true;
            }
        }
        Vector size = box.maxp.Minus(box.minp);
        double maxSize = std::max({ size.x, size.y, size.z });
        chordTolCalculated = maxSize * chordTol / 100.0;
    }

    // Remove any requests or constraints that refer to a nonexistent
    // group; can check those immediately, since we know what the list
    // of groups should be.
    PruneOrphans();
    // And what the motion sets and the drive sets kept of dimensions that are
    // gone.
    PruneMotionSets();
    PruneDriveSets();

    // The entities of a linked group, before anything to be solved, and
    // made from what they were, are kept as they are, with the curves they're
    // drawn with; a large drawing, say, linked in to move something over,
    // isn't made again at each frame of the move. Just those made from its
    // file, though: what's drawn in it is made again from its requests, as
    // everywhere else.
    SK.keptGroups.clear();
    for(i = 0; i < SK.groupOrder.n; i++) {
        Group *g = SK.GetGroup(SK.groupOrder[i]);
        g->entitiesKept = g->type == Group::Type::LINKED && g->madeFrom != 0 &&
                          (first < 0 || i < first) && g->LinkedStamp() == g->madeFrom;
        if(!g->entitiesKept) g->boxKnown = false;
        if(g->entitiesKept) SK.keptGroups.push_back(g->h);
    }

    // Don't lose our numerical guesses when we regenerate.
    ParamList prev = {};
    SK.param.MoveSelfInto(&prev);
    SK.param.ReserveMore(prev.n);
    if(!SK.keptGroups.empty()) {
        // Found by handle, as their groups', not each looked at.
        SK.entity.RemoveAllBut(SK.KeptEntityHandles());
    } else {
        int oldEntityCount = SK.entity.n;
        SK.entity.Clear();
        SK.entity.ReserveMore(oldEntityCount);
    }

    // Not using range-for because we're using the index inside the loop.
    for(i = 0; i < SK.groupOrder.n; i++) {
        hGroup hg = SK.groupOrder[i];

        // The group may depend on entities or other groups, to define its
        // workplane geometry or for its operands. Those must already exist
        // in a previous group, so check them before generating.
        if(PruneGroups(hg))
            goto pruned;

        int groupRequestIndex = 0;
        for(auto &req : SK.request) {
            Request *r = &req;
            if(r->group != hg) continue;
            r->groupRequestIndex = groupRequestIndex++;

            r->Generate(&(SK.entity), &(SK.param));
        }
        for(auto &con : SK.constraint) {
            Constraint *c = &con;
            if(c->group != hg) continue;

            c->Generate(&(SK.param));
        }
        Group *gen = SK.GetGroup(hg);
        gen->Generate(gen->entitiesKept ? NULL : &(SK.entity), &(SK.param));

        // The requests and constraints depend on stuff in this or the
        // previous group, so check them after generating.
        if(PruneRequestsAndConstraints(hg))
            goto pruned;

        // Use the previous values for params that we've seen before, as
        // initial guesses for the solver.
        for(auto &p : SK.param) {
            Param *newp = &p;
            if(newp->known) continue;

            Param *prevp = prev.FindByIdNoOops(newp->h);
            if(prevp) {
                newp->val = prevp->val;
                newp->free = prevp->free;
            }
        }
        // And for those of a constraint's own that are new, from where
        // everything else is, now that it's where it was.
        for(auto &con : SK.constraint) {
            if(con.group != hg || con.ParamCount() == 0) continue;
            if(!prev.FindByIdNoOops(con.ParamAt(0))) con.SeedParams();
        }

        if(hg == Group::HGROUP_REFERENCES) {
            ForceReferences();
            Group *g = SK.GetGroup(hg);
            g->solved.how = SolveResult::OKAY;
            g->clean = true;
        } else {
            // this i is an index in groupOrder
            uint64_t from = 0;
            if(i >= first && i <= last) {
                // The group falls inside the range, so really solve it,
                // and then regenerate the mesh based on the solved stuff.
                Group *g = SK.GetGroup(hg);
                if(genForBBox) {
                    SolveGroupAndReport(hg, andFindFree);
                    g->GenerateLoops();
                    g->laterSolvedFrom = 0;
                } else {
                    g->GenerateShellAndMesh();
                    g->clean = true;
                }
            } else if(genForBBox && LaterGroupShown(hg) &&
                      (from = GroupInputsKey(hg)) != SK.GetGroup(hg)->laterSolvedFrom) {
                // After the active group, but not built on it, so shown: solved
                // when what it's solved from has changed, but left as it was
                // for when it's activated, and its solid not made, as only the
                // active group's is drawn.
                SolveGroup(hg, /*andFindFree=*/false);
                Group *g = SK.GetGroup(hg);
                g->GenerateLoops();
                g->laterSolvedFrom = from;
            } else {
                // The group falls outside the range, so just assume that
                // it's good wherever we left it. The mesh is unchanged,
                // and the parameters must be marked as known.
                for(auto &p : SK.param) {
                    Param *newp = &p;
                    // Those of the groups before, already, without looking.
                    if(newp->known) continue;

                    Param *prevp = prev.FindByIdNoOops(newp->h);
                    if(prevp) newp->known = true;
                }
            }
        }
    }

    // And what each linked group's entities are made from now, to keep them.
    for(Group &g : SK.group) {
        if(g.type == Group::Type::LINKED) g.madeFrom = g.LinkedStamp();
    }

    // And update any reference dimensions with their new values
    for(auto &con : SK.constraint) {
        Constraint *c = &con;
        // A dimension whose joint angle has been deleted keeps the value that
        // it had, and doesn't follow whatever might reuse the handle.
        if(c->jointLeader.v != 0 && !SK.constraint.FindByIdNoOops(c->jointLeader)) {
            c->jointLeader = {};
        }
        if(c->heldByRigid) {
            // What a rigid body holds anyway: a dimension shows what it is,
            // and the rest, as two points coincident, have nothing to show.
            if(c->HasLabel()) c->ModifyToSatisfy();
        } else if(c->ActsAsReference()) {
            // Including those that only measure during the move between poses
            // that their group is in.
            c->ModifyToSatisfy();
        } else if(c->limitHeld) {
            // And one held at a limit, at it.
            c->valA = c->LimitHeldValue();
        } else if(c->JointLeader()) {
            // And any that follow a joint angle, with the value they follow.
            c->valA = c->FollowedValue();
        } else if(c->BlendDriven(&c->valA)) {
            // And the joints where two moves are blended, with theirs there.
        } else if(c->IsPoseDriver()) {
            // And any driving a move between poses, with their value at S.
            c->valA = c->ValueAtPose(c->PoseSValue());
        } else if(c->IsReferenceHeldAtPose()) {
            // And a reference held through one, at what it's held at.
            c->valA = c->HeldPoseValue();
        }
    }
    // And the S of each group in pose mode, which a drag may have moved.
    for(Group &g : SK.group) {
        if(!g.PoseModeActive()) continue;
        if(Param *p = SK.param.FindByIdNoOops(g.PoseSParam())) g.poseS = p->val;
    }
    // And the pose being edited, with whatever has been done to it, once it
    // can be solved; which changes the moves, and so the paths.
    for(Group &g : SK.group) {
        if(g.PoseEditing() < 0 || !g.IsSolvedOkay()) continue;
        if(RecordPose(g.h, g.PoseEditing())) {
            poseWalk.dirty = true;
            poseWalk.posesChanged = true;
        }
    }
    // And the drag that shapes it, along the way, from the pose before: once,
    // after both passes, the second of which finds it where the first did.
    if(Group *g = SK.group.FindByIdNoOops(GW.activeGroup)) {
        if(!genForBBox && g->IsSolvedOkay()) RecordPoseTrail(g->h);
    }

    // Make sure the point that we're tracing exists.
    if(traced.point.v && !SK.entity.FindByIdNoOops(traced.point)) {
        traced.point = Entity::NO_ENTITY;
    }
    // And if we're tracing a point, add its new value to the path
    if(traced.point.v) {
        Entity *pt = SK.GetEntity(traced.point);
        traced.path.AddPoint(pt->PointGetNum());
    }

    prev.Clear();
    GW.Invalidate();

    // Remove nonexistent selection items, for same reason we waited till
    // the end to put up a dialog box.
    GW.ClearNonexistentSelectionItems();

    if(deleted.requests > 0 || deleted.constraints > 0 || deleted.groups > 0) {
        // All sorts of interesting things could have happened; for example,
        // the active group or active workplane could have been deleted. So
        // clear all that out.
        if(deleted.groups > 0) {
            SS.TW.ClearSuper();
        }
        ScheduleShowTW();
        GW.ClearSuper();

        auto deletedStat = deleted;
        deleted = {};

        // People get annoyed if I complain whenever they delete any request,
        // and I otherwise will, since those always come with pt-coincident
        // constraints.
        if(deletedStat.requests > 0 || deletedStat.nonTrivialConstraints > 0 ||
           deletedStat.groups > 0)
        {
            // Don't display any errors until we've regenerated fully. The
            // sketch is not necessarily in a consistent state until we've
            // pruned any orphaned etc. objects, and the message loop for the
            // messagebox could allow us to repaint and crash. But now we must
            // be fine.
            Message("Additional sketch elements were deleted, because they "
                    "depend on the element that was just deleted explicitly. "
                    "These include: \n"
                    "     %d request%s\n"
                    "     %d constraint%s\n"
                    "     %d group%s"
                    "%s",
                       deletedStat.requests, deletedStat.requests == 1 ? "" : "s",
                       deletedStat.constraints, deletedStat.constraints == 1 ? "" : "s",
                       deletedStat.groups, deletedStat.groups == 1 ? "" : "s",
                       undo.cnt > 0 ? "\n\nChoose Edit -> Undo to undelete all elements." : "");
        }
    }

    // Any dimension added to the active group since its poses were taught is
    // measured in each of them, and then it's all solved again, with it.
    if(!genForBBox && LearnNewPoseDimensions()) {
        GenerateAll(type, andFindFree, genForBBox);
        return;
    }
    // With everything solved, walk the active group along the moves between
    // its poses, if they may have changed; forgetting first what was found
    // last time, if any of what it was found for has since been deleted.
    if(!genForBBox) {
        SayHowSolved();
        // Each overlap rule as it is now, broken or not, to be shown.
        UpdateOverlapRules();
        ForgetStalePoseTiming();
        UpdatePoseWalkAfterDrawing();
        // And the uncertainty of what's tracked, once nothing's moving.
        ScheduleUncertainty();
        // And the groups' paths, drawn as ghosts, which this may have changed.
        ScheduleGroupPaths();
        stream.Changed();
    }

    Platform::FreeAllTemporary();
    allConsistent = true;
    SS.GW.entitiesDirty = true;
    SS.centerOfMass.dirty = true;

    endMillis = GetMilliseconds();

    if(endMillis - startMillis > 30) {
        const char *typeStr = "";
        switch(type) {
            case Generate::DIRTY:           typeStr = "DIRTY";        break;
            case Generate::ALL:             typeStr = "ALL";          break;
            case Generate::REGEN:           typeStr = "REGEN";        break;
            case Generate::UNTIL_ACTIVE:    typeStr = "UNTIL_ACTIVE"; break;
        }
        if(endMillis)
        dbp("Generate::%s%s took %lld ms",
            typeStr,
            (genForBBox ? " (for bounding box)" : ""),
            GetMilliseconds() - startMillis);
    }

    return;

pruned:
    // Restore the numerical guesses
    SK.param.Clear();
    prev.MoveSelfInto(&(SK.param));
    // Try again
    GenerateAll(type, andFindFree, genForBBox);
}

void SolveSpaceUI::ForceReferences() {
    // Force the values of the parameters that define the three reference
    // coordinate systems.
    static const struct {
        hRequest    hr;
        Quaternion  q;
    } Quat[] = {
        { Request::HREQUEST_REFERENCE_XY, { 1,    0,    0,    0,   } },
        { Request::HREQUEST_REFERENCE_YZ, { 0.5,  0.5,  0.5,  0.5, } },
        { Request::HREQUEST_REFERENCE_ZX, { 0.5, -0.5, -0.5, -0.5, } },
    };
    for(int i = 0; i < 3; i++) {
        hRequest hr = Quat[i].hr;
        Entity *wrkpl = SK.GetEntity(hr.entity(0));
        // The origin for our coordinate system, always zero
        Entity *origin = SK.GetEntity(wrkpl->point[0]);
        origin->PointForceTo({0, 0, 0});
        origin->construction = true;
        SK.GetParam(origin->param[0])->known = true;
        SK.GetParam(origin->param[1])->known = true;
        SK.GetParam(origin->param[2])->known = true;
        // The quaternion that defines the rotation, from the table.
        Entity *normal = SK.GetEntity(wrkpl->normal);
        normal->NormalForceTo(Quat[i].q);
        SK.GetParam(normal->param[0])->known = true;
        SK.GetParam(normal->param[1])->known = true;
        SK.GetParam(normal->param[2])->known = true;
        SK.GetParam(normal->param[3])->known = true;
    }
}

void SolveSpaceUI::UpdateCenterOfMass() {
    SMesh *m = &(SK.GetGroup(SS.GW.activeGroup)->displayMesh);
    SS.centerOfMass.position = m->GetCenterOfMass();
    SS.centerOfMass.dirty = false;
}

void SolveSpaceUI::MarkDraggedParams() {
    sys.dragged.clear();
    // Walking the moves during a drag, as they are, nothing's dragged.
    if(poseWalk.walking) return;

    for(int i = -1; i < SS.GW.pending.points.n; i++) {
        hEntity hp;
        if(i == -1) {
            hp = SS.GW.pending.point;
        } else {
            hp = SS.GW.pending.points[i];
        }
        if(!hp.v) continue;

        // The pending point could be one in a group that has not yet
        // been processed, in which case the lookup will fail; but
        // that's not an error.
        Entity *pt = SK.entity.FindByIdNoOops(hp);
        if(pt) {
            switch(pt->type) {
                case Entity::Type::POINT_N_TRANS:
                case Entity::Type::POINT_IN_3D:
                case Entity::Type::POINT_N_ROT_AXIS_TRANS:
                    sys.dragged.insert(pt->param[0]);
                    sys.dragged.insert(pt->param[1]);
                    sys.dragged.insert(pt->param[2]);
                    break;

                case Entity::Type::POINT_IN_2D:
                    sys.dragged.insert(pt->param[0]);
                    sys.dragged.insert(pt->param[1]);
                    break;

                default: // Only the entities above can be dragged.
                    break;
            }
        }
    }
    if(SS.GW.pending.circle.v) {
        Entity *circ = SK.entity.FindByIdNoOops(SS.GW.pending.circle);
        if(circ) {
            Entity *dist = SK.GetEntity(circ->distance);
            switch(dist->type) {
                case Entity::Type::DISTANCE:
                    sys.dragged.insert(dist->param[0]);
                    break;

                default: // Only the entities above can be dragged.
                    break;
            }
        }
    }
    if(SS.GW.pending.normal.v) {
        Entity *norm = SK.entity.FindByIdNoOops(SS.GW.pending.normal);
        if(norm) {
            switch(norm->type) {
                case Entity::Type::NORMAL_IN_3D:
                    sys.dragged.insert(norm->param[0]);
                    sys.dragged.insert(norm->param[1]);
                    sys.dragged.insert(norm->param[2]);
                    sys.dragged.insert(norm->param[3]);
                    break;

                default: // Only the entities above can be dragged.
                    break;
            }
        }
    }
}

void SolveSpaceUI::SolveGroupAndReport(hGroup hg, bool andFindFree) {
    // Shaping a pose of the active group, with freedom left, what's still free
    // is shown, once the drag is done, as what a drag can move, and what will
    // be dimensioned as the pose is taught.
    Group *shaping = SK.GetGroup(hg);
    if(!andFindFree && hg == GW.activeGroup && shaping->PoseShaping() &&
       shaping->solved.dof > 0 && GW.pending.operation == GraphicsWindow::Pending::NONE) {
        int points = 0;
        SK.ForEachEntityOf(hg, [&](const Entity &e) { points += e.IsPoint(); });
        andFindFree = points <= 60;
    }
    SolveGroup(hg, andFindFree);

    Group *g = SK.GetGroup(hg);
    bool isOkay = g->solved.how == SolveResult::OKAY ||
                  (g->allowRedundant && g->solved.how == SolveResult::REDUNDANT_OKAY);
    if(!isOkay || (isOkay && !g->IsSolvedOkay())) {
        TextWindow::ReportHowGroupSolved(g->h);
    }
}

void SolveSpaceUI::WriteEqSystemForGroup(hGroup hg) {
    // Clear out the system to be solved.
    sys.canSolveAgain = false;
    sys.entity.Clear();
    sys.param.Clear();
    sys.eq.Clear();
    // And generate all the params for requests in this group
    for(auto &req : SK.request) {
        Request *r = &req;
        if(r->group != hg) continue;

        r->Generate(&(sys.entity), &(sys.param));
    }
    for(auto &con : SK.constraint) {
        Constraint *c = &con;
        if(c->group != hg) continue;

        c->Generate(&(sys.param));
    }
    // And for the group itself
    Group *g = SK.GetGroup(hg);
    g->Generate(&(sys.entity), &(sys.param));
    // Set the initial guesses for all the params; but one that's new, as of
    // a joint angle that a drive set's check has driving, which only measured,
    // from where it's made.
    for(auto &param : sys.param) {
        Param *p = &param;
        p->known = false;
        if(Param *was = SK.param.FindByIdNoOops(p->h)) p->val = was->val;
    }

    MarkDraggedParams();
}

// Solved, holding what only measures within its limits: solved freely first;
// then anything that went past one is held at it, as against a stop, and it's
// solved again, so that a drag that would take it past slides along the limit
// instead, and stops there. What's let go of is free again in the next solve,
// from where it was held, so it isn't held a moment longer than it's pushed.
// Not while S moves the group along its moves, nor while they're walked: what
// goes past a limit there is only shown to.
void SolveSpaceUI::SolveGroupOnce(hGroup hg, bool andFindFree) {
    // And then held to its overlap rules, as against stops, likewise.
    for(Constraint &c : SK.constraint) {
        if(c.group == hg) c.overlapContacts.clear();
    }
    SolveGroupLimited(hg, andFindFree);
    if(poseWalk.walking || SK.GetGroup(hg)->PosesMove()) return;
    EnforceOverlapRules(hg, andFindFree);
}

void SolveSpaceUI::SolveGroupLimited(hGroup hg, bool andFindFree) {
    for(Constraint &c : SK.constraint) {
        if(c.group == hg) c.limitHeld = 0;
    }
    SolveGroupFreely(hg, andFindFree);
    if(poseWalk.walking || SK.GetGroup(hg)->PosesMove()) return;

    for(int round = 0; round < 3; round++) {
        if(!SK.GetGroup(hg)->IsSolvedOkay()) return;
        bool any = false;
        for(Constraint &c : SK.constraint) {
            if(c.group != hg || c.limitHeld || !c.CanBeHeldAtLimit()) continue;
            if(!c.ActsAsReference()) continue;
            double measured = c.MeasuredValue();
            if(c.LimitsAllow(measured)) continue;
            bool below = (c.limits & Constraint::LIMIT_MIN) &&
                         c.AsLimited(measured) < c.limitMin;
            c.limitHeld = below ? Constraint::LIMIT_MIN : Constraint::LIMIT_MAX;
            any = true;
        }
        if(!any) return;

        std::vector<double> free;
        for(const Param &p : SK.param) free.push_back(p.val);
        SolveGroupFreely(hg, andFindFree);
        if(!SK.GetGroup(hg)->IsSolvedOkay()) {
            // Held there, it can't be solved, as when the rest sets what it
            // measures; so it's left free, past its limit.
            for(Constraint &c : SK.constraint) {
                if(c.group == hg) c.limitHeld = 0;
            }
            size_t i = 0;
            for(Param &p : SK.param) p.val = free[i++];
            SolveGroupFreely(hg, andFindFree);
            return;
        }
    }
}

void SolveSpaceUI::SolveGroupFreely(hGroup hg, bool andFindFree) {
    // Where everything was before, to go back to if the solves don't put each
    // place on a spline on it: going along the splines in parts, which keeps
    // to the way things are, or if that fails, as far as each step says, which
    // can go farther.
    std::vector<double> start;
    auto restart = [&]() {
        size_t i = 0;
        for(Param &p : SK.param) p.val = start[i++];
    };
    for(int jump = 0; jump < 2; jump++) {
        if(jump == 1) {
            if(start.empty()) return;
            restart();
        }
        sys.jumpAlongSplines = (jump == 1);
        if(SolveGroupPasses(hg, andFindFree, &start)) return;
    }
    restart();
}

// The joint angles that a solve of the group measures, and where each was.
struct JointAngleWas {
    hConstraint h;
    double      was;
};
static std::vector<JointAngleWas> JointAnglesNow(hGroup hg) {
    std::vector<JointAngleWas> measured;
    for(const Constraint &c : SK.constraint) {
        if(c.group != hg || !c.JointAngleHasParam()) continue;
        if(Param *p = SK.param.FindByIdNoOops(c.valP)) measured.push_back({ c.h, p->val });
    }
    return measured;
}

// How far, in degrees, the way from turned to the way to, about the joint's
// axis.
static double TurnedAbout(const Constraint *c, Vector from, Vector to) {
    Vector n = (c->workplane == Entity::FREE_IN_3D)
                   ? SK.GetEntity(c->entityC)->VectorGetNum()
                   : SK.GetEntity(c->workplane)->Normal()->NormalN();
    n = n.WithMagnitude(1);
    return atan2(n.Dot(from.Cross(to)), from.Dot(to) - from.Dot(n) * to.Dot(n)) * 180 / PI;
}

// Of each joint angle, by its constraint, as it's dragged: where it would be
// but for each time a drag flipped it over, half way round, as a line held
// upright flips from one side of its joint to the other; from where it was
// put other than by dragging, as when a pose is to be edited, or its value is
// typed. And where the last drag left it, to tell that from. And as the last
// solve found it, what it was, and which ways the two lines or normals it's
// between were; not as a drag starts the next solve, with what's dragged
// where it's dragged to.
struct JointUnflipped {
    double  at;
    double  dragLeft;
    bool    dragged;
    double  solved;
    Vector  a, b;
};
static std::map<uint32_t, JointUnflipped> jointsUnflipped;

// After a solve: true if a joint angle that others follow turned whole turns,
// and so it's to be solved again, for them.
static bool CountJointTurns(Group *g, const std::vector<JointAngleWas> &measured) {
    // Such a joint angle is solved for as any of the angles that are the
    // same but for whole turns, which the geometry can't tell apart; and
    // where the geometry is nearly singular, the solver can take it many
    // turns away in one solve, though the geometry turns little. So count
    // its turns again, like an encoder, from where it was, or at a pose,
    // from where it was taught; it can't have turned half way round in
    // one solve. That moves nothing, unless others follow it, when solve
    // again, for them.
    // But while dragged, by how far each of the two lines that it's between
    // turned, which neither can have turned half way round; but for one that
    // flipped over, just half way round, as a line held upright flips from
    // one side of the joint to the other, which way round the geometry can't
    // tell. That's counted toward where the joint would be unflipped: over
    // and back, again and again, through drag after drag, it never gains or
    // loses a turn. Not for what's solved while the drag goes on, as the
    // moves walked, which aren't where the drag is.
    bool walking = SS.poseWalk.walking, dragging = SS.Dragging() && !walking;
    const double FLIP_WITHIN = 1e-3, LEFT_WITHIN = 1e-4;
    bool again = false;
    for(const JointAngleWas &m : measured) {
        Constraint *c = SK.constraint.FindByIdNoOops(m.h);
        Param *p = c ? SK.param.FindByIdNoOops(c->valP) : NULL;
        if(!p) continue;
        Vector a = SK.GetEntity(c->entityA)->VectorGetNum(),
               b = SK.GetEntity(c->entityB)->VectorGetNum();
        JointUnflipped *u = NULL;
        if(dragging) {
            u = &jointsUnflipped.emplace(m.h.v, JointUnflipped{ m.was, m.was, false, NAN, a, b })
                     .first->second;
        }
        // Only one that measured in this solve, with the equation that
        // makes it the angle, which the solve wrote, but not the one that
        // holds it to a value.
        if(SS.sys.eq.FindByIdNoOops(m.h.equation(1)) &&
           !SS.sys.eq.FindByIdNoOops(m.h.equation(0))) {
            double from = m.was;
            if(c->IsPosed()) {
                double s = c->PoseSValue();
                int k = (int)floor(s + 0.5);
                if(fabs(s - k) < 1e-9 && k >= 0 && k < g->PoseCount()) from = c->poseValue[k];
            }
            double turns = round((p->val - from) / 360);
            // Dragged, from where the last solve left it.
            if(u && fabs(u->solved - m.was) < LEFT_WITHIN) {
                double turnedA = TurnedAbout(c, u->a, a), turnedB = TurnedAbout(c, u->b, b);
                bool flippedA = fabs(fabs(turnedA) - 180) < FLIP_WITHIN,
                     flippedB = fabs(fabs(turnedB) - 180) < FLIP_WITHIN;
                double besides = (flippedB ? 0 : turnedB) - (flippedA ? 0 : turnedA);
                if(c->jointAngle < 0) besides = -besides;
                // Of the ways it could be, half a turn either way for each
                // that flipped, the nearest to where it would be unflipped.
                double to = m.was + besides, unflipped = u->at + besides, best = INFINITY;
                int flips = (flippedA ? 1 : 0) + (flippedB ? 1 : 0);
                for(int k = -flips; k <= flips; k += 2) {
                    double v = m.was + besides + 180 * k;
                    if(fabs(v - unflipped) < best) {
                        best = fabs(v - unflipped);
                        to = v;
                    }
                }
                turns = round((p->val - to) / 360);
                u->at = unflipped;
            } else if(u) {
                u->at += p->val - 360 * turns - m.was;
            }
            if(turns != 0) {
                p->val -= 360 * turns;
                if(c->IsJointLeader()) again = true;
            }
        } else if(u) {
            u->at += p->val - m.was;
        }
        // Nor as solved to find its uncertainty, which is then put back.
        if(walking || SS.uncertainty.finding) continue;
        // And where it's left: by the drag, or put otherwise, unless just
        // where the last drag left it, as solved again once that's let go.
        if(u) {
            u->dragLeft = p->val;
            u->dragged = true;
        } else {
            auto it = jointsUnflipped.find(m.h.v);
            if(it == jointsUnflipped.end() || !it->second.dragged ||
               fabs(p->val - it->second.dragLeft) > LEFT_WITHIN) {
                jointsUnflipped[m.h.v] = JointUnflipped{ p->val, p->val, false, p->val, a, b };
            }
        }
        JointUnflipped &s = jointsUnflipped[m.h.v];
        s.solved = p->val;
        s.a = a;
        s.b = b;
    }
    return again;
}

// Solved for again and again, as places on splines go from one segment to
// the next, and joint angles are counted round again: true once that's done,
// solved or not, or false if it didn't put each place on a spline on it, and
// so is to be tried another way, or gone back from to where it all started.
bool SolveSpaceUI::SolveGroupPasses(hGroup hg, bool andFindFree, std::vector<double> *start) {
    // A solve stops where a place on a spline goes out of a segment, to go on
    // as the next; so enough solves to go along all of each spline, and more.
    int passes = 2;
    for(int pass = 0; pass < passes; pass++) {
        // Walking, what the last solve wrote is kept till now, to solve again
        // along the move.
        if(poseWalk.walking) Platform::FreeAllTemporary();
        WriteEqSystemForGroup(hg);

        // The joint angles, and where each was.
        std::vector<JointAngleWas> measured = JointAnglesNow(hg);
        // And the places on splines.
        std::vector<ConstraintBase::OnCurve> along = ConstraintBase::PlacesOnCurves(hg);
        if(pass == 0 && !along.empty()) {
            if(start->empty()) {
                for(const Param &p : SK.param) start->push_back(p.val);
            }
            for(const ConstraintBase::OnCurve &a : along) {
                passes += 2 + SK.GetEntity(a.curve)->CubicSegments();
            }
            passes = min(passes, 64);
        }

        Group *g = SK.GetGroup(hg);
        g->solved.remove.Clear();
        g->solved.findToFixTimeout = SS.timeoutRedundantConstr;
        // Solved as the moves are walked and played, however it's moved: each
        // rigid body as its frame, its points placed by it, dragged too. And
        // in pose mode, but for a drag, with nothing changed since it was
        // solved in full but where it's put, the Jacobian found as the
        // equations are evaluated. So that it goes along the moves as quickly
        // however it's taken there: scrubbed along the plots, stepped, chosen,
        // or another motion set.
        const bool byAD = sys.jacobianByAD, byRigid = sys.placeByRigid;
        sys.placeByRigid = sys.placeByRigid || poseWalk.byRigid;
        if(g->poseMode && !poseWalk.walking && !Dragging() && g->dofCheckOk &&
           g->PosesMove()) {
            sys.jacobianByAD = sys.jacobianByAD || poseWalk.byAD;
        }
        auto solve = [&]() {
            return sys.Solve(g, &(g->solved.dof),
                                &(g->solved.remove),
                                /*andFindBad=*/!g->allowRedundant,
                                /*andFindFree=*/andFindFree,
                                /*forceDofCheck=*/!g->dofCheckOk);
        };
        SolveResult how = solve();
        // But put far from where it was, as another motion set or pose can put
        // it, the bodies placed by their frames may not come round to where
        // the rest is solved, where solved point by point they do: so then
        // solved so, as it is when it isn't walked.
        if(how != SolveResult::OKAY && how != SolveResult::REDUNDANT_OKAY &&
           sys.placeByRigid && !byRigid && !poseWalk.walking) {
            sys.placeByRigid = false;
            WriteEqSystemForGroup(hg);
            g = SK.GetGroup(hg);
            g->solved.remove.Clear();
            how = solve();
        }
        sys.jacobianByAD = byAD;
        sys.placeByRigid = byRigid;
        if(how == SolveResult::OKAY && !sys.leftSegment) {
            g->dofCheckOk = true;
        }
        g->solved.how = how;
        if(!poseWalk.walking) Platform::FreeAllTemporary();
        if(how != SolveResult::OKAY && how != SolveResult::REDUNDANT_OKAY) {
            // Not solved; and with places on splines, to be gone back to.
            return start->empty();
        }

        bool again = CountJointTurns(g, measured);
        // Or its rigid bodies brought into their shapes, without their points
        // placed, which they now are, from here; and as the solves after it,
        // along a move, start from it.
        again = again || sys.placeAgain;

        // And a place on a spline that went out of the segment it was solved
        // for as is solved for again.
        bool off = ConstraintBase::PlacesWentOff(along) || sys.leftSegment;
        if(off && pass == passes - 1) {
            // No solve put each place where its equations say.
            g->solved.how = SolveResult::DIDNT_CONVERGE;
            return false;
        }
        if(!again && !off) return true;
    }
    return true;
}

// Solved again at S = s, in the move that the last solve of the group was
// in, with nothing else changed since: by Newton's method alone, with the
// equations and their Jacobian as that solve wrote them, which are the same
// all along the move, but for S. So far quicker, as a move is walked a step
// at a time. False if it can't be, or didn't solve so, and so is to be solved
// in full.
bool SolveSpaceUI::SolveGroupAgain(hGroup hg, double s) {
    Group *g = SK.GetGroup(hg);
    if(!poseWalk.walking || !g->PoseModeActive()) return false;
    std::vector<JointAngleWas> measured = JointAnglesNow(hg);
    if(!sys.SolveAgain(g, g->PoseSParam(), hg.equation(Group::POSE_S_EQUATION), s,
                       &(g->solved.dof))) {
        return false;
    }
    g->poseS = s;
    g->solved.how = SolveResult::OKAY;
    if(CountJointTurns(g, measured)) {
        // Others follow a joint angle that turned, which these equations don't
        // know.
        sys.canSolveAgain = false;
        return false;
    }
    return true;
}

void SolveSpaceUI::SolveGroup(hGroup hg, bool andFindFree) {
    Group *g = SK.GetGroup(hg);
    // Whether S starts at a pose between two moves, and if so, everything as
    // it starts; for a drag from there, below.
    int pose = -1;
    std::vector<double> start;
    if(g->PosesMove() && g->poseSegmentOverride == 0 && !g->poseHoldS) {
        if(Param *p = SK.param.FindByIdNoOops(g->PoseSParam())) {
            int k = (int)floor(p->val + 0.5);
            if(k > 0 && k < g->PoseCount() - 1 && fabs(p->val - k) < 1e-9) pose = k;
        }
        if(pose >= 0) {
            for(const Param &p : SK.param) start.push_back(p.val);
        }
    }
    auto restart = [&]() {
        size_t i = 0;
        for(Param &p : SK.param) p.val = start[i++];
    };

    SolveGroupOnce(hg, andFindFree);

    // At a pose, S is in the move that arrives there; but a drag from there
    // may be going on into the next, where going back along the one that
    // arrived would take it the wrong way. So solve for the next one too, and
    // keep whichever takes what's dragged nearer to where it's dragged.
    g = SK.GetGroup(hg);
    if(pose >= 0 && g->poseSFree) {
        auto miss = [&]() {
            double d = 0;
            size_t i = 0;
            for(const Param &p : SK.param) {
                if(sys.dragged.count(p.h)) d += (p.val - start[i]) * (p.val - start[i]);
                i++;
            }
            return d;
        };
        bool arrivingOk = g->IsSolvedOkay();
        double arriving = miss();
        restart();
        g->poseSegmentOverride = pose + 1;
        SolveGroupOnce(hg, andFindFree);
        g = SK.GetGroup(hg);
        g->poseSegmentOverride = 0;
        bool leavingOk = g->IsSolvedOkay();
        if(!leavingOk || (arrivingOk && miss() >= arriving)) {
            restart();
            SolveGroupOnce(hg, andFindFree);
        }
    }

    // A drag can move from one move between poses to the next, but not
    // beyond the first or last pose: if it went there, solve again with S
    // held at that pose.
    g = SK.GetGroup(hg);
    if(g->poseSFree && !g->poseHoldS) {
        double last = g->PoseCount() - 1;
        Param *p = SK.param.FindByIdNoOops(g->PoseSParam());
        if(p && (p->val < 0 || p->val > last)) {
            g->poseS = (p->val < 0) ? 0 : last;
            // Exactly there, from where the solver starts.
            p->val = g->poseS;
            g->poseHoldS = true;
            SolveGroup(hg, andFindFree);
            SK.GetGroup(hg)->poseHoldS = false;
        }
    }
}

SolveResult SolveSpaceUI::TestRankForGroup(hGroup hg, int *rank) {
    Group *g = SK.GetGroup(hg);
    // If we don't calculate dof or redundant is allowed, there is
    // no point to solve rank because this result is not meaningful
    if(g->suppressDofCalculation || g->allowRedundant) return SolveResult::OKAY;
    WriteEqSystemForGroup(hg);
    SolveResult result = sys.SolveRank(g, rank);
    Platform::FreeAllTemporary();
    return result;
}

// The first group up to the active one that failed to solve, said along the
// foot of the sketch; or nothing, as they all solve.
void SolveSpaceUI::SayHowSolved() {
    std::string said;
    for(hGroup hg : SK.groupOrder) {
        Group *g = SK.GetGroup(hg);
        if(!g->IsSolvedOkay()) {
            const char *how = "unsolvable constraints";
            if(g->solved.how == SolveResult::REDUNDANT_OKAY) how = "redundant constraints";
            if(g->solved.how == SolveResult::TOO_MANY_UNKNOWNS) how = "too many unknowns";
            said = ssprintf("SOLVE FAILED in %s: %s (see ERR in the list of groups)",
                            g->DescriptionString().c_str(), how);
            break;
        }
        if(hg == GW.activeGroup) break;
    }
    SetStatus("solve", said);
}

bool SolveSpaceUI::ActiveGroupsOkay() {
    for(int i = 0; i < SK.groupOrder.n; i++) {
        Group *g = SK.GetGroup(SK.groupOrder[i]);
        if(!g->IsSolvedOkay())
            return false;
        if(g->h == SS.GW.activeGroup)
            break;
    }
    return true;
}

} // namespace SolveSpace
