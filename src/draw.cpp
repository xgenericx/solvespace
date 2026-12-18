//-----------------------------------------------------------------------------
// The root function to paint our graphics window, after setting up all the
// views and such appropriately. Also contains all the stuff to manage the
// selection.
//
// Copyright 2008-2013 Jonathan Westhues.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

static Canvas::hStroke OverlayStroke(Canvas *canvas, RgbaColor color, double width);

bool GraphicsWindow::Selection::Equals(Selection *b) {
    if(entity     != b->entity)     return false;
    if(constraint != b->constraint) return false;
    if(body       != b->body)       return false;
    return true;
}

bool GraphicsWindow::Selection::IsEmpty() {
    if(entity.v)        return false;
    if(constraint.v)    return false;
    return true;
}

bool GraphicsWindow::Selection::HasEndpoints() {
    if(!entity.v) return false;
    Entity *e = SK.GetEntity(entity);
    return e->HasEndpoints();
}

void GraphicsWindow::Selection::Clear() {
    entity.v = constraint.v = 0;
    emphasized = false;
    body = false;
}

void GraphicsWindow::Selection::Draw(bool isHovered, Canvas *canvas) {
    const Camera &camera = canvas->GetCamera();

    std::vector<Vector> refs;
    if(entity.v && body) {
        // A body: all of its lines and curves, as the envelope has it, or
        // else as found for the rules, or else just the one that stands for
        // it; and round it, in the envelope, if that's shown, its outline.
        std::vector<hEntity> curves;
        int b = SS.PoseEnvelopeBodyOf(entity);
        if(b >= 0) {
            curves = SS.poseEnvelope.bodyCurves[b];
        } else if(!SS.PoseBodyOf(entity, &curves)) {
            curves = { entity };
        }
        for(hEntity he : curves) {
            if(Entity *e = SK.entity.FindByIdNoOops(he)) {
                e->Draw(isHovered ? Entity::DrawAs::HOVERED : Entity::DrawAs::SELECTED, canvas);
            }
        }
        const auto &env = SS.poseEnvelope;
        if(b >= 0 && env.shown) {
            Canvas::hStroke hcs = OverlayStroke(
                canvas, Style::Color(isHovered ? Style::HOVERED : Style::SELECTED), 4);
            for(size_t i = 0; i < env.loops.size() && i < env.body.size(); i++) {
                if(env.body[i] != b) continue;
                const std::vector<Vector> &loop = env.loops[i];
                for(size_t k = 1; k < loop.size(); k++) canvas->DrawLine(loop[k - 1], loop[k], hcs);
            }
        }
        if(emphasized) {
            if(Entity *e = SK.entity.FindByIdNoOops(entity)) e->GetReferencePoints(&refs);
        }
    } else if(entity.v) {
        Entity *e = SK.GetEntity(entity);
        e->Draw(isHovered ? Entity::DrawAs::HOVERED :
                            Entity::DrawAs::SELECTED,
                canvas);
        if(emphasized) {
            e->GetReferencePoints(&refs);
        }
    }
    if(constraint.v) {
        Constraint *c = SK.GetConstraint(constraint);
        c->Draw(isHovered ? Constraint::DrawAs::HOVERED :
                            Constraint::DrawAs::SELECTED,
                canvas);
        if(emphasized) {
            c->GetReferencePoints(camera, &refs);
        }
    }
    if(emphasized && (constraint.v || entity.v)) {
        // We want to emphasize this constraint or entity, by drawing a thick
        // line from the top left corner of the screen to the reference point(s)
        // of that entity or constraint.
        Canvas::Stroke strokeEmphasis = {};
        strokeEmphasis.layer  = Canvas::Layer::FRONT;
        strokeEmphasis.color  = Style::Color(Style::HOVERED).WithAlpha(50);
        strokeEmphasis.width  = 40;
        strokeEmphasis.unit   = Canvas::Unit::PX;
        Canvas::hStroke hcsEmphasis = canvas->GetStroke(strokeEmphasis);

        Point2d topLeftScreen;
        topLeftScreen.x = -(double)camera.width / 2;
        topLeftScreen.y = (double)camera.height / 2;
        Vector topLeft = camera.UnProjectPoint(topLeftScreen);

        auto it = std::unique(refs.begin(), refs.end(),
                              [](const Vector &a, const Vector &b) { return a.Equals(b); });
        refs.erase(it, refs.end());
        for(const Vector &p : refs) {
            canvas->DrawLine(topLeft, p, hcsEmphasis);
        }
    }
}

void GraphicsWindow::ClearSelection() {
    selection.Clear();
    SS.ScheduleShowTW();
    Invalidate();
}

void GraphicsWindow::ClearNonexistentSelectionItems() {
    bool change = false;
    Selection *s;
    selection.ClearTags();
    for(s = selection.First(); s; s = selection.NextAfter(s)) {
        if(s->constraint.v && !(SK.constraint.FindByIdNoOops(s->constraint))) {
            s->tag = 1;
            change = true;
        }
        if(s->entity.v && !(SK.entity.FindByIdNoOops(s->entity))) {
            s->tag = 1;
            change = true;
        }
    }
    selection.RemoveTagged();
    if(change) Invalidate();
}

//-----------------------------------------------------------------------------
// Is this entity/constraint selected?
//-----------------------------------------------------------------------------
bool GraphicsWindow::IsSelected(hEntity he) {
    Selection s = {};
    s.entity = he;
    return IsSelected(&s);
}
bool GraphicsWindow::IsSelected(Selection *st) {
    Selection *s;
    for(s = selection.First(); s; s = selection.NextAfter(s)) {
        if(s->Equals(st)) {
            return true;
        }
    }
    return false;
}

//-----------------------------------------------------------------------------
// Unselect an item, if it is selected. We can either unselect just that item,
// or also unselect any coincident points. The latter is useful if the user
// somehow selects two coincident points (like with select all), because it
// would otherwise be impossible to de-select the lower of the two.
//-----------------------------------------------------------------------------
void GraphicsWindow::MakeUnselected(hEntity he, bool coincidentPointTrick) {
    Selection stog = {};
    stog.entity = he;
    MakeUnselected(&stog, coincidentPointTrick);
}
void GraphicsWindow::MakeUnselected(Selection *stog, bool coincidentPointTrick){
    if(stog->IsEmpty()) return;

    Selection *s;

    // If an item was selected, then we just un-select it.
    selection.ClearTags();
    for(s = selection.First(); s; s = selection.NextAfter(s)) {
        if(s->Equals(stog)) {
            s->tag = 1;
        }
    }
    // If two points are coincident, then it's impossible to hover one of
    // them. But make sure to deselect both, to avoid mysterious seeming
    // inability to deselect if the bottom one did somehow get selected.
    if(stog->entity.v && coincidentPointTrick) {
        Entity *e = SK.GetEntity(stog->entity);
        if(e->IsPoint()) {
            Vector ep = e->PointGetNum();
            for(s = selection.First(); s; s = selection.NextAfter(s)) {
                if(!s->entity.v) continue;
                if(s->entity == stog->entity)
                    continue;
                Entity *se = SK.GetEntity(s->entity);
                if(!se->IsPoint()) continue;
                if(ep.Equals(se->PointGetNum())) {
                    s->tag = 1;
                }
            }
        }
    }
    selection.RemoveTagged();
}

//-----------------------------------------------------------------------------
// Select an item, if it isn't selected already.
//-----------------------------------------------------------------------------
void GraphicsWindow::MakeSelected(hEntity he) {
    Selection stog = {};
    stog.entity = he;
    MakeSelected(&stog);
}

void GraphicsWindow::MakeSelected(hConstraint hc) {
    Selection stog = {};
    stog.constraint = hc;
    MakeSelected(&stog);
}

void GraphicsWindow::MakeSelected(Selection *stog) {
    if(stog->IsEmpty()) return;
    if(IsSelected(stog)) return;

    if(stog->entity.v != 0 && SK.GetEntity(stog->entity)->IsFace()) {
        // In the interest of speed for the triangle drawing code,
        // only MAX_SELECTABLE_FACES faces may be selected at a time.
        unsigned int c = 0;
        Selection *s;
        selection.ClearTags();
        for(s = selection.First(); s; s = selection.NextAfter(s)) {
            hEntity he = s->entity;
            if(he.v != 0 && SK.GetEntity(he)->IsFace()) {
                c++;
                // See also GraphicsWindow::GroupSelection "if(e->IsFace())"
                // and Group::DrawMesh "case DrawMeshAs::SELECTED:"
                if(c >= MAX_SELECTABLE_FACES) s->tag = 1;
            }
        }
        selection.RemoveTagged();
    }

    selection.Add(stog);
}

//-----------------------------------------------------------------------------
// Select everything that lies within the marquee view-aligned rectangle.
//-----------------------------------------------------------------------------
void GraphicsWindow::SelectByMarquee() {
    NoteView();
    Point2d marqueePoint = ProjectPoint(orig.marqueePoint);
    BBox marqueeBBox = BBox::From({marqueePoint.x, marqueePoint.y, VERY_NEGATIVE},
                                  {orig.mouse.x, orig.mouse.y, VERY_POSITIVE});

    for(Entity &e : SK.entity) {
        if(e.group != SS.GW.activeGroup) continue;
        if(e.IsFace() || e.IsDistance()) continue;
        if(!e.IsVisible()) continue;

        bool entityHasBBox;
        BBox entityBBox = e.GetOrGenerateScreenBBox(&entityHasBBox);
        if(entityHasBBox && entityBBox.Overlaps(marqueeBBox)) {
            if(e.type == Entity::Type::LINE_SEGMENT) {
                Vector p0 = SS.GW.ProjectPoint3(e.EndpointStart());
                Vector p1 = SS.GW.ProjectPoint3(e.EndpointFinish());
                if((!marqueeBBox.Contains({p0.x, p0.y}, 0)) &&
                   (!marqueeBBox.Contains({p1.x, p1.y}, 0))) {
                    // The selection marquee does not contain either of the line segment end points.
                    // This means that either the segment is entirely outside the marquee or that
                    // it intersects it. Check if it does...
                    if(!Vector::BoundingBoxIntersectsLine(marqueeBBox.maxp, marqueeBBox.minp, p0,
                                                          p1, true)) {
                        // ... it does not so it is outside.
                        continue;
                    }
                }
            }
            MakeSelected(e.h);
        }
    }
}

//-----------------------------------------------------------------------------
// Sort the selection according to various criteria: the entities and
// constraints separately, counts of certain types of entities (circles,
// lines, etc.), and so on.
//-----------------------------------------------------------------------------
void GraphicsWindow::GroupSelection() {
    gs = {};
    int i;
    for(i = 0; i < selection.n; i++) {
        Selection *s = &(selection[i]);
        // A body picked from the envelope is only that, as the line or curve
        // that stands for it.
        if(s->entity.v && s->body) {
            (gs.n)++;
            (gs.bodies)++;
            gs.body.push_back(s->entity);
            continue;
        }
        if(s->entity.v) {
            (gs.n)++;

            Entity *e = SK.entity.FindById(s->entity);

            if(e->IsStylable()) gs.stylables++;

            // A list of points, and a list of all entities that aren't points.
            if(e->IsPoint()) {
                gs.points++;
                gs.point.push_back(s->entity);
            } else {
                gs.entities++;
                gs.entity.push_back(s->entity);
            }

            // And an auxiliary list of normals, including normals from
            // workplanes.
            if(e->IsNormal()) {
                gs.anyNormals++;
                gs.anyNormal.push_back(s->entity);
            } else if(e->IsWorkplane()) {
                gs.anyNormals++;
                gs.anyNormal.push_back(e->Normal()->h);
            }

            // And of vectors (i.e., stuff with a direction to constrain)
            if(e->HasVector()) {
                gs.vectors++;
                gs.vector.push_back(s->entity);
            }

            // Faces (which are special, associated/drawn with triangles)
            if(e->IsFace()) {
                gs.faces++;
                gs.face.push_back(s->entity);
            }

            if(e->HasEndpoints()) {
                (gs.withEndpoints)++;
            }

            // And some aux counts too
            switch(e->type) {
                case Entity::Type::WORKPLANE:      (gs.workplanes)++; break;
                case Entity::Type::LINE_SEGMENT:   (gs.lineSegments)++; break;
                case Entity::Type::CUBIC:          (gs.cubics)++; break;
                case Entity::Type::CUBIC_PERIODIC: (gs.periodicCubics)++; break;

                case Entity::Type::ARC_OF_CIRCLE:
                    (gs.circlesOrArcs)++;
                    (gs.arcs)++;
                    break;

                case Entity::Type::CIRCLE:         (gs.circlesOrArcs)++; break;

                default: break;
            }
        }
        if(s->constraint.v) {
            gs.constraints++;
            gs.constraint.push_back(s->constraint);
            Constraint *c = SK.GetConstraint(s->constraint);
            if(c->IsStylable()) gs.stylables++;
            if(c->HasLabel()) gs.constraintLabels++;
        }
    }
}

Camera GraphicsWindow::GetCamera() const {
    Camera camera = {};
    if(window) {
        window->GetContentSize(&camera.width, &camera.height);
        camera.pixelRatio = window->GetDevicePixelRatio();
        camera.gridFit    = (window->GetDevicePixelRatio() == 1);
    } else {    // solvespace-cli
        camera.width = 297.0;   // A4? Whatever...
        camera.height = 210.0;
        camera.pixelRatio = 1.0;
        camera.gridFit    = camera.pixelRatio == 1.0;
    }
    camera.offset     = offset;
    camera.projUp     = projUp;
    camera.projRight  = projRight;
    camera.scale      = scale;
    camera.tangent    = SS.CameraTangent();
    return camera;
}

Lighting GraphicsWindow::GetLighting() const {
    Lighting lighting = {};
    lighting.backgroundColor   = SS.backgroundColor;
    lighting.ambientIntensity  = SS.ambientIntensity;
    lighting.lightIntensity[0] = SS.lightIntensity[0];
    lighting.lightIntensity[1] = SS.lightIntensity[1];
    lighting.lightDirection[0] = SS.lightDir[0];
    lighting.lightDirection[1] = SS.lightDir[1];
    return lighting;
}

GraphicsWindow::Selection GraphicsWindow::ChooseFromHoverToSelect() {
    Selection sel = {};
    if(hoverList.IsEmpty())
        return sel;

    Group *activeGroup = SK.GetGroup(SS.GW.activeGroup);
    int bestOrder = -1;
    int bestZIndex = 0;
    double bestDepth = VERY_POSITIVE;
    
    for(const Hover &hov : hoverList) {
        hGroup hg = {};
        if(hov.selection.entity.v != 0) {
            hg = SK.GetEntity(hov.selection.entity)->group;
        } else if(hov.selection.constraint.v != 0) {
            hg = SK.GetConstraint(hov.selection.constraint)->group;
        }

        Group *g = SK.GetGroup(hg);
        if(g->order > activeGroup->order) continue;
        if(bestOrder != -1 && (bestOrder > g->order || bestZIndex > hov.zIndex)) continue;
        // we have hov.zIndex is >= best and hov.group is >= best (but not > active group)
        if(hov.depth > bestDepth && bestOrder == g->order && bestZIndex == hov.zIndex) continue;
        bestOrder  = g->order;
        bestZIndex = hov.zIndex;
        bestDepth = hov.depth;
        sel = hov.selection;
    }
    return sel;
}

// This uses the same logic as hovering and static entity selection
// but ignores points known not to be draggable
GraphicsWindow::Selection GraphicsWindow::ChooseFromHoverToDrag() {
    Selection sel = {};
    if(hoverList.IsEmpty())
        return sel;

    Group *activeGroup = SK.GetGroup(SS.GW.activeGroup);
    int bestOrder = -1;
    int bestZIndex = 0;
    double bestDepth = VERY_POSITIVE;

    for(const Hover &hov : hoverList) {
        hGroup hg = {};
        if(hov.selection.entity.v != 0) {
            Entity *e = SK.GetEntity(hov.selection.entity);
            if (!e->CanBeDragged()) continue;
            hg = e->group;
        } else if(hov.selection.constraint.v != 0) {
            hg = SK.GetConstraint(hov.selection.constraint)->group;
        }

        Group *g = SK.GetGroup(hg);
        if(g->order > activeGroup->order) continue;
        if(bestOrder != -1 && (bestOrder > g->order || bestZIndex > hov.zIndex)) continue;
        // we have hov.zIndex is >= best and hov.group is >= best (but not > active group)
        if(hov.depth > bestDepth && bestOrder == g->order && bestZIndex == hov.zIndex) continue;
        bestOrder  = g->order;
        bestZIndex = hov.zIndex;
        sel = hov.selection;
    }
    return sel;
}

// Where a group's own entities are listed, from start to before end: all
// together, since their handles are the group's, in as many groups' worth of
// them as it has.
void GraphicsWindow::ListedAt(hGroup hg, int *start, int *end) {
    auto at = [](uint64_t v) {
        int lo = 0, hi = SK.entity.n;
        while(lo < hi) {
            int mid = (lo + hi) / 2;
            if((uint64_t)SK.entity[mid].h.v < v) lo = mid + 1; else hi = mid;
        }
        return lo;
    };
    uint64_t first = hg.entity(0).v;
    Group *g = SK.group.FindByIdNoOops(hg);
    *start = at(first);
    *end   = at(first + (uint64_t)0x10000 * (g ? g->EntityBlocks() : 1));
}

// Did the view projection change? If so, the boxes round entities on the
// screen are for another view, and out of date.
void GraphicsWindow::NoteView() {
    double tangent = SS.CameraTangent();
    if(cached.view == 0 ||
           !offset.EqualsExactly(cached.offset) ||
           !projRight.EqualsExactly(cached.projRight) ||
           !projUp.EqualsExactly(cached.projUp) ||
           EXACT(scale != cached.scale) ||
           EXACT(tangent != cached.tangent)) {
        cached.offset = offset;
        cached.projRight = projRight;
        cached.projUp = projUp;
        cached.scale = scale;
        cached.tangent = tangent;
        cached.view++;
        if(cached.view == 0) {
            // Round again, past what no view is; any box found that long ago
            // goes with this one only by chance, so all are found again.
            for(Entity &e : SK.entity) {
                e.screenBBoxOf = 0;
            }
            cached.view = 1;
        }
    }
}

// As the outlines are on the screen; only of the active group's preview, and
// where its bodies are told apart.
int GraphicsWindow::EnvelopeBodyAt(Point2d mp, double reach) {
    const auto &env = SS.poseEnvelope;
    if(!env.shown || !env.perBody || env.bodyCurves.empty()) return -1;
    if(SS.posePreview.group != activeGroup) return -1;
    int best = -1;
    double nearest = reach;
    for(size_t i = 0; i < env.loops.size() && i < env.body.size(); i++) {
        const std::vector<Vector> &loop = env.loops[i];
        int b = env.body[i];
        if(loop.empty() || b < 0 || b >= (int)env.bodyCurves.size()) continue;
        Point2d from = ProjectPoint(loop[0]);
        for(size_t k = 1; k < loop.size(); k++) {
            Point2d to = ProjectPoint(loop[k]);
            double d = mp.DistanceToLine(from, to.Minus(from), /*asSegment=*/true);
            if(d < nearest) {
                nearest = d;
                best = b;
            }
            from = to;
        }
    }
    return best;
}

// Of the active group in pose mode, whether a pin's shown, as it is when its
// pose is, and what it's of; and the pose it's at. Its head is drawn a little
// up and to the right of where it holds, which is what's grabbed to drag it.
static bool PinShown(const Group *g, const Group::PosePin &pin, int *pose) {
    if(!g || !g->PoseModeActive()) return false;
    *pose = g->PoseIndexOfId(pin.poseId);
    return *pose >= 0 && SK.entity.FindByIdNoOops(pin.entity) != NULL;
}
static Vector PinHead(const Camera &camera, Vector at) {
    return at.Plus(camera.projRight.ScaledBy(8 / camera.scale))
             .Plus(camera.projUp.ScaledBy(16 / camera.scale));
}

int GraphicsWindow::PosePinAt(Point2d mp, double reach) {
    Group *g = SK.group.FindByIdNoOops(activeGroup);
    if(!g || pending.operation != Pending::NONE) return -1;
    Camera camera = GetCamera();
    int best = -1;
    double nearest = reach;
    for(size_t i = 0; i < g->posePins.size(); i++) {
        int pose;
        if(!PinShown(g, g->posePins[i], &pose)) continue;
        double d = mp.DistanceTo(ProjectPoint(PinHead(camera, g->posePins[i].at)));
        if(d < nearest) {
            nearest = d;
            best = (int)i;
        }
    }
    return best;
}

// The grip on a dimension, for dragging its value, is its label's right: for a
// dimension that can be stepped, as the wheel does, by what's hovered or
// dragged. Sized on the screen, so never cached.
static const double GRIP_GAP = 10, GRIP_HALF = 8;

bool GraphicsWindow::GripShown(const Constraint *c) {
    if(!c || pending.operation == Pending::COMMAND) return false;
    if(pending.operation != Pending::NONE && pending.operation != Pending::DRAGGING_DIM_VALUE) {
        return false;
    }
    return c->HasLabel() && c->type != Constraint::Type::COMMENT && c->IsVisible() &&
           c->CanNudge();
}

// Where its centre is, in the sketch.
static Vector GripCentre(const Constraint *c, const Camera &camera) {
    Vector o = const_cast<Constraint *>(c)->GetLabelPos(camera);
    double textHeight = Style::TextHeight(c->GetStyle()) / camera.scale;
    double swidth  = VectorFont::Builtin()->GetWidth(textHeight, c->ShownLabel()),
           sheight = VectorFont::Builtin()->GetCapHeight(textHeight);
    return o.Plus(camera.projRight.WithMagnitude(swidth + (GRIP_GAP + GRIP_HALF) / camera.scale))
            .Plus(camera.projUp.WithMagnitude(sheight / 2));
}

// And in the window's pixels.
Point2d GraphicsWindow::GripAt(const Constraint *c) {
    return ProjectPoint(GripCentre(c, GetCamera()));
}

// Whether the mouse is over the grip, a little beyond what's drawn.
bool GraphicsWindow::GripHit(const Constraint *c, Point2d mp) {
    if(!GripShown(c)) return false;
    Point2d at = GripAt(c);
    return fabs(mp.x - at.x) <= GRIP_HALF + 3 && fabs(mp.y - at.y) <= 9;
}

void GraphicsWindow::DrawDimGrip(Canvas *canvas) {
    // Only over a window's mouse; not in what's drawn to a file or a picture.
    if(!window || !gripOf.v) return;
    Constraint *c = SK.constraint.FindByIdNoOops(gripOf);
    if(!GripShown(c)) return;
    Camera camera = GetCamera();
    bool bright = hoveredGrip || pending.operation == Pending::DRAGGING_DIM_VALUE;
    Canvas::Stroke stroke = {};
    stroke.layer = Canvas::Layer::FRONT;
    stroke.zIndex = 5;
    stroke.unit = Canvas::Unit::PX;
    stroke.width = bright ? 3 : 2;
    stroke.color = bright ? RgbaColor::FromFloat(1.0f, 1.0f, 0.35f)
                          : RgbaColor::FromFloat(1.0f, 0.6f, 0.15f);
    Canvas::hStroke hcs = canvas->GetStroke(stroke);
    Vector centre = GripCentre(c, camera);
    Vector right = camera.projRight.WithMagnitude(1 / camera.scale),
           up    = camera.projUp.WithMagnitude(1 / camera.scale);
    Vector a = centre.Minus(right.ScaledBy(GRIP_HALF)), b = centre.Plus(right.ScaledBy(GRIP_HALF));
    canvas->DrawLine(a, b, hcs);
    for(int sign : { -1, 1 }) {
        Vector tip = (sign < 0) ? a : b;
        Vector back = tip.Minus(right.ScaledBy(sign * 4));
        canvas->DrawLine(tip, back.Plus(up.ScaledBy(3)), hcs);
        canvas->DrawLine(tip, back.Minus(up.ScaledBy(3)), hcs);
    }
}

void GraphicsWindow::HitTestMakeSelection(Point2d mp) {
    hoverList = {};
    Selection sel = {};

    NoteView();

    ObjectPicker canvas = {};
    canvas.camera    = GetCamera();
    canvas.selRadius = 10.0;
    canvas.point     = mp;
    canvas.maxZIndex = -1;

    // What's picked only near where it's drawn, as a point or a curve is,
    // isn't tried when the box round it on the screen, made larger by as
    // far as the pick reaches and as wide as any line or point is drawn,
    // doesn't hold the mouse; it couldn't be picked. A curve's box is round
    // the curves it's drawn with, so is as they are; but not when it's drawn
    // out of place, exploded, or part of it's behind the eye. Any other
    // point is tried, since it could have been moved, as by a drag, since
    // it was boxed.
    double reach = canvas.selRadius + std::max(14.0, Style::WidestStroke()) / 2 + 1;
    auto outOfReach = [&](const BBox &box) {
        return mp.x < box.minp.x - reach || mp.x > box.maxp.x + reach ||
               mp.y < box.minp.y - reach || mp.y > box.maxp.y + reach;
    };
    auto isCurve = [](const Entity &e) {
        switch(e.type) {
            case Entity::Type::LINE_SEGMENT:
            case Entity::Type::CIRCLE:
            case Entity::Type::ARC_OF_CIRCLE:
            case Entity::Type::CUBIC:
            case Entity::Type::CUBIC_PERIODIC:
            case Entity::Type::TTF_TEXT:
                return true;
            default:
                return false;
        }
    };
    auto curveOutOfReach = [&](Entity &e) {
        if(!isCurve(e)) return false;
        if(SS.explode && e.group == activeGroup) return false;
        bool hasBBox;
        BBox box = e.GetOrGenerateScreenBBox(&hasBBox);
        return hasBBox && e.screenBBoxAhead && outOfReach(box);
    };

    // Of a group whose entities are kept, as a large drawing's are, and that
    // hasn't been moved since they were made, the points too are boxed; and
    // the boxes are kept, in the order the entities are listed, for as long
    // as the view and the group's entities are as they were, so that a hover
    // over the drawing goes through a list of boxes, not all of its entities.
    struct Run {
        int start, end;
        PickBoxes *boxes;
    };
    std::vector<Run> runs;
    for(auto it = pickBoxes.begin(); it != pickBoxes.end();) {
        if(SK.IsKept(hGroup{ it->first })) it++; else it = pickBoxes.erase(it);
    }
    for(hGroup hg : SK.keptGroups) {
        if(pickWithoutCulling) break;
        Group *g = SK.group.FindByIdNoOops(hg);
        if(g == NULL || g->LinkedStamp() != g->madeFrom) continue;
        if(SS.explode && hg == activeGroup) continue;
        Run run;
        ListedAt(hg, &run.start, &run.end);
        run.boxes = &pickBoxes[hg.v];
        PickBoxes *pb = run.boxes;
        if(pb->view != cached.view || pb->madeFrom != g->madeFrom ||
           (int)pb->box.size() != run.end - run.start) {
            pb->view     = cached.view;
            pb->madeFrom = g->madeFrom;
            pb->box.clear();
            for(int i = run.start; i < run.end; i++) {
                Entity &e = SK.entity[i];
                BBox box = BBox::From(Vector::From(VERY_NEGATIVE, VERY_NEGATIVE, 0),
                                      Vector::From(VERY_POSITIVE, VERY_POSITIVE, 0));
                if(e.IsPoint() || isCurve(e)) {
                    bool hasBBox;
                    BBox eb = e.GetOrGenerateScreenBBox(&hasBBox);
                    if(hasBBox && e.screenBBoxAhead) box = eb;
                }
                pb->box.push_back(box);
            }
        }
        runs.push_back(run);
    }
    std::sort(runs.begin(), runs.end(),
              [](const Run &a, const Run &b) { return a.start < b.start; });

    auto tryEntity = [&](Entity &e) {
        if(!e.IsVisible()) return;

        // If faces aren't selectable, image entities aren't either.
        if(e.type == Entity::Type::IMAGE && !showFaces) return;

        // Don't hover whatever's being dragged.
        if(IsFromPending(e.h.request())) {
            // The one exception is when we're creating a new cubic; we
            // want to be able to hover the first point, because that's
            // how we turn it into a periodic spline.
            if(!e.IsPoint()) return;
            if(!e.h.isFromRequest()) return;
            Request *r = SK.GetRequest(e.h.request());
            if(r->type != Request::Type::CUBIC) return;
            if(r->extraPoints < 2) return;
            if(e.h.v != r->h.entity(1).v) return;
        }

        if(canvas.Pick([&]{ e.Draw(Entity::DrawAs::DEFAULT, &canvas); })) {
            Hover hov = {};
            hov.distance = canvas.minDistance;
            hov.zIndex   = canvas.maxZIndex;
            hov.depth    = canvas.minDepth;
            hov.selection.entity = e.h;
            hoverList.Add(&hov);
        }
    };

    // Always do the entities; we might be dragging something that should
    // be auto-constrained, and we need the hover for that.
    size_t r = 0;
    for(int i = 0; i < SK.entity.n; i++) {
        if(r < runs.size() && i == runs[r].start) {
            const std::vector<BBox> &box = runs[r].boxes->box;
            for(size_t j = 0; j < box.size(); j++) {
                if(!outOfReach(box[j])) tryEntity(SK.entity[i + (int)j]);
            }
            i = runs[r].end - 1;
            r++;
            continue;
        }
        Entity &e = SK.entity[i];
        if(!pickWithoutCulling && curveOutOfReach(e)) continue;
        tryEntity(e);
    }

    // The constraints and faces happen only when nothing's in progress.
    if(pending.operation == Pending::NONE) {
        // Constraints
        for(Constraint &c : SK.constraint) {
            if(canvas.Pick([&]{ c.Draw(Constraint::DrawAs::DEFAULT, &canvas); })) {
                Hover hov = {};
                hov.distance = canvas.minDistance;
                hov.zIndex   = canvas.maxZIndex;
                hov.selection.constraint = c.h;
                hoverList.Add(&hov);
            }
        }
    }

    std::sort(hoverList.begin(), hoverList.end(),
        [](const Hover &a, const Hover &b) {
            if(a.zIndex == b.zIndex) return a.distance < b.distance;
            return a.zIndex > b.zIndex;
        });
    sel = ChooseFromHoverToSelect();

    // With nothing else there, the per-body envelope of the moves, if it's
    // shown: the body whose outline is nearest, as one of its lines or curves
    // that stands for it, picked as its body. Not to drag, nor in the list of
    // what could be, since it's none of those; but over the faces.
    if(pending.operation == Pending::NONE && sel.IsEmpty()) {
        int b = EnvelopeBodyAt(mp, canvas.selRadius);
        hEntity standIn = SS.PoseEnvelopeStandIn(b);
        if(standIn.v) {
            sel.entity = standIn;
            sel.body = true;
        }
    }

    // And with still nothing there, the paths of a group drawn as a ghost:
    // named in a tip, and lit, but nothing to select.
    int ghostStep = -1, ghost = -1;
    if(pending.operation == Pending::NONE && sel.IsEmpty()) {
        ghost = SS.GroupPathAt(mp, canvas.selRadius, &ghostStep);
    }
    SetGroupPathHover(ghost, ghostStep, mp);

    if(pending.operation == Pending::NONE) {
        // Faces, from the triangle mesh; these are lowest priority
        if(sel.constraint.v == 0 && sel.entity.v == 0 && showShaded && showFaces) {
            Group *g = SK.GetGroup(activeGroup);
            SMesh *m = &(g->displayMesh);

            uint32_t v = m->FirstIntersectionWith(mp);
            if(v) {
                sel.entity.v = v;
                Hover hov = {};
                hov.selection = sel;
                hoverList.Add(&hov);
            }
        }
    }

    canvas.Clear();

    if(!sel.Equals(&hover)) {
        hover = sel;
        Invalidate();
    }
}

//-----------------------------------------------------------------------------
// Project a point in model space to screen space, exactly as gl would; return
// units are pixels.
//-----------------------------------------------------------------------------
Point2d GraphicsWindow::ProjectPoint(Vector p) {
    Vector p3 = ProjectPoint3(p);
    Point2d p2 = { p3.x, p3.y };
    return p2;
}
//-----------------------------------------------------------------------------
// Project a point in model space to screen space, exactly as gl would; return
// units are pixels. The z coordinate is also returned, also in pixels.
//-----------------------------------------------------------------------------
Vector GraphicsWindow::ProjectPoint3(Vector p) {
    double w;
    Vector r = ProjectPoint4(p, &w);
    return r.ScaledBy(scale/w);
}
//-----------------------------------------------------------------------------
// Project a point in model space halfway into screen space. The scale is
// not applied, and the perspective divide isn't applied; instead the w
// coordinate is returned separately.
//-----------------------------------------------------------------------------
Vector GraphicsWindow::ProjectPoint4(Vector p, double *w) {
    p = p.Plus(offset);

    Vector r;
    r.x = p.Dot(projRight);
    r.y = p.Dot(projUp);
    r.z = p.Dot(projUp.Cross(projRight));

    *w = 1 + r.z*SS.CameraTangent()*scale;
    return r;
}

//-----------------------------------------------------------------------------
// Return a point in the plane parallel to the screen and through the offset,
// that projects onto the specified (x, y) coordinates.
//-----------------------------------------------------------------------------
Vector GraphicsWindow::UnProjectPoint(Point2d p) {
    Vector orig = offset.ScaledBy(-1);

    // Note that we ignoring the effects of perspective. Since our returned
    // point has the same component normal to the screen as the offset, it
    // will have z = 0 after the rotation is applied, thus w = 1. So this is
    // correct.
    orig = orig.Plus(projRight.ScaledBy(p.x / scale)).Plus(
                     projUp.   ScaledBy(p.y / scale));
    return orig;
}

Vector GraphicsWindow::UnProjectPoint3(Vector p) {
    p.z = p.z / (scale - p.z * SS.CameraTangent() * scale);
    double w = 1 + p.z * SS.CameraTangent() * scale;
    p.x *= w / scale;
    p.y *= w / scale;

    Vector orig = offset.ScaledBy(-1);
    orig = orig.Plus(projRight.ScaledBy(p.x)).Plus(
                     projUp.   ScaledBy(p.y).Plus(
                     projRight.Cross(projUp). ScaledBy(p.z)));
    return orig;
}

void GraphicsWindow::NormalizeProjectionVectors() {
    if(projRight.Magnitude() < LENGTH_EPS) {
        projRight = {1, 0, 0};
    }

    Vector norm = projRight.Cross(projUp);
    // If projRight and projUp somehow ended up parallel, then pick an
    // arbitrary projUp normal to projRight.
    if(norm.Magnitude() < LENGTH_EPS) {
        norm = projRight.Normal(0);
    }
    projUp = norm.Cross(projRight);

    projUp = projUp.WithMagnitude(1);
    projRight = projRight.WithMagnitude(1);
}

void GraphicsWindow::DrawSnapGrid(Canvas *canvas) {
    if(!LockedInWorkplane()) return;

    const Camera &camera = canvas->GetCamera();
    double width  = camera.width,
           height = camera.height;

    hEntity he = ActiveWorkplane();
    EntityBase *wrkpl = SK.GetEntity(he),
               *norm  = wrkpl->Normal();
    Vector n = projUp.Cross(projRight);
    Vector wu, wv, wn, wp;
    wp = SK.GetEntity(wrkpl->point[0])->PointGetNum();
    wu = norm->NormalU();
    wv = norm->NormalV();
    wn = norm->NormalN();

    double g = SS.gridSpacing;

    double umin = VERY_POSITIVE, umax = VERY_NEGATIVE,
           vmin = VERY_POSITIVE, vmax = VERY_NEGATIVE;
    int a;
    for(a = 0; a < 4; a++) {
        // Ideally, we would just do +/- half the width and height; but
        // allow some extra slop for rounding.
        Vector horiz = projRight.ScaledBy((0.6*width)/scale  + 2*g),
               vert  = projUp.   ScaledBy((0.6*height)/scale + 2*g);
        if(a == 2 || a == 3) horiz = horiz.ScaledBy(-1);
        if(a == 1 || a == 3) vert  = vert. ScaledBy(-1);
        Vector tp = horiz.Plus(vert).Minus(offset);

        // Project the point into our grid plane, normal to the screen
        // (not to the grid plane). If the plane is on edge then this is
        // impossible so don't try to draw the grid.
        bool parallel;
        Vector tpp = Vector::AtIntersectionOfPlaneAndLine(
                                        wn, wn.Dot(wp),
                                        tp, tp.Plus(n),
                                        &parallel);
        if(parallel) return;

        tpp = tpp.Minus(wp);
        double uu = tpp.Dot(wu),
               vv = tpp.Dot(wv);

        umin = min(uu, umin);
        umax = max(uu, umax);
        vmin = min(vv, vmin);
        vmax = max(vv, vmax);
    }

    int i, j, i0, i1, j0, j1;

    i0 = (int)(umin / g);
    i1 = (int)(umax / g);
    j0 = (int)(vmin / g);
    j1 = (int)(vmax / g);

    if(i0 > i1 || i1 - i0 > 400) return;
    if(j0 > j1 || j1 - j0 > 400) return;

    Canvas::Stroke stroke = {};
    stroke.layer  = Canvas::Layer::BACK;
    stroke.color  = Style::Color(Style::DATUM).WithAlpha(75);
    stroke.unit   = Canvas::Unit::PX;
    stroke.width  = 1.0f;
    Canvas::hStroke hcs = canvas->GetStroke(stroke);

    for(i = i0 + 1; i < i1; i++) {
        canvas->DrawLine(wp.Plus(wu.ScaledBy(i*g)).Plus(wv.ScaledBy(j0*g)),
                         wp.Plus(wu.ScaledBy(i*g)).Plus(wv.ScaledBy(j1*g)),
                         hcs);
    }
    for(j = j0 + 1; j < j1; j++) {
        canvas->DrawLine(wp.Plus(wu.ScaledBy(i0*g)).Plus(wv.ScaledBy(j*g)),
                         wp.Plus(wu.ScaledBy(i1*g)).Plus(wv.ScaledBy(j*g)),
                         hcs);
    }
}

void GraphicsWindow::DrawEntities(Canvas *canvas, bool persistent, Steady steady) {
    auto draw = [&](Entity &e) {
        if(persistent == (e.IsNormal() || e.IsWorkplane())) return;
        if(steady != Steady::ALL && (steady == Steady::ONLY) != SK.IsKept(e.group)) return;
        switch(SS.GW.drawOccludedAs) {
            case DrawOccludedAs::VISIBLE:
                e.Draw(Entity::DrawAs::OVERLAY, canvas);
                break;

            case DrawOccludedAs::STIPPLED:
                e.Draw(Entity::DrawAs::HIDDEN, canvas);
                /* fallthrough */
            case DrawOccludedAs::INVISIBLE:
                e.Draw(Entity::DrawAs::DEFAULT, canvas);
                break;
        }
    };

    // The entities of a group whose entities are kept are listed together;
    // so they're passed over all at once when they're not to be drawn, and
    // when just what's drawn as the view changes is, of them only the normals
    // and workplanes are gone through, as found once: so that at each frame
    // the rest of a large drawing isn't.
    struct Run {
        int start, end;
        const std::vector<int> *only;
    };
    static const std::vector<int> none;
    std::vector<Run> runs;
    for(auto it = viewDrawn.begin(); it != viewDrawn.end();) {
        if(SK.IsKept(hGroup{ it->first })) it++; else it = viewDrawn.erase(it);
    }
    if(steady == Steady::NOT || !persistent) {
        for(hGroup hg : SK.keptGroups) {
            Group *g = SK.group.FindByIdNoOops(hg);
            if(g == NULL) continue;
            Run run;
            ListedAt(hg, &run.start, &run.end);
            if(steady == Steady::NOT) {
                run.only = &none;
            } else {
                ViewDrawn *vd = &viewDrawn[hg.v];
                if(vd->madeFrom != g->madeFrom || vd->n != run.end - run.start) {
                    vd->madeFrom = g->madeFrom;
                    vd->n        = run.end - run.start;
                    vd->at.clear();
                    for(int i = run.start; i < run.end; i++) {
                        Entity &e = SK.entity[i];
                        if(e.IsNormal() || e.IsWorkplane()) vd->at.push_back(i - run.start);
                    }
                }
                run.only = &vd->at;
            }
            runs.push_back(run);
        }
        std::sort(runs.begin(), runs.end(),
                  [](const Run &a, const Run &b) { return a.start < b.start; });
    }

    size_t r = 0;
    for(int i = 0; i < SK.entity.n; i++) {
        if(r < runs.size() && i == runs[r].start) {
            for(int j : *runs[r].only) draw(SK.entity[i + j]);
            i = runs[r].end - 1;
            r++;
            continue;
        }
        draw(SK.entity[i]);
    }
}

void GraphicsWindow::DrawPersistent(Canvas *canvas, Steady steady) {
    // Just the steady entities, by themselves.
    if(steady == Steady::ONLY) {
        DrawEntities(canvas, /*persistent=*/true, steady);
        return;
    }

    // Draw the active group; this does stuff like the mesh and edges.
    SK.GetGroup(activeGroup)->Draw(canvas);

    // Now draw the entities that don't change with viewport.
    DrawEntities(canvas, /*persistent=*/true, steady);

    // Draw filled paths in all groups, when those filled paths were requested
    // specially by assigning a style with a fill color, or when the filled
    // paths are just being filled by default. This should go last, to make
    // the transparency work.
    for(hGroup hg : SK.groupOrder) {
        Group *g = SK.GetGroup(hg);
        if(!(g->IsVisible())) continue;
        g->DrawFilledPaths(canvas);
    }
}

// The group previewed as it moves between its poses: faintly, the lines and
// curves that move, at each step, and fainter still beyond the poses; and the
// paths of the points previewed, and through the blends. All of that is in
// the sketch's own coordinates, and so the same however it's viewed, and is
// cached: it changes only when the moves are walked again, not as S moves.
// But not the tick at each step of a path, which is sized on the screen.
// The colour of what editing a pose changes, in the preview.
static RgbaColor EditedColor() {
    return RgbaColor::FromFloat(1.0f, 0.2f, 1.0f);
}

// The colour of each body of the envelope, the first in gold, as the one of
// all; none of them the frames' cyan, the edited magenta, nor the red of what
// fails.
RgbaColor GraphicsWindow::BodyColor(int body) {
    static const RgbaColor colours[] = {
        RgbaColor::FromFloat(1.0f, 0.78f, 0.1f),  RgbaColor::FromFloat(0.4f, 1.0f, 0.4f),
        RgbaColor::FromFloat(0.75f, 0.55f, 1.0f), RgbaColor::FromFloat(1.0f, 0.5f, 0.15f),
        RgbaColor::FromFloat(1.0f, 0.65f, 0.8f),  RgbaColor::FromFloat(0.3f, 0.55f, 1.0f),
    };
    return colours[body % (int)(sizeof(colours) / sizeof(colours[0]))];
}

// While the envelope's shown, of each path previewed, which of its bodies the
// point is of, as an end of one of that body's lines or curves, so as to be
// drawn in its colour; or of the one envelope of all; or -1, of none. Told the
// preview, if that changes.
void GraphicsWindow::UpdatePreviewPathBodies() {
    std::vector<int> bodies;
    const auto &env = SS.poseEnvelope;
    if(env.shown) {
        SS.UpdatePoseEnvelope();
        const std::vector<hEntity> &points = SS.posePreview.points;
        bodies.assign(SS.posePreview.paths.size(), env.bodies > 0 ? 0 : -1);
        if(!env.bodyCurves.empty()) {
            std::map<uint32_t, int> bodyOf;
            for(size_t b = 0; b < env.bodyCurves.size(); b++) {
                for(hEntity he : env.bodyCurves[b]) {
                    Entity *e = SK.entity.FindByIdNoOops(he);
                    int n = e ? ConstraintBase::CurvePoints(e) : 0;
                    for(int k = 0; k < n; k++) bodyOf.emplace(e->point[k].v, (int)b);
                }
            }
            for(size_t i = 0; i < bodies.size(); i++) {
                auto it = (i < points.size()) ? bodyOf.find(points[i].v) : bodyOf.end();
                bodies[i] = (it != bodyOf.end()) ? it->second : -1;
            }
        }
    }
    if(bodies != previewPathBodies) {
        previewPathBodies = std::move(bodies);
        previewDirty = true;
    }
}

void GraphicsWindow::DrawPosePreview(Canvas *canvas, bool cached, PreviewPart part) {
    // Over the images and the other groups, as the paths below are, but under
    // the active group, so that the links that drive the moves show over it:
    // at the other groups' depth, but drawn after them; see Entity::Draw. The
    // frames first, the paths over them, and the blends over those.
    Canvas::Stroke strokeAnalyze = Style::Stroke(Style::ANALYZE);
    strokeAnalyze.layer = Canvas::Layer::NORMAL;
    // And while a pose is edited, the moves into and out of it a little bolder.
    const double editedWider = 0.75;

    if(cached && !SS.posePreview.frames.empty()) {
        Canvas::Stroke strokeFrame = Style::Stroke(Style::ANALYZE);
        strokeFrame.layer = Canvas::Layer::NORMAL;
        strokeFrame.zIndex = 3;
        strokeFrame.width = 1;
        // In the colour of its group, if it's been given one, as its paths
        // are drawn when it's not the active group; the first, the Analyze
        // style's.
        Group *previewed = SK.group.FindByIdNoOops(SS.posePreview.group);
        RgbaColor frameColor = (previewed && previewed->pathColor > 0)
                                   ? SolveSpaceUI::GroupPathColor(previewed->pathColor)
                                   : Style::Color(Style::ANALYZE);
        strokeFrame.color = frameColor.WithAlpha(70);
        Canvas::hStroke hcsFrame = canvas->GetStroke(strokeFrame);
        strokeFrame.color = frameColor.WithAlpha(30);
        Canvas::hStroke hcsFrameBeyond = canvas->GetStroke(strokeFrame);
        // And while a pose is edited, the moves into and out of it, which that
        // changes, in magenta.
        strokeFrame.width += editedWider;
        strokeFrame.color = EditedColor().WithAlpha(70);
        Canvas::hStroke hcsFrameEdited = canvas->GetStroke(strokeFrame);
        strokeFrame.color = EditedColor().WithAlpha(30);
        Canvas::hStroke hcsFrameEditedBeyond = canvas->GetStroke(strokeFrame);
        const std::vector<int> &flags = SS.posePreview.flags;
        for(size_t j = 0; j < SS.posePreview.frames.size() && j < flags.size(); j++) {
            if(flags[j] == SolveSpaceUI::POSE_SAMPLE_FAILED ||
               flags[j] == SolveSpaceUI::POSE_SAMPLE_SKIPPED) {
                continue;
            }
            bool beyond = (flags[j] == SolveSpaceUI::POSE_SAMPLE_EXTRAPOLATED),
                 edited = SS.PoseSampleEdited(j);
            if((part == PreviewPart::STILL && edited) || (part == PreviewPart::EDITED && !edited)) {
                continue;
            }
            Canvas::hStroke hcs = edited ? (beyond ? hcsFrameEditedBeyond : hcsFrameEdited)
                                         : (beyond ? hcsFrameBeyond : hcsFrame);
            for(const std::pair<Vector, Vector> &piece : SS.posePreview.frames[j]) {
                canvas->DrawLine(piece.first, piece.second, hcs);
            }
        }
    }

    // And the outline of all that the frames sweep through, if it's shown: in
    // front, bold round its outside, thinner round its holes. Not cached, since
    // in 3d it's of the plane of the screen; but found again only when the
    // frames change, or the view does: found as the preview's drawn, before
    // this. One of each body, each in its own colour.
    if(!cached && part != PreviewPart::STILL && SS.poseEnvelope.shown) {
        const auto &env = SS.poseEnvelope;
        for(size_t i = 0; i < env.loops.size(); i++) {
            const std::vector<Vector> &loop = env.loops[i];
            RgbaColor colour = BodyColor((i < env.body.size()) ? env.body[i] : 0);
            Canvas::hStroke hcs = env.hole[i] ? OverlayStroke(canvas, colour.WithAlpha(170), 1.5)
                                              : OverlayStroke(canvas, colour, 2.5);
            for(size_t k = 1; k < loop.size(); k++) canvas->DrawLine(loop[k - 1], loop[k], hcs);
        }
    }

    // And the paths previewed between the poses of a group: through each step,
    // with a tick at each, so that how fast a point moves along its path shows;
    // dashed beyond the poses, and in red where the sketch can't be solved.
    // While the envelope's shown, each in the colour of the body it's of, as
    // thinly as can be drawn.
    if(SS.posePreview.paths.empty()) return;
    Canvas::Stroke strokePath = strokeAnalyze;
    strokePath.zIndex = 3;
    Canvas::Stroke strokeEdited = strokePath;
    strokeEdited.color = EditedColor();
    strokeEdited.width += editedWider;
    Canvas::hStroke hcsEdited = canvas->GetStroke(strokeEdited);
    Canvas::Stroke strokeBeyond = strokePath;
    strokeBeyond.stipplePattern = StipplePattern::DASH;
    strokeBeyond.stippleScale = 4.0;
    auto pathStroke = [&](size_t i, bool beyond) {
        Canvas::Stroke stroke = beyond ? strokeBeyond : strokePath;
        if(i < previewPathBodies.size() && previewPathBodies[i] >= 0) {
            stroke.color = BodyColor(previewPathBodies[i]);
            stroke.width = 1;
        }
        return canvas->GetStroke(stroke);
    };
    const std::vector<int> &flags = SS.posePreview.flags;
    if(!cached) {
        // Which is all that's drawn as it's viewed: a cached canvas has no
        // camera to ask.
        const Camera &camera = canvas->GetCamera();
        Vector tu = camera.projRight.WithMagnitude(3 / camera.scale),
               tv = camera.projUp.WithMagnitude(3 / camera.scale);
        for(size_t i = 0; i < SS.posePreview.paths.size(); i++) {
            const std::vector<Vector> &path = SS.posePreview.paths[i];
            Canvas::hStroke hcsOwn = pathStroke(i, /*beyond=*/false);
            for(size_t j = 0; j < path.size() && j < flags.size(); j++) {
                if(flags[j] == SolveSpaceUI::POSE_SAMPLE_FAILED ||
                   flags[j] == SolveSpaceUI::POSE_SAMPLE_SKIPPED) {
                    continue;
                }
                Canvas::hStroke hcs = SS.PoseSampleEdited(j) ? hcsEdited : hcsOwn;
                canvas->DrawLine(path[j].Minus(tu), path[j].Plus(tu), hcs);
                canvas->DrawLine(path[j].Minus(tv), path[j].Plus(tv), hcs);
            }
        }
        return;
    }
    Canvas::Stroke strokeEditedBeyond = strokeBeyond;
    strokeEditedBeyond.color = EditedColor();
    strokeEditedBeyond.width += editedWider;
    Canvas::hStroke hcsEditedBeyond = canvas->GetStroke(strokeEditedBeyond);
    Canvas::Stroke strokeFailed = Style::Stroke(Style::DRAW_ERROR);
    strokeFailed.layer = Canvas::Layer::NORMAL;
    strokeFailed.zIndex = 3;
    Canvas::hStroke hcsFailed = canvas->GetStroke(strokeFailed);
    // And where the moves come near a singular position, as an arm reaching
    // straight out does, in orange.
    Canvas::Stroke strokeSingular = strokePath;
    strokeSingular.color = RgbaColor::FromFloat(1.0f, 0.55f, 0.0f);
    Canvas::hStroke hcsSingular = canvas->GetStroke(strokeSingular);
    for(size_t p = 0; p < SS.posePreview.paths.size(); p++) {
        const std::vector<Vector> &path = SS.posePreview.paths[p];
        Canvas::hStroke hcsPath = pathStroke(p, /*beyond=*/false),
                        hcsBeyond = pathStroke(p, /*beyond=*/true);
        // Each piece from the step before, or past those skipped, as while
        // dragging, from the last one walked.
        size_t last = 0;
        for(size_t j = 1; j < path.size() && j < flags.size(); j++) {
            if(flags[j] == SolveSpaceUI::POSE_SAMPLE_SKIPPED) continue;
            size_t i = last;
            last = j;
            if(flags[i] == SolveSpaceUI::POSE_SAMPLE_SKIPPED) continue;
            int a = flags[i], b = flags[j];
            bool edited = SS.PoseSampleEdited(i) && SS.PoseSampleEdited(j);
            // A piece that goes to or from a step of the moves being edited
            // changes with them.
            bool changes = SS.PoseSampleEdited(i) || SS.PoseSampleEdited(j);
            if((part == PreviewPart::STILL && changes) ||
               (part == PreviewPart::EDITED && !changes)) {
                continue;
            }
            Canvas::hStroke hcs = edited ? hcsEdited : hcsPath;
            if(a == SolveSpaceUI::POSE_SAMPLE_FAILED || b == SolveSpaceUI::POSE_SAMPLE_FAILED ||
               a == SolveSpaceUI::POSE_SAMPLE_MISMATCH || b == SolveSpaceUI::POSE_SAMPLE_MISMATCH ||
               a == SolveSpaceUI::POSE_SAMPLE_PAST_LIMIT ||
               b == SolveSpaceUI::POSE_SAMPLE_PAST_LIMIT) {
                hcs = hcsFailed;
            } else if(a == SolveSpaceUI::POSE_SAMPLE_NEAR_SINGULAR ||
                      b == SolveSpaceUI::POSE_SAMPLE_NEAR_SINGULAR) {
                hcs = hcsSingular;
            } else if(a == SolveSpaceUI::POSE_SAMPLE_EXTRAPOLATED ||
                      b == SolveSpaceUI::POSE_SAMPLE_EXTRAPOLATED) {
                hcs = edited ? hcsEditedBeyond : hcsBeyond;
            }
            canvas->DrawLine(path[i], path[j], hcs);
        }
    }
    // And where moves are blended, the path taken through the blend, cutting
    // the corner, bolder, in another colour.
    Canvas::Stroke strokeBlend = strokePath;
    strokeBlend.width += 2;
    strokeBlend.zIndex = 3;
    strokeBlend.color = RgbaColor::FromFloat(0.1f, 0.85f, 0.35f);
    Canvas::hStroke hcsBlend = canvas->GetStroke(strokeBlend);
    // Which are found again at every walk.
    if(part == PreviewPart::STILL) return;
    for(const std::vector<Vector> &path : SS.posePreview.blendPaths) {
        for(size_t j = 1; j < path.size(); j++) canvas->DrawLine(path[j - 1], path[j], hcsBlend);
    }
}

// The preview's two canvases, each drawn again only if it's changed; both if
// the moves being edited aren't those they were drawn with, as when another
// pose is edited, or none, while a walk is put off part way: or a move would
// be in both, or in neither.
void GraphicsWindow::RedrawPosePreview(BatchCanvas *still, BatchCanvas *edited) {
    std::vector<char> editedSteps(SS.posePreview.flags.size());
    for(size_t j = 0; j < editedSteps.size(); j++) editedSteps[j] = SS.PoseSampleEdited(j);
    if(editedSteps != previewEditedSteps) {
        previewDirty = true;
        previewEditedSteps = std::move(editedSteps);
    }
    if(!previewDirty && !previewEditedDirty) return;
    if(previewDirty) {
        still->Clear();
        DrawPosePreview(still, /*cached=*/true, PreviewPart::STILL);
        still->Finalize();
    }
    edited->Clear();
    DrawPosePreview(edited, /*cached=*/true, PreviewPart::EDITED);
    edited->Finalize();
    previewDirty = previewEditedDirty = false;
}

GraphicsWindow::Overlay *GraphicsWindow::FindOverlay(const std::string &name) {
    for(Overlay &o : overlays) {
        if(o.name == name) return &o;
    }
    return NULL;
}

// Made if there's none of that name yet, and shown; or what it draws changed.
void GraphicsWindow::SetOverlay(const std::string &name, std::vector<OverlayLine> lines,
                                std::vector<OverlayMark> marks) {
    Overlay *o = FindOverlay(name);
    if(!o) {
        overlays.emplace_back();
        o = &overlays.back();
        o->name = name;
        o->shown = true;
    }
    o->lines = std::move(lines);
    o->marks = std::move(marks);
    o->dirty = true;
    Invalidate();
}

void GraphicsWindow::ShowOverlay(const std::string &name, bool shown) {
    Overlay *o = FindOverlay(name);
    if(!o || o->shown == shown) return;
    o->shown = shown;
    Invalidate();
}

void GraphicsWindow::RemoveOverlay(const std::string &name) {
    for(size_t i = 0; i < overlays.size(); i++) {
        if(overlays[i].name != name) continue;
        overlays.erase(overlays.begin() + i);
        Invalidate();
        return;
    }
}

// In front of the path preview, and of everything but the dimensions.
static Canvas::hStroke OverlayStroke(Canvas *canvas, RgbaColor color, double width) {
    Canvas::Stroke stroke = {};
    stroke.layer = Canvas::Layer::FRONT;
    stroke.zIndex = 4;
    stroke.unit = Canvas::Unit::PX;
    stroke.width = width;
    stroke.color = color;
    return canvas->GetStroke(stroke);
}

static void DrawOverlayLines(Canvas *canvas, const GraphicsWindow::Overlay &o) {
    for(const GraphicsWindow::OverlayLine &line : o.lines) {
        Canvas::hStroke hcs = OverlayStroke(canvas, line.color, line.width);
        for(size_t j = 1; j < line.points.size(); j++) {
            canvas->DrawLine(line.points[j - 1], line.points[j], hcs);
        }
    }
}

// The lines, which are the same however they're viewed, so cached; and then,
// unless only the lines are wanted, the marks, which are sized on the screen.
void GraphicsWindow::DrawOverlays(Canvas *canvas, bool cached) {
    for(Overlay &o : overlays) {
        if(!o.shown) continue;
        if(cached || drawingOffscreen) {
            DrawOverlayLines(canvas, o);
            continue;
        }
        if(o.batch == NULL && this->canvas != NULL) {
            o.batch = this->canvas->CreateBatch();
            o.dirty = true;
        }
        if(o.batch != NULL) {
            if(o.dirty) {
                o.batch->Clear();
                DrawOverlayLines(&*o.batch, o);
                o.batch->Finalize();
                o.dirty = false;
            }
            o.batch->Draw();
        } else {
            DrawOverlayLines(canvas, o);
        }
        if(o.marks.empty()) continue;
        const Camera &camera = canvas->GetCamera();
        Vector tu = camera.projRight.Plus(camera.projUp).WithMagnitude(5 / camera.scale),
               tv = camera.projRight.Minus(camera.projUp).WithMagnitude(5 / camera.scale);
        for(const OverlayMark &mark : o.marks) {
            Canvas::hStroke hcs = OverlayStroke(canvas, mark.color, 2);
            canvas->DrawLine(mark.at.Minus(tu), mark.at.Plus(tu), hcs);
            canvas->DrawLine(mark.at.Minus(tv), mark.at.Plus(tv), hcs);
        }
    }
}

// The active group's pins, in pose mode: each where it holds its point, or
// its line's first, a needle up to a round head, and its pose's name by it;
// a line's, an arrow too, the way it's pinned to point; or for a point held
// on a line, a piece of that line. Those at another pose
// than the one the group's at, or being edited, faint; the one hovered, or
// dragged, bright; and those that last stopped a push, or with the group at
// their pose, aren't where they're pinned, red. Sized on the
// screen, so never cached.
void GraphicsWindow::DrawPosePins(Canvas *canvas) {
    Group *g = SK.group.FindByIdNoOops(activeGroup);
    if(!g || !g->PoseModeActive() || g->posePins.empty()) return;
    const Camera &camera = canvas->GetCamera();
    int here = g->PoseHere();
    const auto &blocked = SS.prodBlocked;
    int dragged = SS.pinDrag.active ? SS.pinDrag.pin : -1;
    Vector view = camera.projRight.Cross(camera.projUp);
    double h = Style::DefaultTextHeight() / camera.scale;
    for(size_t i = 0; i < g->posePins.size(); i++) {
        const Group::PosePin &pin = g->posePins[i];
        int pose;
        if(!PinShown(g, pin, &pose)) continue;
        const std::vector<int> &stopping = blocked.pins;
        bool same = here >= 0 && g->PoseRoot(here) == g->PoseRoot(pose),
             stops = (blocked.group == g->h &&
                      std::find(stopping.begin(), stopping.end(), (int)i) != stopping.end()) ||
                     (same && !SS.PinHeldNow(g, pin)),
             bright = (int)i == dragged || (int)i + 1 == hoveredPin;
        RgbaColor color = stops  ? Style::Color(Style::DRAW_ERROR) :
                          bright ? RgbaColor::FromFloat(1.0f, 1.0f, 0.35f)
                                 : RgbaColor::FromFloat(1.0f, 0.6f, 0.15f);
        if(!same && !bright && !stops) color = color.WithAlpha(90);
        Canvas::Stroke stroke = {};
        stroke.layer = Canvas::Layer::FRONT;
        stroke.zIndex = 5;
        stroke.unit = Canvas::Unit::PX;
        stroke.width = 2;
        stroke.color = color;
        Canvas::hStroke hcs = canvas->GetStroke(stroke);
        Vector head = PinHead(camera, pin.at);
        canvas->DrawLine(pin.at, head, hcs);
        const int SIDES = 10;
        double r = 4 / camera.scale;
        for(int j = 0; j < SIDES; j++) {
            double a = 2 * PI * j / SIDES, b = 2 * PI * (j + 1) / SIDES;
            Vector p = head.Plus(camera.projRight.ScaledBy(r * cos(a)))
                           .Plus(camera.projUp.ScaledBy(r * sin(a))),
                   q = head.Plus(camera.projRight.ScaledBy(r * cos(b)))
                           .Plus(camera.projUp.ScaledBy(r * sin(b)));
            canvas->DrawLine(p, q, hcs);
        }
        Vector text = head.Plus(camera.projRight.ScaledBy(7 / camera.scale))
                          .Minus(camera.projUp.ScaledBy(4 / camera.scale));
        canvas->DrawVectorText(g->PoseTitle(pose), h, text, camera.projRight, camera.projUp,
                               hcs);
        if(pin.dir.Magnitude() < 0.5) continue;
        // On a line, that line, a way each side of where it holds.
        if(pin.onLine) {
            Vector reach = pin.dir.WithMagnitude(60 / camera.scale);
            canvas->DrawLine(pin.at.Minus(reach), pin.at.Plus(reach), hcs);
            continue;
        }
        Vector dir = pin.dir.WithMagnitude(1), end = pin.at.Plus(dir.ScaledBy(28 / camera.scale));
        canvas->DrawLine(pin.at, end, hcs);
        Vector across = view.Cross(dir);
        if(across.Magnitude() < 0.2) continue;
        across = across.WithMagnitude(4 / camera.scale);
        Vector back = end.Minus(dir.ScaledBy(7 / camera.scale));
        canvas->DrawLine(end, back.Plus(across), hcs);
        canvas->DrawLine(end, back.Minus(across), hcs);
    }
}

// The uncertainty of what's tracked in the active group, as found where it is
// now: each point as ellipses holding 50, 90 and 99% of where it may be; each
// rigid body drawn where it'd be at 99%, each way it most likely goes, either
// side. A spread too small to see at this scale is drawn larger, saying so.
void GraphicsWindow::DrawUncertainty(Canvas *canvas) {
    const auto &u = SS.uncertainty;
    if(!u.current || (u.points.empty() && u.bodies.empty())) return;
    const Camera &camera = canvas->GetCamera();
    // Each way a body goes is a spread along a line, of its own.
    const double ALONG99 = SolveSpaceUI::UncertaintyRadius(1, 2);
    double biggest = 0;
    for(const auto &p : u.points) {
        if(p.axes > 0) {
            biggest = std::max(biggest, SolveSpaceUI::UncertaintyRadius(p.axes, 2) *
                                            p.axis[0].Magnitude());
        }
    }
    for(const auto &b : u.bodies) biggest = std::max(biggest, b.reach99);
    // As much larger as it takes for the largest to be seen, a round number
    // of times.
    double magnify = 1;
    const double SEEN_PX = 24;
    if(biggest > 0 && biggest * camera.scale < SEEN_PX) {
        double need = SEEN_PX / (biggest * camera.scale);
        double decade = pow(10, floor(log10(need)));
        for(double m : { 1.0, 2.0, 5.0, 10.0 }) {
            if(m * decade >= need) {
                magnify = m * decade;
                break;
            }
        }
    }
    std::string larger = (magnify > 1) ? ssprintf(", shown %gx", magnify) : std::string();
    RgbaColor blue = RgbaColor::FromFloat(0.35f, 0.75f, 1.0f);
    auto strokeOf = [&](uint8_t alpha, double width) {
        Canvas::Stroke stroke = {};
        stroke.layer = Canvas::Layer::FRONT;
        stroke.zIndex = 5;
        stroke.unit = Canvas::Unit::PX;
        stroke.width = width;
        stroke.color = blue.WithAlpha(alpha);
        return canvas->GetStroke(stroke);
    };
    double h = Style::DefaultTextHeight() / camera.scale;
    auto label = [&](const std::string &text, Vector at, Canvas::hStroke hcs) {
        Vector to = at.Plus(camera.projRight.ScaledBy(6 / camera.scale));
        canvas->DrawVectorText(text, h, to, camera.projRight, camera.projUp, hcs);
    };
    const int SIDES = 48;
    auto ellipse = [&](Vector c, Vector a, Vector b, Canvas::hStroke hcs) {
        for(int j = 0; j < SIDES; j++) {
            double s = 2 * PI * j / SIDES, t = 2 * PI * (j + 1) / SIDES;
            canvas->DrawLine(c.Plus(a.ScaledBy(cos(s))).Plus(b.ScaledBy(sin(s))),
                             c.Plus(a.ScaledBy(cos(t))).Plus(b.ScaledBy(sin(t))), hcs);
        }
    };
    const uint8_t ALPHA[3] = { 255, 170, 110 };
    for(const auto &p : u.points) {
        if(p.axes == 0) continue;
        for(int i = 0; i < 3; i++) {
            double k = SolveSpaceUI::UncertaintyRadius(p.axes, i) * magnify;
            Canvas::hStroke hcs = strokeOf(ALPHA[i], 1.5);
            Vector a = p.axis[0].ScaledBy(k);
            if(p.axes == 1) {
                canvas->DrawLine(p.at.Minus(a), p.at.Plus(a), hcs);
                continue;
            }
            Vector b = p.axis[1].ScaledBy(k);
            ellipse(p.at, a, b, hcs);
            if(p.axes >= 3) {
                Vector c = p.axis[2].ScaledBy(k);
                ellipse(p.at, a, c, hcs);
                ellipse(p.at, b, c, hcs);
            }
        }
        double k = SolveSpaceUI::UncertaintyRadius(p.axes, 2) * magnify;
        Vector edge = p.at.Plus(camera.projRight.ScaledBy(
            std::max(p.axis[0].Magnitude(), p.axes > 1 ? p.axis[1].Magnitude() : 0) * k));
        label("99%" + larger, edge, strokeOf(255, 1.5));
    }
    for(const auto &b : u.bodies) {
        Canvas::hStroke hcs = strokeOf(140, 1.0);
        for(const auto &m : b.modes) {
            for(double side : { -1.0, 1.0 }) {
                double k = side * ALONG99 * magnify;
                auto moved = [&](Vector p) {
                    return p.Plus(m.shift.Plus(m.turn.Cross(p.Minus(b.about))).ScaledBy(k));
                };
                for(const auto &e : b.edges) canvas->DrawLine(moved(e.first), moved(e.second), hcs);
            }
        }
        label("99%, each way" + larger, b.about, strokeOf(255, 1.5));
    }
}

// Of a closed polyline in a workplane, as far out as r, or in, for r less
// than none: round its corners going out, and where it turns in, the lines
// either side meeting. Of points on the plane through o across u and v.
static std::vector<Vector> OffsetLoop(const std::vector<Vector> &loop, Vector o, Vector u,
                                      Vector v, double r) {
    std::vector<Vector> offset;
    if(loop.size() < 2) return offset;
    // Closed round, as a contour is, its first point again last.
    SContour in = {}, out = {};
    for(const Vector &p : loop) {
        Vector d = p.Minus(o);
        in.AddPoint(Vector::From(d.Dot(u), d.Dot(v), 0));
    }
    in.AddPoint(in.l[0].p);
    // Whichever way it goes round, out as r is more than none: tried one
    // way, and if that's smaller, the other.
    const Vector z = Vector::From(0, 0, 1);
    double area = fabs(in.SignedAreaProjdToNormal(z));
    in.OffsetInto(&out, r);
    if((fabs(out.SignedAreaProjdToNormal(z)) < area) == (r > 0)) {
        out.l.Clear();
        in.OffsetInto(&out, -r);
    }
    for(const SPoint &p : out.l) {
        offset.push_back(o.Plus(u.ScaledBy(p.p.x)).Plus(v.ScaledBy(p.p.y)));
    }
    in.l.Clear();
    out.l.Clear();
    return offset;
}

void GraphicsWindow::DrawObstacles(Canvas *canvas) {
    // Which obstacles the active group's moves break, as it is now, or
    // along them, by the first of each one's lines and curves. Not one that's
    // being dragged, pushing the poses, which are walked as they were before
    // each step of the drag pushes them, so would show it broken, though it
    // can't be: where it can't push, it's put back where it could.
    std::vector<hEntity> broken;
    for(const Constraint &c : SK.constraint) {
        if(!c.IsObstacleRule() || c.group != activeGroup) continue;
        const std::vector<hConstraint> &pushing = SS.prodDrag.pr.prods;
        if(SS.prodDrag.active && std::find(pushing.begin(), pushing.end(), c.h) != pushing.end()) {
            continue;
        }
        bool b = c.overlapBroken;
        for(const std::vector<hConstraint> &past : SS.poseWalk.pastLimits) {
            b = b || std::find(past.begin(), past.end(), c.h) != past.end();
        }
        if(b) broken.push_back(c.entityB);
    }
    // Shaded as a filled loop of the sketch is, under its lines.
    Canvas::Fill fillOut = {}, fillArea = {};
    fillOut.layer = fillArea.layer = Canvas::Layer::NORMAL;
    fillOut.zIndex = fillArea.zIndex = 1;
    fillOut.color = Style::Color(Style::OBSTACLE).WithAlpha(45);
    fillArea.color = Style::Color(Style::WORK_AREA).WithAlpha(14);
    Canvas::hFill hcfOut = canvas->GetFill(fillOut), hcfArea = canvas->GetFill(fillArea);
    Canvas::hStroke hcsClearOut = OverlayStroke(canvas, Style::Color(Style::OBSTACLE).WithAlpha(110), 1),
                    hcsClearArea = OverlayStroke(canvas, Style::Color(Style::WORK_AREA).WithAlpha(110), 1),
                    hcsBroken = OverlayStroke(canvas, RgbaColor::FromFloat(1.0f, 0.15f, 0.15f), 3);
    // Of the sketch as it's made, found once, if there are any, for what each
    // obstacle's made of, which is found again only as that changes.
    uint64_t stamp = 0;
    for(const Request &r : SK.request) {
        if(!r.obstacle || !SS.CanBeObstacle(&r)) continue;
        hEntity he = r.h.entity(0);
        Entity *e = SK.entity.FindByIdNoOops(he);
        if(!e || !e->IsVisible()) continue;
        if(stamp == 0) stamp = SS.OverlapStructureStamp();
        // Each obstacle once, by the first of its lines and curves.
        std::vector<hEntity> shape = SS.ObstacleShapeOf(he, stamp);
        if(shape.empty() || shape[0] != he) continue;
        bool area = (r.obstacle == Request::WORK_AREA);
        SEdgeList el = {};
        for(hEntity h : shape) {
            Entity *c = SK.entity.FindByIdNoOops(h);
            if(!c) continue;
            for(const SEdge &se : c->GetOrGenerateEdges()->l) el.AddEdge(se.a, se.b);
        }
        if(std::find(broken.begin(), broken.end(), he) != broken.end()) {
            for(const SEdge &se : el.l) canvas->DrawLine(se.a, se.b, hcsBroken);
        }
        Entity *w = SK.entity.FindByIdNoOops(e->workplane);
        if(w && w->IsWorkplane()) {
            Vector o = w->WorkplaneGetOffset(), n = w->Normal()->NormalN(),
                   u = w->Normal()->NormalU(), v = w->Normal()->NormalV();
            SPolygon poly = {};
            SEdge errorAt = {};
            double clearance = max(0.0, r.obstacleClearance);
            if(el.AssemblePolygon(&poly, &errorAt) && !poly.l.IsEmpty()) {
                poly.normal = n;
                poly.FixContourDirections();
                canvas->DrawPolygon(poly, area ? hcfArea : hcfOut);
                for(const SContour &sc : poly.l) {
                    if(clearance <= LENGTH_EPS) break;
                    std::vector<Vector> loop;
                    for(int i = 0; i + 1 < sc.l.n; i++) loop.push_back(sc.l[i].p);
                    std::vector<Vector> off = OffsetLoop(loop, o, u, v, area ? -clearance : clearance);
                    for(size_t k = 1; k < off.size(); k++) {
                        canvas->DrawLine(off[k - 1], off[k], area ? hcsClearArea : hcsClearOut);
                    }
                }
            } else if(clearance > LENGTH_EPS && !area) {
                // A wall: round each of its lines and curves, both sides,
                // there and back.
                for(hEntity h : shape) {
                    Entity *c = SK.entity.FindByIdNoOops(h);
                    if(!c) continue;
                    std::vector<Vector> there;
                    for(const SEdge &se : c->GetOrGenerateEdges()->l) {
                        if(there.empty()) there.push_back(se.a);
                        there.push_back(se.b);
                    }
                    if(there.size() < 2) continue;
                    // Back again a hair to one side, so that it's a thin
                    // loop round, and never turns straight back on itself.
                    double hair = max(1e2 * LENGTH_EPS, 1e-3 * clearance);
                    std::vector<Vector> loop = there;
                    for(int i = (int)there.size() - 1; i >= 0; i--) {
                        Vector a = there[max(i - 1, 0)],
                               b = there[min(i + 1, (int)there.size() - 1)];
                        Vector side = n.Cross(b.Minus(a));
                        if(side.Magnitude() < 1e-12) continue;
                        loop.push_back(there[i].Plus(side.WithMagnitude(hair)));
                    }
                    std::vector<Vector> off = OffsetLoop(loop, o, u, v, clearance);
                    for(size_t k = 1; k < off.size(); k++) {
                        canvas->DrawLine(off[k - 1], off[k], hcsClearOut);
                    }
                }
            }
            poly.Clear();
        }
        el.Clear();
    }

    // And the push brush, waiting to push, round the mouse.
    if(pending.operation == Pending::COMMAND && pending.command == Command::PUSH_BRUSH &&
       pushBrush.radius > 0) {
        Vector at = PushBrushAt(currentMousePosition), u, v;
        Entity *w = SK.entity.FindByIdNoOops(ActiveWorkplane());
        if(LockedInWorkplane() && w && w->IsWorkplane()) {
            u = w->Normal()->NormalU();
            v = w->Normal()->NormalV();
        } else {
            u = projRight;
            v = projUp;
        }
        Canvas::hStroke hcs = OverlayStroke(canvas, Style::Color(Style::OBSTACLE), 2);
        const int n = 48;
        for(int i = 0; i < n; i++) {
            double a = 2 * PI * i / n, b = 2 * PI * (i + 1) / n;
            canvas->DrawLine(at.Plus(u.ScaledBy(pushBrush.radius * cos(a)))
                               .Plus(v.ScaledBy(pushBrush.radius * sin(a))),
                             at.Plus(u.ScaledBy(pushBrush.radius * cos(b)))
                               .Plus(v.ScaledBy(pushBrush.radius * sin(b))), hcs);
        }
    }
}

// How near everything that moves comes to each obstacle, if that's shown: of
// each obstacle, between the two places nearest along the moves, with how
// far, in red if closer than its clearance, orange if than its goal, green if
// kept to that; and thinly, where S is now. And of an obstacle hovered over or
// selected, just the body that comes nearest it, where it does; or of a body,
// its gap to each obstacle: shown so whether that's shown or not, with the
// body as it is there, if the moves are previewed.
void GraphicsWindow::DrawClearances(Canvas *canvas) {
    const auto &all = SS.ObstacleClearances();
    if(all.empty()) return;
    const Camera &camera = canvas->GetCamera();
    uint64_t stamp = SS.OverlapStructureStamp();
    // What's hovered over or selected: an obstacle, by any of its lines or
    // curves; or a body, by its lines and curves.
    std::vector<Selection> picked = { hover };
    for(Selection *s = selection.First(); s; s = selection.NextAfter(s)) picked.push_back(*s);
    auto obstaclePicked = [&](hEntity obstacle) {
        for(const Selection &s : picked) {
            if(!s.entity.v || s.body) continue;
            std::vector<hEntity> shape = SS.ObstacleShapeOf(s.entity, stamp);
            if(!shape.empty() && shape[0] == obstacle) return true;
        }
        return false;
    };
    // Of a body, as picked from the envelope, or by any of its lines and
    // curves, as a link hovered over.
    auto bodyPicked = [&](hEntity standIn) {
        for(const Selection &s : picked) {
            if(!s.entity.v) continue;
            Entity *e = SK.entity.FindByIdNoOops(s.entity);
            if(!s.body && (!e || e->obstacle || e->IsPoint())) continue;
            std::vector<hEntity> curves;
            if(s.entity == standIn) return true;
            if(SS.PoseBodyOf(s.entity, &curves) &&
               std::find(curves.begin(), curves.end(), standIn) != curves.end()) {
                return true;
            }
        }
        return false;
    };
    auto colourOf = [](const SolveSpaceUI::ObstacleClearance &oc, double gap) {
        const double tol = 1e2 * LENGTH_EPS;
        if(gap < oc.clearance - tol) return RgbaColor::FromFloat(1.0f, 0.15f, 0.15f);
        if(oc.goal > oc.clearance && gap < oc.goal - tol) return RgbaColor::FromFloat(1.0f, 0.6f, 0.1f);
        if(oc.goal > oc.clearance) return RgbaColor::FromFloat(0.3f, 1.0f, 0.4f);
        return RgbaColor::FromFloat(1.0f, 1.0f, 0.5f);
    };
    // A gap, with a tick across each end, and how far, by it.
    auto gapLine = [&](const SolveSpaceUI::ObstacleClearance &oc,
                       const SolveSpaceUI::ObstacleNear &near, double gap, RgbaColor colour,
                       double width, const std::string &more, bool below = false) {
        Vector a = near.at, b = near.to;
        if(!std::isfinite(a.x + a.y + a.z + b.x + b.y + b.z)) return;
        Canvas::hStroke hcs = OverlayStroke(canvas, colour, width);
        canvas->DrawLine(near.at, near.to, hcs);
        Vector along = near.to.Minus(near.at), n = camera.projRight.Cross(camera.projUp);
        Vector across = (along.Magnitude() > LENGTH_EPS)
                            ? along.Cross(n).WithMagnitude(5 / camera.scale)
                            : camera.projUp.WithMagnitude(5 / camera.scale);
        for(const Vector &end : { near.at, near.to }) {
            canvas->DrawLine(end.Minus(across), end.Plus(across), hcs);
        }
        std::string text = SS.ClearanceText(gap, /*bound=*/false, oc.area) + more;
        double h = Style::DefaultTextHeight() / camera.scale;
        // Above it, or below, as for a path's, which may be at the same place.
        Vector mid = near.at.Plus(near.to).ScaledBy(0.5)
                         .Plus(camera.projRight.ScaledBy(8 / camera.scale))
                         .Plus(camera.projUp.ScaledBy(below ? -(4 + 1.5 * Style::DefaultTextHeight()) / camera.scale
                                                            : 4 / camera.scale));
        canvas->DrawVectorText(text, h, mid, camera.projRight, camera.projUp, hcs);
    };
    // The body as it is at a step of the moves, as the preview has it.
    const auto &pv = SS.posePreview;
    auto ghost = [&](hEntity standIn, int k, RgbaColor colour) {
        if(pv.group != activeGroup) return;
        int j = k - pv.firstStep;
        if(j < 0 || j >= (int)pv.frames.size() || j >= (int)pv.curvePieces.size()) return;
        const std::vector<int> &counts = pv.curvePieces[j];
        if(counts.size() != pv.curves.size()) return;
        std::vector<hEntity> curves;
        if(!SS.PoseBodyOf(standIn, &curves)) curves = { standIn };
        Canvas::hStroke hcs = OverlayStroke(canvas, colour.WithAlpha(150), 2);
        size_t start = 0;
        for(size_t m = 0; m < counts.size(); m++) {
            size_t end = start + (size_t)counts[m];
            if(end > pv.frames[j].size()) return;
            if(std::find(curves.begin(), curves.end(), pv.curves[m]) != curves.end()) {
                for(size_t p = start; p < end; p++) {
                    canvas->DrawLine(pv.frames[j][p].first, pv.frames[j][p].second, hcs);
                }
            }
            start = end;
        }
    };
    Group *g = SK.group.FindByIdNoOops(activeGroup);
    int steps = g ? g->PoseSteps() : 0;
    auto when = [&](int k) {
        if(!g || k < 0 || steps <= 0) return std::string();
        return " at " + ssprintf("%.3g s", SS.PoseTimeAtS(activeGroup, (double)k / steps));
    };
    // The nearest places of two short lines.
    auto nearestOf = [](Vector a0, Vector a1, Vector b0, Vector b1, Vector *pa, Vector *pb) {
        Vector da = a1.Minus(a0), db = b1.Minus(b0), r = a0.Minus(b0);
        double aa = da.Dot(da), bb = db.Dot(db), ab = da.Dot(db), ar = da.Dot(r),
               br = db.Dot(r), s = 0, t = 0;
        double den = aa * bb - ab * ab;
        if(aa < 1e-30 && bb < 1e-30) {
            s = t = 0;
        } else if(aa < 1e-30) {
            t = max(0.0, min(1.0, br / bb));
        } else if(bb < 1e-30) {
            s = max(0.0, min(1.0, -ar / aa));
        } else {
            s = (den > 1e-30 * aa * bb) ? max(0.0, min(1.0, (ab * br - bb * ar) / den)) : 0;
            t = (ab * s + br) / bb;
            if(t < 0) {
                t = 0;
                s = max(0.0, min(1.0, -ar / aa));
            } else if(t > 1) {
                t = 1;
                s = max(0.0, min(1.0, (ab - ar) / aa));
            }
        }
        *pa = a0.Plus(da.ScaledBy(s));
        *pb = b0.Plus(db.ScaledBy(t));
    };
    // Of an obstacle picked, with the paths previewed, the nearest any of them
    // comes to it, within the poses, and when: in the paths' own colour.
    auto nearestPath = [&](const SolveSpaceUI::ObstacleClearance &oc) {
        if(pv.group != activeGroup || pv.paths.empty()) return;
        SEdgeList el = {};
        for(hEntity h : SS.ObstacleShapeOf(oc.obstacle, stamp)) {
            Entity *e = SK.entity.FindByIdNoOops(h);
            if(!e) continue;
            for(const SEdge &se : e->GetOrGenerateEdges()->l) el.AddEdge(se.a, se.b);
        }
        double best = VERY_POSITIVE;
        SolveSpaceUI::ObstacleNear at = {};
        int bestStep = -1;
        auto counts = [&](size_t j) {
            if(j >= pv.flags.size()) return false;
            int f = pv.flags[j];
            return f != SolveSpaceUI::POSE_SAMPLE_FAILED &&
                   f != SolveSpaceUI::POSE_SAMPLE_SKIPPED &&
                   f != SolveSpaceUI::POSE_SAMPLE_EXTRAPOLATED;
        };
        for(const std::vector<Vector> &path : pv.paths) {
            for(size_t j = 1; j < path.size(); j++) {
                if(!counts(j - 1) || !counts(j)) continue;
                for(const SEdge &se : el.l) {
                    Vector p, q;
                    nearestOf(path[j - 1], path[j], se.a, se.b, &p, &q);
                    double d = p.Minus(q).Magnitude();
                    if(d >= best) continue;
                    best = d;
                    at.at = p;
                    at.to = q;
                    bestStep = (int)j + pv.firstStep;
                }
            }
        }
        el.Clear();
        if(bestStep < 0) return;
        Canvas::Stroke s = Style::Stroke(Style::ANALYZE);
        gapLine(oc, at, best, s.color, 2,
                best < 1e2 * LENGTH_EPS ? " (a path crosses it)" : " to a path" + when(bestStep),
                /*below=*/true);
    };
    for(const SolveSpaceUI::ObstacleClearance &oc : all) {
        if(!oc.counts || oc.bodies.empty()) continue;
        // Of an obstacle picked, only what comes nearest it, where it does;
        // and the nearest path previewed.
        bool thisPicked = obstaclePicked(oc.obstacle);
        if(thisPicked) nearestPath(oc);
        for(size_t j = 0; j < oc.bodies.size(); j++) {
            const SolveSpaceUI::BodyClearance &b = oc.bodies[j];
            bool nearest = thisPicked && j == 0, ofBody = bodyPicked(b.standIn);
            bool shown = (SS.clearances.shown && j == 0) || nearest || ofBody;
            if(!shown) continue;
            bool emphasized = nearest || ofBody;
            if(std::isfinite(b.least) && !b.leastBound && b.leastNear.on.v) {
                RgbaColor colour = colourOf(oc, b.least);
                gapLine(oc, b.leastNear, b.least, colour, emphasized ? 3 : 2, when(b.leastAt));
                if(emphasized) ghost(b.standIn, b.leastAt, colour);
            }
            // And now, thinly, unless it's just as near; not of an obstacle
            // picked, which says only where it comes nearest.
            if(thisPicked && !ofBody) continue;
            if(std::isfinite(b.now) && !b.nowBound && b.nowNear.on.v &&
               !(std::isfinite(b.least) && fabs(b.now - b.least) < 1e2 * LENGTH_EPS)) {
                gapLine(oc, b.nowNear, b.now, colourOf(oc, b.now).WithAlpha(170), 1, " now");
            }
        }
    }
}

// How the steady entities look, as one number: which groups they're of, what
// those were made from, and how they're shown; and what else they're drawn
// by, as the active group, how lines out of sight and curves are drawn, and
// the styles they're drawn in. All that, the same, they'd be drawn the same,
// so a change to anything else (a selection cleared, a mesh shown) doesn't
// draw them again.
uint64_t GraphicsWindow::SteadyLook() {
    uint64_t look = 1469598103934665603ULL;
    auto mix = [&](uint64_t x) {
        look ^= x;
        look *= 1099511628211ULL;
    };
    auto mixDouble = [&](double v) {
        uint64_t x;
        memcpy(&x, &v, sizeof(x));
        mix(x);
    };
    mix(activeGroup.v);
    mix((uint64_t)drawOccludedAs);
    mix(showPoints);
    mix(showNormals);
    mix(showConstruction);
    mix(showWorkplanes);
    mixDouble(SS.ChordTolMm());
    for(Group &g : SK.group) {
        if(!g.entitiesKept) continue;
        mix(g.h.v);
        mix(g.madeFrom);
        mix(g.IsVisible());
        mix(g.showPoints);
        mix(g.showNormals);
        mix(g.showConstruction);
        mix(g.showWorkplanes);
        mix(g.color.ToPackedInt());
    }
    for(const Style &s : SK.style) {
        mix(s.h.v);
        mix(s.color.ToPackedInt());
        mixDouble(s.width);
        mix((uint64_t)s.widthAs);
        mix((uint64_t)s.stippleType);
        mixDouble(s.stippleScale);
        mix(s.visible);
        mix(s.zIndex);
        mixDouble(s.textHeight);
        mix((uint64_t)s.textHeightAs);
    }
    // And what's shown as moved, of a kept group being shaped into a pose.
    if(SS.poseTrail.group == activeGroup && SK.IsKept(activeGroup)) {
        mix(SS.poseTrail.moved.size());
        for(uint32_t v : SS.poseTrail.moved) mix(v);
    }
    return look;
}

void GraphicsWindow::Draw(Canvas *canvas) {
    const Camera &camera = canvas->GetCamera();

    // Nasty case when we're reloading the linked files; could be that
    // we get an error, so a dialog pops up, and a message loop starts, and
    // we have to get called to paint ourselves. If the sketch is screwed
    // up, then we could trigger an oops trying to draw.
    if(!SS.allConsistent) return;
    // The uncertainty found, shown only as the sketch is drawn here, and its
    // dimensions' labels drawn again if that's changed what they say.
    auto &u = SS.uncertainty;
    u.current = SS.UncertaintyShown();
    uint64_t labels = u.current ? u.key : 0;
    if(labels != u.labelsDrawn) {
        u.labelsDrawn = labels;
        persistentDirty = true;
    }
    struct NotAfter {
        ~NotAfter() { SS.uncertainty.current = false; }
    } notAfter;

    if(showSnapGrid) DrawSnapGrid(canvas);

    // Draw all the things that don't change when we rotate: the steady
    // entities by themselves, only as how they look changes; and the rest.
    if(persistentCanvas != NULL && steadyCanvas != NULL && !drawingOffscreen) {
        uint64_t look = SteadyLook();
        if(look != steadyDrawnAs) {
            steadyDrawnAs = look;
            steadyCanvas->Clear();
            DrawPersistent(&*steadyCanvas, Steady::ONLY);
            steadyCanvas->Finalize();
        }
        if(persistentDirty || entitiesDirty) {
            persistentDirty = false;
            entitiesDirty = false;

            persistentCanvas->Clear();
            DrawPersistent(&*persistentCanvas, Steady::NOT);
            persistentCanvas->Finalize();
        }

        steadyCanvas->Draw();
        persistentCanvas->Draw();
    } else {
        DrawPersistent(canvas);
    }

    // Draw the entities that do change with viewport.
    DrawEntities(canvas, /*persistent=*/false);

    // Draw the polygon errors.
    if(SS.checkClosedContour) {
        SK.GetGroup(activeGroup)->DrawPolyError(canvas);
    }

    // Draw the constraints
    for(Constraint &c : SK.constraint) {
        c.Draw(Constraint::DrawAs::DEFAULT, canvas);
    }

    // Draw areas
    if(SS.showContourAreas) {
        for(hGroup hg : SK.groupOrder) {
            Group *g = SK.GetGroup(hg);
            if(g->h != activeGroup) continue;
            if(!(g->IsVisible())) continue;
            g->DrawContourAreaLabels(canvas);
        }
    }

    // Draw the "pending" constraint, i.e. a constraint that would be
    // placed on a line that is almost horizontal or vertical.
    if(SS.GW.pending.operation == Pending::DRAGGING_NEW_LINE_POINT &&
            SS.GW.pending.hasSuggestion) {
        Constraint c = {};
        c.group = SS.GW.activeGroup;
        c.workplane = SS.GW.ActiveWorkplane();
        c.type = SS.GW.pending.suggestion;
        c.entityA = SS.GW.pending.request.entity(0);
        c.Draw(Constraint::DrawAs::DEFAULT, canvas);
    }

    Canvas::Stroke strokeAnalyze = Style::Stroke(Style::ANALYZE);
    strokeAnalyze.layer = Canvas::Layer::FRONT;
    Canvas::hStroke hcsAnalyze = canvas->GetStroke(strokeAnalyze);

    // Draw the traced path, if one exists
    SEdgeList tracedEdges = {};
    SS.traced.path.MakeEdgesInto(&tracedEdges);
    canvas->DrawEdges(tracedEdges, hcsAnalyze);
    tracedEdges.Clear();

    // The group previewed as it moves between its poses: what doesn't change
    // as S does, or as the view does, drawn once, till it does; and the rest.
    UpdatePreviewPathBodies();
    if(previewCanvas != NULL && previewEditedCanvas != NULL && !drawingOffscreen) {
        RedrawPosePreview(&*previewCanvas, &*previewEditedCanvas);
        previewCanvas->Draw();
        previewEditedCanvas->Draw();
    } else {
        DrawPosePreview(canvas, /*cached=*/true);
    }
    DrawPosePreview(canvas, /*cached=*/false);

    // And over that, what the motion tools found, and the pins; and the gap
    // between two sweeps at the mouse, with how much it is.
    DrawGroupPaths(canvas, /*cached=*/false);
    DrawOverlays(canvas, /*cached=*/false);
    DrawPosePins(canvas);
    DrawDimGrip(canvas);
    DrawUncertainty(canvas);
    // And the obstacles, as obstacles, and the push brush.
    DrawObstacles(canvas);
    DrawClearances(canvas);
    if(SS.sweepGap.hovering) {
        const auto &gap = SS.sweepGap;
        Canvas::Stroke stroke = {};
        stroke.layer = Canvas::Layer::FRONT;
        stroke.zIndex = 5;
        stroke.unit = Canvas::Unit::PX;
        stroke.width = 2;
        stroke.color = RgbaColor::FromFloat(1.0f, 1.0f, 0.3f);
        Canvas::hStroke hcs = canvas->GetStroke(stroke);
        canvas->DrawLine(gap.chordFrom, gap.chordTo, hcs);
        Vector along = gap.chordTo.Minus(gap.chordFrom), across;
        Vector n = camera.projRight.Cross(camera.projUp);
        across = (along.Magnitude() > LENGTH_EPS) ? along.Cross(n).WithMagnitude(6 / camera.scale)
                                                 : camera.projUp.WithMagnitude(6 / camera.scale);
        for(const Vector &end : { gap.chordFrom, gap.chordTo }) {
            canvas->DrawLine(end.Minus(across), end.Plus(across), hcs);
        }
        double h = Style::DefaultTextHeight() / camera.scale;
        std::string text = SS.MmToString(gap.chord, /*editable=*/true) + " " + SS.UnitName();
        Vector mid = gap.chordFrom.Plus(gap.chordTo).ScaledBy(0.5)
                         .Plus(camera.projRight.ScaledBy(10 / camera.scale))
                         .Plus(camera.projUp.ScaledBy(6 / camera.scale));
        canvas->DrawVectorText(text, h, mid, camera.projRight, camera.projUp, hcs);
    }

    // How the last fit of an image to the sketch went.
    DrawImageFit(canvas);

    Canvas::Stroke strokeError = Style::Stroke(Style::DRAW_ERROR);
    strokeError.layer = Canvas::Layer::FRONT;
    strokeError.width = 12;
    Canvas::hStroke hcsError = canvas->GetStroke(strokeError);

    // And the naked edges, if the user did Analyze -> Show Naked Edges.
    canvas->DrawEdges(SS.nakedEdges, hcsError);

    // Then redraw whatever the mouse is hovering over, highlighted.
    hover.Draw(/*isHovered=*/true, canvas);
    SK.GetGroup(activeGroup)->DrawMesh(Group::DrawMeshAs::HOVERED, canvas);

    // And finally draw the selection, same mechanism.
    for(Selection *s = selection.First(); s; s = selection.NextAfter(s)) {
        s->Draw(/*isHovered=*/false, canvas);
    }
    SK.GetGroup(activeGroup)->DrawMesh(Group::DrawMeshAs::SELECTED, canvas);

    Canvas::Stroke strokeDatum = Style::Stroke(Style::DATUM);
    strokeDatum.unit  = Canvas::Unit::PX;
    strokeDatum.layer = Canvas::Layer::FRONT;
    strokeDatum.width = 1;
    Canvas::hStroke hcsDatum = canvas->GetStroke(strokeDatum);

    // An extra line, used to indicate the origin when rotating within the
    // plane of the monitor.
    if(SS.extraLine.draw) {
        canvas->DrawLine(SS.extraLine.ptA, SS.extraLine.ptB, hcsDatum);
    }

    // In pose mode, say so, and where between the poses the group is, in the
    // top right corner: its dimensions aren't then theirs to change; or which
    // pose is being edited, when they are, and are recorded in it.
    // Not with a caption, which says what's shown instead.
    Group *active = SK.group.FindByIdNoOops(activeGroup);
    if(active && active->poseMode && caption.empty()) {
        std::string text;
        int k = active->PoseSegment(active->poseS);
        if(active->PoseEditing() >= 0) {
            int e = active->PoseEditing();
            std::string label = active->PoseLabel(e);
            text = ssprintf("POSE  editing %c%s%s", Group::PoseName(e),
                            label.empty() ? "" : " ", label.c_str());
            // And what's still free, which the drag moves, and which will be
            // dimensioned as the pose is taught.
            if(active->IsSolvedOkay() && active->solved.dof > 0) {
                text += ssprintf("  (%d free: dimensioned as it's taught)", active->solved.dof);
            }
        } else if(active->PoseNext()) {
            text = ssprintf("POSE  shaping %c, not taught yet",
                            Group::PoseName(active->PoseCount()));
            if(active->IsSolvedOkay() && active->solved.dof > 0) {
                text += ssprintf("  (%d free: dimensioned as it's taught)", active->solved.dof);
            }
        } else if(!active->PoseModeActive()) {
            text = "POSE  ERR: teach at least two poses";
        } else {
            text = ssprintf("POSE  S = %.3f  %s", active->poseS,
                            active->PoseMoveName(k).c_str());
        }
        double h = Style::DefaultTextHeight() / camera.scale;
        double w = VectorFont::Builtin()->GetWidth(h, text);
        Vector u = camera.projRight, v = camera.projUp;
        Vector corner = camera.offset.ScaledBy(-1)
            .Plus(u.ScaledBy(camera.width / 2 / camera.scale - w - 15 / camera.scale))
            .Plus(v.ScaledBy(camera.height / 2 / camera.scale - h - 15 / camera.scale));
        canvas->DrawVectorText(text, h, corner, u, v, hcsDatum);
    }
    // A freedom being shaken, which of them, and what it moves; beneath that.
    if(SS.freedomShake.shaking && SS.freedomShake.group == activeGroup && active) {
        const auto &shake = SS.freedomShake;
        int n = (int)shake.freedoms.size();
        std::string text = (shake.shown >= 0)
            ? ssprintf("FREEDOM  %d of %d  moves %s", shake.shown + 1, n,
                       shake.freedoms[shake.shown].moves.c_str())
            : ssprintf("FREEDOMS  %d", n);
        if(shake.driveSet >= 0) {
            text += "  as " + active->DriveSetName(shake.driveSet) + " would leave it";
        }
        double h = Style::DefaultTextHeight() / camera.scale;
        double w = VectorFont::Builtin()->GetWidth(h, text);
        double below = active->poseMode ? 2.2 * h : 0;
        Vector u = camera.projRight, v = camera.projUp;
        Vector corner = camera.offset.ScaledBy(-1)
            .Plus(u.ScaledBy(camera.width / 2 / camera.scale - w - 15 / camera.scale))
            .Plus(v.ScaledBy(camera.height / 2 / camera.scale - h - below - 15 / camera.scale));
        canvas->DrawVectorText(text, h, corner, u, v, hcsDatum);
    }

    // What an image is of, line by line, down from the top left corner, on a
    // panel of the background, to be read over the sketch.
    if(!caption.empty()) {
        double h = Style::DefaultTextHeight() / camera.scale, px = 1 / camera.scale;
        double w = 0;
        for(const std::string &line : caption) {
            w = std::max(w, VectorFont::Builtin()->GetWidth(h, line));
        }
        Vector u = camera.projRight, v = camera.projUp;
        Vector topLeft = camera.offset.ScaledBy(-1)
            .Minus(u.ScaledBy(camera.width / 2 / camera.scale))
            .Plus(v.ScaledBy(camera.height / 2 / camera.scale));
        double down = 1.6 * h * caption.size() + 12 * px;
        Vector a = topLeft.Plus(u.ScaledBy(8 * px)).Minus(v.ScaledBy(8 * px)),
               b = a.Plus(u.ScaledBy(w + 14 * px)),
               c = b.Minus(v.ScaledBy(down)),
               d = a.Minus(v.ScaledBy(down));
        Canvas::Fill panel = {};
        panel.layer  = Canvas::Layer::FRONT;
        panel.zIndex = 5;
        panel.color  = SS.backgroundColor.WithAlpha(215);
        canvas->DrawQuad(a, b, c, d, canvas->GetFill(panel));
        Canvas::Stroke text = strokeDatum;
        text.zIndex = 6;
        Canvas::hStroke hcsText = canvas->GetStroke(text);
        Vector corner = topLeft.Plus(u.ScaledBy(15 * px)).Minus(v.ScaledBy(h + 15 * px));
        for(const std::string &line : caption) {
            canvas->DrawVectorText(line, h, corner, u, v, hcsText);
            corner = corner.Minus(v.ScaledBy(1.6 * h));
        }
    }

    if(SS.centerOfMass.draw && !SS.centerOfMass.dirty) {
        Vector p = SS.centerOfMass.position;
        Vector u = camera.projRight;
        Vector v = camera.projUp;

        const double size = 10.0;
        const int subdiv = 16;
        double h = Style::DefaultTextHeight() / camera.scale;
        std::string s =
            SS.MmToStringSI(p.x) + ", " +
            SS.MmToStringSI(p.y) + ", " +
            SS.MmToStringSI(p.z);
        canvas->DrawVectorText(s.c_str(), h,
                               p.Plus(u.ScaledBy((size + 5.0)/scale)).Minus(v.ScaledBy(h / 2.0)),
                               u, v, hcsDatum);
        u = u.WithMagnitude(size / scale);
        v = v.WithMagnitude(size / scale);

        canvas->DrawLine(p.Minus(u), p.Plus(u), hcsDatum);
        canvas->DrawLine(p.Minus(v), p.Plus(v), hcsDatum);
        Vector prev;
        for(int i = 0; i <= subdiv; i++) {
            double a = (double)i / subdiv * 2.0 * PI;
            Vector point = p.Plus(u.ScaledBy(cos(a))).Plus(v.ScaledBy(sin(a)));
            if(i > 0) {
                canvas->DrawLine(point, prev, hcsDatum);
            }
            prev = point;
        }
    }

    // A note to indicate the origin in the just-exported file.
    if(SS.justExportedInfo.draw) {
        Vector p, u, v;
        if(SS.justExportedInfo.showOrigin) {
            p = SS.justExportedInfo.pt,
            u = SS.justExportedInfo.u,
            v = SS.justExportedInfo.v;
        } else {
            p = camera.offset.ScaledBy(-1);
            u = camera.projRight;
            v = camera.projUp;
        }
        canvas->DrawVectorText("previewing exported geometry; press Esc to return",
                              Style::DefaultTextHeight() / camera.scale,
                              p.Plus(u.ScaledBy(10/scale)).Plus(v.ScaledBy(10/scale)), u, v,
                              hcsDatum);

        if(SS.justExportedInfo.showOrigin) {
            Vector um = p.Plus(u.WithMagnitude(-15/scale)),
                   up = p.Plus(u.WithMagnitude(30/scale)),
                   vm = p.Plus(v.WithMagnitude(-15/scale)),
                   vp = p.Plus(v.WithMagnitude(30/scale));
            canvas->DrawLine(um, up, hcsDatum);
            canvas->DrawLine(vm, vp, hcsDatum);
            canvas->DrawVectorText("(x, y) = (0, 0) for file just exported",
                                  Style::DefaultTextHeight() / camera.scale,
                                  p.Plus(u.ScaledBy(40/scale)).Plus(
                                         v.ScaledBy(-(Style::DefaultTextHeight())/scale)), u, v,
                                  hcsDatum);
        }
    }
}

// A line of status as wide as will go in the pixels, with an ellipsis for what
// doesn't; and how wide that is.
static int StatusFit(BitmapFont *font, std::string *line, int avail) {
    int used = 0, usedAtDots = 0;
    size_t atDots = 0;
    ReadUTF8 chars(*line);
    for(utf8_iterator it = chars.begin(); it != chars.end(); ++it) {
        size_t at = (size_t)(it.ptr() - line->c_str());
        if(used + 3 * 8 <= avail) {
            atDots = at;
            usedAtDots = used;
        }
        used += (int)font->GetWidth(*it) * 8;
        if(used > avail) {
            // Cut where the last of it that left room for the dots began.
            line->resize(atDots);
            *line += "...";
            return usedAtDots + 3 * 8;
        }
    }
    return used;
}

void GraphicsWindow::Paint() {
    ssassert(window != NULL && canvas != NULL,
             "Cannot paint without window and canvas");

    havePainted = true;

    Camera   camera   = GetCamera();
    Lighting lighting = GetLighting();

    if(!SS.ActiveGroupsOkay()) {
        // Draw a different background whenever we're having solve problems.
        RgbaColor bgColor = Style::Color(Style::DRAW_ERROR);
        bgColor = RgbaColor::FromFloat(0.4f*bgColor.redF(),
                                       0.4f*bgColor.greenF(),
                                       0.4f*bgColor.blueF());
        lighting.backgroundColor = bgColor;
        // And show the text window, which has info to debug it
        ForceTextWindowShown();
    }

    canvas->SetLighting(lighting);
    canvas->SetCamera(camera);
    canvas->StartFrame();

    // Draw the 3d objects.
    Draw(canvas.get());
    canvas->FlushFrame();

    // Draw the 2d UI overlay.
    camera.LoadIdentity();
    camera.offset.x = -(double)camera.width  / 2.0;
    camera.offset.y = -(double)camera.height / 2.0;
    canvas->SetCamera(camera);

    UiCanvas uiCanvas = {};
    uiCanvas.canvas = canvas;

    // If a marquee selection is in progress, then draw the selection
    // rectangle, as an outline and a transparent fill.
    if(pending.operation == Pending::DRAGGING_MARQUEE) {
        Point2d begin = ProjectPoint(orig.marqueePoint);
        uiCanvas.DrawRect((int)orig.mouse.x + (int)camera.width / 2,
                          (int)begin.x + (int)camera.width / 2,
                          (int)orig.mouse.y + (int)camera.height / 2,
                          (int)begin.y + (int)camera.height / 2,
                          /*fillColor=*/Style::Color(Style::HOVERED).WithAlpha(25),
                          /*outlineColor=*/Style::Color(Style::HOVERED));
    }

    // If we've had a screenshot requested, take it now, before the UI is overlaid.
    if(!SS.screenshotFile.IsEmpty()) {
        FILE *f = OpenFile(SS.screenshotFile, "wb");
        if(!f || !canvas->ReadFrame()->WritePng(f, /*flip=*/true)) {
            Error("Couldn't write to '%s'", SS.screenshotFile.raw.c_str());
        }
        if(f) fclose(f);
        SS.screenshotFile.Clear();
    }

    // And the toolbar.
    if(SS.showToolbar) {
        canvas->SetCamera(camera);
        ToolbarDraw(&uiCanvas);
    }

    // And finally how far a long job has got, along the foot of the sketch:
    // a bar, and over it what it's doing, cut short to fit.
    if(SS.progress.shown) {
        int w = (int)camera.width;
        int boxW = std::max(160, std::min(w - 40, 720));
        int left = (w - boxW) / 2, right = left + boxW, bottom = 20, top = bottom + 56;
        uiCanvas.DrawRect(left, right, top, bottom, /*fillColor=*/{ 30, 30, 30, 235 },
                          /*outlineColor=*/{ 110, 110, 110, 255 }, 10);
        int barL = left + 12, barR = right - 12, barB = bottom + 12, barT = barB + 10;
        uiCanvas.DrawRect(barL, barR, barT, barB, /*fillColor=*/{ 70, 70, 70, 255 },
                          /*outlineColor=*/{}, 11);
        int filled = barL + (int)((barR - barL) * SS.progress.done);
        if(filled > barL) {
            uiCanvas.DrawRect(barL, filled, barT, barB, /*fillColor=*/{ 70, 160, 255, 255 },
                              /*outlineColor=*/{}, 12);
        }
        std::string text = ssprintf("%3d%%  ", (int)(SS.progress.done * 100 + 0.5)) +
                           SS.progress.what;
        size_t fits = (size_t)std::max(4, (barR - barL) / 8);
        if(text.size() > fits) text = text.substr(0, fits - 3) + "...";
        uiCanvas.DrawBitmapText(text, barL, barT + 8, /*color=*/{ 240, 240, 240, 255 }, 12);
    }

    // What the program's up to, at the lower left, clear of the toolbar. It's drawn only here, so it's in
    // no export, nor in the images made of the sketch.
    std::vector<std::string> lines = SS.StatusShown();
    if(!lines.empty()) {
        BitmapFont *font = canvas->GetBitmapFont();
        int left = SS.showToolbar ? 70 : 8, right = (int)camera.width - 8;
        int avail = right - left - 12;
        if(avail >= 8 * 8) {
            int widest = 0;
            for(std::string &line : lines) {
                int used = StatusFit(font, &line, avail);
                widest = std::max(widest, used);
            }
            int n = (int)lines.size();
            // Over the progress box, when that's up, and not beside it.
            int bottom = SS.progress.shown ? 80 : 4, top = bottom + 8 + 16 * n;
            uiCanvas.DrawRect(left, left + widest + 12, top, bottom,
                              /*fillColor=*/{ 30, 30, 30, 235 },
                              /*outlineColor=*/{ 110, 110, 110, 255 }, 10);
            for(int k = 0; k < n; k++) {
                uiCanvas.DrawBitmapText(lines[k], left + 6, bottom + 4 + 16 * (n - 1 - k),
                                        /*color=*/{ 240, 240, 240, 255 }, 12);
            }
        }
    }

    canvas->FlushFrame();
    canvas->FinishFrame();
    canvas->Clear();
}

void GraphicsWindow::Invalidate(bool clearPersistent) {
    if(window) {
        if(clearPersistent) {
            persistentDirty = true;
        }
        window->Invalidate();
    }
}

} // namespace SolveSpace
