//-----------------------------------------------------------------------------
// Fitting an image to the sketch over it, in the sketch: which of the
// sketch's lines and curves to fit it to, moving the image to where the fit
// puts it, locking it there, placing it by two pairs of points, and showing
// how the fit went.
//-----------------------------------------------------------------------------
#include "solvespace.h"
#include "actions.h"

namespace SolveSpace {

static void ImagePlane(const Entity *image, Vector *o, Vector *u, Vector *v) {
    Entity *wp = SK.GetEntity(image->workplane);
    *o = wp->WorkplaneGetOffset();
    *u = wp->Normal()->NormalU();
    *v = wp->Normal()->NormalV();
}

Point2d InImagePlane(const Entity *image, Vector p) {
    Vector o, u, v;
    ImagePlane(image, &o, &u, &v);
    return p.Minus(o).Project2d(u, v);
}

Vector FromImagePlane(const Entity *image, Point2d p) {
    Vector o, u, v;
    ImagePlane(image, &o, &u, &v);
    return o.Plus(u.ScaledBy(p.x)).Plus(v.ScaledBy(p.y));
}

static std::shared_ptr<Pixmap> PixmapOf(const Entity *image) {
    auto it = SS.images.find(image->file);
    return (it == SS.images.end()) ? nullptr : it->second;
}

// The image's size in pixels; when its file isn't loaded, a size with the
// right shape.
static void SizeOf(const Entity *image, double *w, double *h) {
    std::shared_ptr<Pixmap> pm = PixmapOf(image);
    if(pm) {
        *w = (double)pm->width;
        *h = (double)pm->height;
    } else {
        *w = 1000;
        *h = 1000/((image->aspectRatio > 0) ? image->aspectRatio : 1);
    }
}

// Its first point is the top left corner of the image, its second the bottom
// left, its third the bottom right, and its fourth the top right.
ImagePlace ImagePlaceOf(const Entity *image) {
    double w, h;
    SizeOf(image, &w, &h);
    Point2d p0 = InImagePlane(image, SK.GetEntity(image->point[0])->PointGetNum());
    Point2d p3 = InImagePlane(image, SK.GetEntity(image->point[3])->PointGetNum());
    ImagePlace pl = {};
    pl.a  = (p3.x - p0.x)/w;
    pl.b  = (p3.y - p0.y)/w;
    pl.tx = p0.x;
    pl.ty = p0.y;
    return pl;
}

void PlaceImage(const Entity *image, const ImagePlace &pl) {
    double w, h;
    SizeOf(image, &w, &h);
    Point2d corners[4] = { Point2d::From(0, 0), Point2d::From(0, h),
                           Point2d::From(w, h), Point2d::From(w, 0) };
    for(int i = 0; i < 4; i++) {
        SK.GetEntity(image->point[i])->PointForceTo(FromImagePlane(image, pl.At(corners[i])));
    }
}

// A line, circle or arc of the sketch, as a feature in the image's plane;
// false if it's something else, or not in that plane.
static bool FeatureOf(const Entity *image, const Entity *e, ImageFitFeature *f) {
    Vector o, u, v;
    ImagePlane(image, &o, &u, &v);
    Vector n = u.Cross(v);
    // How far out of the image's plane still counts as in it.
    double size = SK.GetEntity(image->point[0])->PointGetNum().Minus(
                  SK.GetEntity(image->point[2])->PointGetNum()).Magnitude();
    double tolerance = std::max(LENGTH_EPS, 1e-6*size);
    auto inPlane = [&](hEntity point) {
        return fabs(SK.GetEntity(point)->PointGetNum().Minus(o).Dot(n)) < tolerance;
    };
    auto at = [&](hEntity point) {
        return InImagePlane(image, SK.GetEntity(point)->PointGetNum());
    };

    *f = {};
    f->entity = e->h;
    switch(e->type) {
        case Entity::Type::LINE_SEGMENT:
            if(!inPlane(e->point[0]) || !inPlane(e->point[1])) return false;
            f->kind = ImageFitFeature::Kind::LINE;
            f->a = at(e->point[0]);
            f->b = at(e->point[1]);
            return true;

        case Entity::Type::CIRCLE:
        case Entity::Type::ARC_OF_CIRCLE: {
            double along = e->Normal()->NormalN().Dot(n);
            if(fabs(along) < 1 - 1e-6 || !inPlane(e->point[0])) return false;
            f->center = at(e->point[0]);
            if(e->type == Entity::Type::CIRCLE) {
                f->kind   = ImageFitFeature::Kind::CIRCLE;
                f->radius = e->CircleGetRadiusNum();
            } else {
                // Anticlockwise about its own normal; so, seen from the
                // other side, from its end round to its start.
                double ta, tb, dtheta;
                e->ArcGetAngles(&ta, &tb, &dtheta);
                hEntity from = (along > 0) ? e->point[1] : e->point[2];
                Point2d d = at(from).Minus(f->center);
                f->kind   = ImageFitFeature::Kind::ARC;
                f->radius = d.Magnitude();
                f->from   = atan2(d.y, d.x);
                f->sweep  = dtheta;
            }
            return true;
        }

        default:
            return false;
    }
}

std::vector<ImageFitFeature> ImageFitFeaturesFor(const Entity *image,
                                                 const std::vector<hEntity> &chosen) {
    std::vector<ImageFitFeature> features;
    auto consider = [&](const Entity *e) {
        ImageFitFeature f;
        if(FeatureOf(image, e, &f)) features.push_back(f);
    };

    if(!chosen.empty()) {
        for(hEntity he : chosen) {
            Entity *e = SK.entity.FindByIdNoOops(he);
            if(e) consider(e);
        }
        return features;
    }
    Group *active = SK.GetGroup(SS.GW.activeGroup);
    for(const Entity &e : SK.entity) {
        if(!e.h.isFromRequest() || e.construction || !e.IsVisible()) continue;
        if(SK.GetGroup(e.group)->order > active->order) continue;
        consider(&e);
    }
    return features;
}

// The image last fitted, if it's still there.
static Entity *FittedImage() {
    Entity *e = SK.entity.FindByIdNoOops(SS.imageFit.image);
    return (e && e->type == Entity::Type::IMAGE) ? e : NULL;
}

static bool IsImagePoint(const Entity *image, hEntity he) {
    for(int i = 0; i < 4; i++) {
        if(image->point[i] == he) return true;
    }
    return false;
}

static bool IsImageLock(const Entity *image, const Constraint &c) {
    return c.type == Constraint::Type::WHERE_DRAGGED && IsImagePoint(image, c.ptA);
}

bool SolveSpaceUI::FittedImageLocked() {
    Entity *image = FittedImage();
    if(!image) return false;
    for(const Constraint &c : SK.constraint) {
        if(IsImageLock(image, c)) return true;
    }
    return false;
}

void SolveSpaceUI::LockFittedImage(bool lock) {
    Entity *image = FittedImage();
    if(!image || lock == FittedImageLocked()) return;
    UndoRemember();
    if(lock) {
        // Its first two points are all that's free about it.
        for(int i = 0; i < 2; i++) {
            Constraint c = {};
            c.group     = image->group;
            c.workplane = image->workplane;
            c.type      = Constraint::Type::WHERE_DRAGGED;
            c.ptA       = image->point[i];
            Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
        }
    } else {
        SK.constraint.ClearTags();
        for(Constraint &c : SK.constraint) {
            if(IsImageLock(image, c)) c.tag = 1;
        }
        SK.constraint.RemoveTagged();
        GW.hover.Clear();
    }
    MarkGroupDirty(image->group);
    ScheduleShowTW();
    GW.Invalidate();
}

bool SolveSpaceUI::FitImageToSketch(hEntity himage, const std::vector<hEntity> &chosen,
                                    const ImagePlace *start) {
    Entity *image = SK.entity.FindByIdNoOops(himage);
    if(!image || image->type != Entity::Type::IMAGE) return false;
    std::shared_ptr<Pixmap> pm = PixmapOf(image);
    if(!pm) {
        Error(_("The image's file isn't loaded, so there's nothing in it to fit to."));
        return false;
    }
    std::vector<ImageFitFeature> features = ImageFitFeaturesFor(image, chosen);
    if(features.empty()) {
        Error(_("There are no lines, circles or arcs in the image's plane to fit it to."));
        return false;
    }

    ImagePlace from = start ? *start : ImagePlaceOf(image);
    imageFit.image    = himage;
    imageFit.chosen   = chosen;
    imageFit.features = features;
    imageFit.keptTurn = !fitImageRotates;
    imageFit.result   = FitImage(pm, features, from, /*keepTurn=*/!fitImageRotates);
    imageFit.freed    = 0;
    imageFit.byPoints = (start != NULL);

    // Placed by points, it goes there even if the fit can't improve on it.
    if(imageFit.result.ok || start) {
        UndoRemember();
        // Whatever else held the image where it was would pull it back; a
        // lock where dragged holds it wherever it's put, so that can stay.
        SK.constraint.ClearTags();
        for(Constraint &c : SK.constraint) {
            if(IsImageLock(image, c)) continue;
            if(IsImagePoint(image, c.ptA) || IsImagePoint(image, c.ptB) ||
               c.entityA == himage || c.entityB == himage ||
               c.entityC == himage || c.entityD == himage) {
                c.tag = 1;
                imageFit.freed++;
            }
        }
        SK.constraint.RemoveTagged();
        GW.hover.Clear();

        PlaceImage(image, imageFit.result.ok ? imageFit.result.place : from);
        MarkGroupDirty(image->group);
    }

    TW.GoToScreen(TextWindow::Screen::IMAGE_FIT);
    GW.ForceTextWindowShown();
    ScheduleShowTW();
    GW.Invalidate();
    return imageFit.result.ok;
}

void SolveSpaceUI::StartImageFitPicking() {
    if(!FittedImage()) return;
    imageFit.picked.clear();
    GW.ClearPending();
    GW.pending.operation   = GraphicsWindow::Pending::COMMAND;
    GW.pending.command     = Command::IMAGE_FIT_PICK;
    GW.pending.description = _("click a point of the sketch, then the same spot on the image");
    ScheduleShowTW();
    GW.Invalidate();
}

void SolveSpaceUI::PickImageFitPoint(Vector v, hEntity hovered) {
    Entity *image = FittedImage();
    if(!image) {
        GW.ClearPending();
        return;
    }
    // On the sketch, a point or the center of a circle when there's one under
    // the mouse; on the image, just where it's clicked.
    Vector at = v;
    Entity *e = SK.entity.FindByIdNoOops(hovered);
    if(imageFit.picked.size() % 2 == 0 && e) {
        if(e->IsPoint()) {
            at = e->PointGetNum();
        } else if(e->type == Entity::Type::CIRCLE || e->type == Entity::Type::ARC_OF_CIRCLE) {
            at = SK.GetEntity(e->point[0])->PointGetNum();
        }
    }
    imageFit.picked.push_back(InImagePlane(image, at));

    switch(imageFit.picked.size()) {
        case 1:
        case 3:
            GW.pending.description = _("now click the same spot on the image");
            break;

        case 2:
            GW.pending.description =
                _("click a second point of the sketch, far from the first");
            break;

        default: {
            const std::vector<Point2d> &p = imageFit.picked;
            ImagePlace now = ImagePlaceOf(image);
            Point2d q1 = now.PixelOf(p[1]), q2 = now.PixelOf(p[3]);
            GW.ClearPending();
            if(q1.DistanceTo(q2) < 5 || p[0].DistanceTo(p[2]) < LENGTH_EPS) {
                Error(_("Those points are too close together to place the image by; "
                        "pick two that are farther apart."));
                break;
            }
            // Turned to match, or as it is, only moved and scaled.
            ImagePlace by = fitImageRotates ? ImagePlace::Through(q1, p[0], q2, p[2])
                                            : ImagePlace::ThroughTurnedAs(q1, p[0], q2, p[2], now);
            FitImageToSketch(imageFit.image, imageFit.chosen, &by);
            break;
        }
    }
    ScheduleShowTW();
    GW.Invalidate();
}

//-----------------------------------------------------------------------------
// Snapping what's drawn over an image onto the image's own lines, circles and
// arcs, as each is drawn.
//-----------------------------------------------------------------------------

void SolveSpaceUI::StartImageSnap() {
    imageSnap.before = 0;
    for(const Request &r : SK.request) imageSnap.before = std::max(imageSnap.before, r.h.v);
    imageSnap.lines.clear();
}

// The image that point p of the workplane is over: shown, in that workplane,
// with its file loaded; the last such, which is drawn over the others.
static Entity *ImageUnder(hEntity workplane, Vector p) {
    Entity *found = NULL;
    Group *active = SK.GetGroup(SS.GW.activeGroup);
    for(Entity &e : SK.entity) {
        if(e.type != Entity::Type::IMAGE || e.workplane != workplane || !e.IsVisible()) continue;
        if(SK.GetGroup(e.group)->order > active->order) continue;
        std::shared_ptr<Pixmap> pm = PixmapOf(&e);
        if(!pm) continue;
        Point2d px = ImagePlaceOf(&e).PixelOf(InImagePlane(&e, p));
        if(px.x < 0 || px.y < 0 || px.x > pm->width || px.y > pm->height) continue;
        found = &e;
    }
    return found;
}

// A point, and the points that it's coincident with.
static std::vector<hEntity> CoincidentWith(hEntity pt) {
    std::vector<hEntity> group = { pt };
    for(size_t i = 0; i < group.size(); i++) {
        for(const Constraint &c : SK.constraint) {
            if(c.type != Constraint::Type::POINTS_COINCIDENT) continue;
            hEntity other = (c.ptA == group[i]) ? c.ptB :
                            (c.ptB == group[i]) ? c.ptA : Entity::NO_ENTITY;
            if(other.v != 0 && std::find(group.begin(), group.end(), other) == group.end()) {
                group.push_back(other);
            }
        }
    }
    return group;
}

// Whether drawing tied these points to something that was there before, by
// putting one of them on a point or a curve; if so, they stay where they are.
static bool Pinned(const std::vector<hEntity> &group) {
    for(hEntity p : group) {
        if(!p.isFromRequest() || p.request().v <= SS.imageSnap.before) return true;
        for(const Constraint &c : SK.constraint) {
            if(c.type == Constraint::Type::POINTS_COINCIDENT) continue;
            if(c.ptA == p || c.ptB == p) return true;
        }
    }
    return false;
}

static bool HeldStraight(hEntity line) {
    for(const Constraint &c : SK.constraint) {
        if((c.type == Constraint::Type::HORIZONTAL || c.type == Constraint::Type::VERTICAL) &&
           c.entityA == line) return true;
    }
    return false;
}

// Where the line through a and b crosses the line through c and d, unless
// they run within a few degrees of the same way.
static bool Crossing(Point2d a, Point2d b, Point2d c, Point2d d, Point2d *at) {
    Point2d u = b.Minus(a).WithMagnitude(1), v = d.Minus(c).WithMagnitude(1);
    double cross = u.x*v.y - u.y*v.x;
    if(fabs(cross) < sin(5*PI/180)) return false;
    Point2d w = c.Minus(a);
    *at = a.Plus(u.ScaledBy((w.x*v.y - w.y*v.x)/cross));
    return true;
}

bool SolveSpaceUI::ImageSnapFor(const std::vector<hRequest> &drawn, ImageSnapMove *move) {
    *move = {};
    if(!snapToImage || drawn.empty()) return false;
    std::vector<Entity *> es;
    for(hRequest hr : drawn) {
        Entity *e = SK.entity.FindByIdNoOops(hr.entity(0));
        if(!e) return false;
        es.push_back(e);
    }
    Request *r = SK.request.FindByIdNoOops(drawn[0]);
    if(!r) return false;

    // The image under the middle of what's drawn.
    Vector middle = Vector::From(0, 0, 0);
    for(Entity *e : es) {
        middle = middle.Plus(SK.GetEntity(e->point[0])->PointGetNum().ScaledBy(1.0/es.size()));
    }
    if(es.size() == 1 && es[0]->type == Entity::Type::LINE_SEGMENT) {
        middle = middle.Plus(SK.GetEntity(es[0]->point[1])->PointGetNum()).ScaledBy(0.5);
    }
    Entity *image = ImageUnder(r->workplane, middle);
    if(!image) return false;
    std::shared_ptr<Pixmap> pm = PixmapOf(image);
    ImagePlace place = ImagePlaceOf(image);
    // As far off as about fifteen pixels on the screen, in the image's
    // pixels.
    double band = std::max(3.0, std::min(80.0, 15/GW.scale/place.Scale()));
    move->image = image->h;

    auto moveTo = [&](hEntity pt, Point2d to) {
        for(hEntity p : CoincidentWith(pt)) {
            move->points.push_back({ p, FromImagePlane(image, to) });
        }
    };

    std::vector<ImageFitFeature> drawnAs(es.size());
    for(size_t i = 0; i < es.size(); i++) {
        if(!FeatureOf(image, es[i], &drawnAs[i])) return false;
    }

    bool rectangle = (es.size() == 4);
    for(Entity *e : es) {
        if(e->type != Entity::Type::LINE_SEGMENT) rectangle = false;
    }

    if(rectangle) {
        // Each side shifted onto the image's, turned as it is; and each
        // corner where its two sides cross. The sides go round, each one's
        // first point on the next one's second.
        for(Entity *e : es) {
            if(Pinned(CoincidentWith(e->point[0]))) return false;
        }
        std::vector<ImageFitFeature> side = drawnAs;
        bool any = false;
        for(size_t i = 0; i < 4; i++) {
            ImageFitFeature g;
            if(SnapToImage(pm, place, drawnAs[i], band, /*keepTurn=*/true, &g)) {
                side[i] = g;
                any = true;
            }
        }
        if(!any) return false;
        Point2d corner[4];
        for(size_t i = 0; i < 4; i++) {
            const ImageFitFeature &p = side[i], &q = side[(i + 1) % 4];
            if(!Crossing(p.a, p.b, q.a, q.b, &corner[i])) return false;
            moveTo(es[i]->point[0], corner[i]);
        }
        for(size_t i = 0; i < 4; i++) {
            ImageFitFeature g = drawnAs[i];
            g.a = corner[i];
            g.b = corner[(i + 3) % 4];
            move->ghosts.push_back(g);
        }
        return true;
    }
    if(es.size() != 1) return false;

    Entity *e = es[0];
    const ImageFitFeature &f = drawnAs[0];
    ImageFitFeature g;
    switch(e->type) {
        case Entity::Type::CIRCLE:
            if(!SnapToImage(pm, place, f, band, /*keepTurn=*/false, &g)) return false;
            // A circle centered on something already there keeps its
            // center, and takes just the radius.
            if(Pinned(CoincidentWith(e->point[0]))) {
                g.center = f.center;
            } else {
                moveTo(e->point[0], g.center);
            }
            move->distances.push_back({ e->distance, g.radius });
            move->ghosts.push_back(g);
            return true;

        case Entity::Type::ARC_OF_CIRCLE: {
            for(int i = 0; i < 3; i++) {
                if(Pinned(CoincidentWith(e->point[i]))) return false;
            }
            if(!SnapToImage(pm, place, f, band, /*keepTurn=*/false, &g)) return false;
            // Its ends stay as far round as they were.
            moveTo(e->point[0], g.center);
            for(int i = 1; i <= 2; i++) {
                Point2d p = InImagePlane(image, SK.GetEntity(e->point[i])->PointGetNum());
                moveTo(e->point[i], g.center.Plus(p.Minus(f.center).WithMagnitude(g.radius)));
            }
            move->ghosts.push_back(g);
            return true;
        }

        case Entity::Type::LINE_SEGMENT: {
            if(!SnapToImage(pm, place, f, band, HeldStraight(e->h), &g)) return false;
            Point2d dir = g.b.Minus(g.a).WithMagnitude(1);
            Point2d ends[2] = { f.a, f.b };
            Point2d to[2] = { f.a, f.b };
            for(int i = 0; i < 2; i++) {
                std::vector<hEntity> group = CoincidentWith(e->point[i]);
                if(Pinned(group)) continue;
                // Where it meets a line snapped already in this drawing, at
                // the corner where the two cross; or else where the
                // image's stroke ends, nearest the end drawn.
                bool corner = false;
                for(hEntity p : group) {
                    if(p.request() == e->h.request()) continue;
                    auto it = imageSnap.lines.find(p.request().v);
                    if(it == imageSnap.lines.end()) continue;
                    if(Crossing(g.a, g.b, it->second.first, it->second.second, &to[i])) {
                        corner = true;
                        break;
                    }
                }
                if(!corner) {
                    to[i] = g.a.Plus(dir.ScaledBy(ends[i].Minus(g.a).Dot(dir)));
                    Point2d inward = dir.ScaledBy((ends[1 - i].Minus(ends[i]).Dot(dir) > 0) ? 1 : -1);
                    Point2d end;
                    if(ImageStrokeEnd(pm, place, to[i], inward, band, &end)) to[i] = end;
                }
                moveTo(e->point[i], to[i]);
            }
            g.a = to[0];
            g.b = to[1];
            move->ghosts.push_back(g);
            move->lines.push_back({ drawn[0], { g.a, g.b } });
            return true;
        }

        default:
            return false;
    }
}

std::vector<hRequest> SolveSpaceUI::BeingDrawn() {
    const auto &p = GW.pending;
    switch(p.operation) {
        case GraphicsWindow::Pending::DRAGGING_NEW_RADIUS:
            return { p.circle.request() };
        case GraphicsWindow::Pending::DRAGGING_NEW_ARC_POINT:
            return { p.point.request() };
        case GraphicsWindow::Pending::DRAGGING_NEW_LINE_POINT:
            return { p.request };
        case GraphicsWindow::Pending::DRAGGING_NEW_POINT: {
            // A rectangle, its four sides.
            std::vector<hRequest> sides;
            for(const hRequest &hr : p.requests) {
                Request *r = SK.request.FindByIdNoOops(hr);
                if(!r || r->type != Request::Type::LINE_SEGMENT) return {};
                sides.push_back(hr);
            }
            if(sides.size() == 4) return sides;
            return {};
        }
        default:
            return {};
    }
}

void SolveSpaceUI::SnapDrawnToImage(const std::vector<hRequest> &drawn) {
    ImageSnapMove move;
    if(!ImageSnapFor(drawn, &move)) return;
    // So that undoing it leaves what was drawn, as it was drawn.
    UndoRemember();
    for(const auto &p : move.points) SK.GetEntity(p.first)->PointForceTo(p.second);
    for(const auto &d : move.distances) SK.GetEntity(d.first)->DistanceForceTo(d.second);
    for(const auto &l : move.lines) imageSnap.lines[l.first.v] = l.second;
    Request *r = SK.request.FindByIdNoOops(drawn[0]);
    if(r) MarkGroupDirty(r->group);
    GW.Invalidate();
}

static void DrawFeature(Canvas *canvas, const Entity *image, const ImageFitFeature &f,
                        Canvas::hStroke hcs) {
    if(f.kind == ImageFitFeature::Kind::LINE) {
        canvas->DrawLine(FromImagePlane(image, f.a), FromImagePlane(image, f.b), hcs);
        return;
    }
    double sweep = (f.kind == ImageFitFeature::Kind::CIRCLE) ? 2*PI : f.sweep;
    int n = std::max(8, (int)(48*sweep/(2*PI)));
    Vector prev;
    for(int i = 0; i <= n; i++) {
        double th = f.from + sweep*i/n;
        Vector p = FromImagePlane(image, f.center.Plus(Point2d::FromPolar(f.radius, th)));
        if(i > 0) canvas->DrawLine(prev, p, hcs);
        prev = p;
    }
}

// While the fit is shown, the features it matched drawn over the sketch in
// green, and those it didn't in red; and while picking points to place the
// image by, the points picked.
void GraphicsWindow::DrawImageFit(Canvas *canvas) {
    // While drawing over an image, where what's drawn would snap to.
    std::vector<hRequest> drawn = SS.BeingDrawn();
    SolveSpaceUI::ImageSnapMove snap;
    if(!drawn.empty() && SS.ImageSnapFor(drawn, &snap)) {
        Entity *under = SK.GetEntity(snap.image);
        Canvas::Stroke ghost = Style::Stroke(Style::ANALYZE);
        ghost.layer = Canvas::Layer::FRONT;
        ghost.width = 2;
        ghost.color = RgbaColor::From(0, 200, 230);
        Canvas::hStroke hcs = canvas->GetStroke(ghost);
        for(const ImageFitFeature &g : snap.ghosts) DrawFeature(canvas, under, g, hcs);
    }

    const auto &fit = SS.imageFit;
    Entity *image = FittedImage();
    if(!image) return;
    bool picking = (pending.operation == Pending::COMMAND &&
                    pending.command == Command::IMAGE_FIT_PICK);
    if(!picking && SS.TW.shown.screen != TextWindow::Screen::IMAGE_FIT) return;

    Canvas::Stroke stroke = Style::Stroke(Style::ANALYZE);
    stroke.layer = Canvas::Layer::FRONT;
    stroke.width = 3;
    stroke.color = RgbaColor::From(40, 200, 90);
    Canvas::hStroke hcsMatched = canvas->GetStroke(stroke);
    stroke.color = Style::Color(Style::DRAW_ERROR);
    Canvas::hStroke hcsMissed = canvas->GetStroke(stroke);

    if(picking) {
        Vector o, u, v;
        ImagePlane(image, &o, &u, &v);
        double r = 6/scale;
        for(size_t i = 0; i < fit.picked.size(); i++) {
            Vector p = FromImagePlane(image, fit.picked[i]);
            Canvas::hStroke hcs = (i % 2 == 0) ? hcsMatched : hcsMissed;
            canvas->DrawLine(p.Minus(u.ScaledBy(r)), p.Plus(u.ScaledBy(r)), hcs);
            canvas->DrawLine(p.Minus(v.ScaledBy(r)), p.Plus(v.ScaledBy(r)), hcs);
            if(i % 2 == 1) {
                canvas->DrawLine(FromImagePlane(image, fit.picked[i - 1]), p, hcsMissed);
            }
        }
        return;
    }

    for(size_t k = 0; k < fit.features.size() && k < fit.result.features.size(); k++) {
        switch(fit.result.features[k].found) {
            case ImageFitFeatureResult::Found::MATCHED:
                DrawFeature(canvas, image, fit.features[k], hcsMatched);
                break;
            case ImageFitFeatureResult::Found::OFF:
            case ImageFitFeatureResult::Found::NOT_FOUND:
                DrawFeature(canvas, image, fit.features[k], hcsMissed);
                break;
            default:
                break;
        }
    }
}

bool Act::LockFittedImage(bool lock) {
    if(!FittedImage()) return false;
    SS.LockFittedImage(lock);
    return SS.FittedImageLocked() == lock;
}

bool Act::FitImageAgain() {
    if(!FittedImage()) return false;
    return SS.FitImageToSketch(SS.imageFit.image, SS.imageFit.chosen);
}

bool Act::PickImageFitPoints() {
    if(!FittedImage()) return false;
    SS.StartImageFitPicking();
    return true;
}

// Turned to match, or not; and fitted again so.
bool Act::SetFitImageRotates(bool on) {
    if(!FittedImage()) return false;
    SS.fitImageRotates = on;
    return FitImageAgain();
}

void TextWindow::ScreenImageFit(int link, uint32_t v) {
    switch(link) {
        case 'l': Act::LockFittedImage(true); break;
        case 'u': Act::LockFittedImage(false); break;
        case 'a': Act::FitImageAgain(); break;
        case 't': Act::PickImageFitPoints(); break;
        case 'r': Act::SetFitImageRotates(!SS.fitImageRotates); break;
    }
}

// Whether to turn the image to match, as well as move and scale it: asked
// as it's fitted from the menu, with what was chosen last as the default.
// False if that's cancelled.
bool SolveSpaceUI::AskFitImageRotates() {
    if(fitImageRotatesAnswer) {
        int answer = fitImageRotatesAnswer();
        if(answer < 0) return false;
        fitImageRotates = (answer > 0);
        return true;
    }
    if(!GW.window) return true;
    using Platform::MessageDialog;
    Platform::MessageDialogRef dialog = CreateMessageDialog(GW.window);
    dialog->SetType(MessageDialog::Type::QUESTION);
    dialog->SetTitle(C_("title", "Fit Image to Sketch"));
    dialog->SetMessage(C_("dialog", "Rotate the image to match the sketch?"));
    dialog->SetDescription(C_("dialog", "It's moved and scaled to line up with the sketch "
                                        "either way; kept as it is, it isn't turned."));
    dialog->AddButton(C_("button", "&Rotate to match"), MessageDialog::Response::YES,
                      /*isDefault=*/fitImageRotates);
    dialog->AddButton(C_("button", "&Keep its rotation"), MessageDialog::Response::NO,
                      /*isDefault=*/!fitImageRotates);
    dialog->AddButton(C_("button", "Cancel"), MessageDialog::Response::CANCEL);
    switch(dialog->RunModal()) {
        case MessageDialog::Response::YES: fitImageRotates = true;  return true;
        case MessageDialog::Response::NO:  fitImageRotates = false; return true;
        default:                           return false;
    }
}

// Whether a DXF or DWG is imported as a rigid drawing, linked into a group of
// its own as a part is, as a large layout is; or as geometry to edit, with
// its ends and dimensions constrained, into the active group. 1, 0, or -1 if
// that's cancelled; with what was chosen last as the default.
int SolveSpaceUI::AskImportFixed() {
    auto settings = Platform::GetSettings();
    bool fixed = settings->ThawBool("ImportFixed", true);
    int answer = -1;
    if(!GW.window) {
        answer = fixed ? 1 : 0;
    } else {
        using Platform::MessageDialog;
        Platform::MessageDialogRef dialog = CreateMessageDialog(GW.window);
        dialog->SetType(MessageDialog::Type::QUESTION);
        dialog->SetTitle(C_("title", "Import"));
        dialog->SetMessage(C_("dialog", "Import it as a rigid drawing?"));
        dialog->SetDescription(C_("dialog", "A rigid drawing goes in a group of its own, just "
                                            "before the active group, and moves only as a "
                                            "whole, sliding and turning in its plane, however "
                                            "large: constrain it to what's in the groups before "
                                            "it, and what's in the groups after to it. To edit, "
                                            "it's imported into the active group, with its ends "
                                            "and dimensions constrained."));
        dialog->AddButton(C_("button", "&Rigid drawing"), MessageDialog::Response::YES,
                          /*isDefault=*/fixed);
        dialog->AddButton(C_("button", "&To edit"), MessageDialog::Response::NO,
                          /*isDefault=*/!fixed);
        dialog->AddButton(C_("button", "Cancel"), MessageDialog::Response::CANCEL);
        switch(dialog->RunModal()) {
            case MessageDialog::Response::YES: answer = 1; break;
            case MessageDialog::Response::NO:  answer = 0; break;
            default:                           answer = -1; break;
        }
    }
    if(answer >= 0) settings->FreezeBool("ImportFixed", answer > 0);
    return answer;
}

static std::string FeatureName(const ImageFitFeature &f) {
    switch(f.kind) {
        case ImageFitFeature::Kind::LINE:
            return ssprintf("line %s long", SS.MmToString(f.a.DistanceTo(f.b)).c_str());
        case ImageFitFeature::Kind::CIRCLE:
            return ssprintf("circle %s across", SS.MmToString(2*f.radius).c_str());
        case ImageFitFeature::Kind::ARC:
            return ssprintf("arc of radius %s", SS.MmToString(f.radius).c_str());
    }
    return "";
}

void TextWindow::ShowImageFit() {
    const auto &fit = SS.imageFit;
    Entity *image = FittedImage();
    if(!image) {
        GoToScreen(Screen::LIST_OF_GROUPS);
        Show();
        return;
    }
    const ImageFitResult &r = fit.result;
    const char *unit = SS.UnitName();

    Printf(true, "%FtFIT IMAGE TO SKETCH%E  %s", image->file.FileName().c_str());

    if(!r.ok) {
        Printf(true, "%FxCouldn't fit the image: %s.%E", r.why.c_str());
        AddTip(0, MAX_COLS, fit.byPoints ? "it's placed by the points picked" :
                                           "place it roughly over the sketch first, or place "
                                           "it by two pairs of points");
    } else {
        int total = 0;
        for(const ImageFitFeatureResult &f : r.features) {
            if(f.found != ImageFitFeatureResult::Found::OUTSIDE &&
               f.found != ImageFitFeatureResult::Found::TOO_SMALL) total++;
        }
        Printf(true, "fitted to %d of %d lines, circles and arcs", r.matched, total);
        Printf(false, "%Ba   %Fttypical miss%E   %s %s",
               SS.MmToString(r.typical).c_str(), unit);
        Printf(false, "%Bd   %Ftworst miss%E     %s %s",
               SS.MmToString(r.worst).c_str(), unit);
        Printf(false, "%Ba   %Ftscale%E          %s %s per pixel",
               SS.MmToString(r.place.Scale()).c_str(), unit);
        double turned = atan2(r.place.b, r.place.a)*180/PI;
        // The text window's Printf takes no precision, so it's put as a string.
        Printf(false, "%Bd   %Ftturned%E         %s°%s",
               ssprintf("%.2f", (fabs(turned) < 0.005) ? 0.0 : turned).c_str(),
               fit.keptTurn ? "  (as it was)" : "");
        if(r.unsure) {
            Printf(true, "%FxNot sure of %s%E", r.unsureOf.c_str());
            AddTip(0, MAX_COLS, "the features matched don't spread far enough, or in enough "
                                "directions");
        }
    }
    if(fit.freed > 0) {
        Printf(true, "Took %d constraint%s off the image.",
               fit.freed, (fit.freed == 1) ? "" : "s");
        AddTip(0, MAX_COLS, "whatever else held it where it was would pull it back; a lock "
                            "where dragged stays");
    }

    // The features that aren't where the fit puts them, which are what to
    // look at.
    int listed = 0, more = 0, skipped = 0;
    for(size_t k = 0; k < fit.features.size() && k < r.features.size(); k++) {
        const ImageFitFeatureResult &f = r.features[k];
        std::string how;
        switch(f.found) {
            case ImageFitFeatureResult::Found::MATCHED: continue;
            case ImageFitFeatureResult::Found::OUTSIDE:
            case ImageFitFeatureResult::Found::TOO_SMALL:
                skipped++;
                continue;
            case ImageFitFeatureResult::Found::NOT_FOUND:
                how = "not found";
                break;
            case ImageFitFeatureResult::Found::OFF:
                how = ssprintf("off by %s %s", SS.MmToString(f.miss).c_str(), unit);
                break;
        }
        if(!r.ok) continue;
        if(listed == 0) {
            Printf(true, "%Ft not where the fit puts them, in red:%E");
        }
        if(listed >= 20) {
            more++;
            continue;
        }
        Printf(false, "%Bp   %Fl%Ll%D%f%h%s%E  %s",
               (listed & 1) ? 'd' : 'a',
               fit.features[k].entity.v,
               &TextWindow::ScreenSelectEntity, &TextWindow::ScreenHoverEntity,
               FeatureName(fit.features[k]).c_str(), how.c_str());
        listed++;
    }
    if(more > 0) Printf(false, "   and %d more", more);
    if(skipped > 0) {
        Printf(false, "%d more %s outside the image, or too small to find.",
               skipped, (skipped == 1) ? "was" : "were");
    }

    Printf(false, "");
    if(SS.FittedImageLocked()) {
        Printf(false, "The image is locked where it is.  %Fl%Lu%f[unlock]%E",
               &ScreenImageFit);
    } else {
        Printf(false, "%Fl%Ll%f[lock the image where it is]%E", &ScreenImageFit);
    }
    Printf(false, "%Fl%Lr%f%s%E rotate the image to match",
           &ScreenImageFit, SS.fitImageRotates ? CHECK_TRUE : CHECK_FALSE);
    AddTip(0, MAX_COLS, "else it's only moved and scaled");
    Printf(false, "%Fl%La%f[fit again]%E  %Fl%Lt%f[place by two points]%E",
           &ScreenImageFit, &ScreenImageFit);
    AddTip(0, MAX_COLS, "edit > undo puts the image back");
    Printf(true, "(or %Fl%Ll%fback to home screen%E)", &ScreenHome);
}

}
