//-----------------------------------------------------------------------------
// Fitting an image to the sketch over it, in the sketch: which of the
// sketch's lines and curves to fit it to, moving the image to where the fit
// puts it, locking it there, placing it by two pairs of points, and showing
// how the fit went.
//-----------------------------------------------------------------------------
#include "solvespace.h"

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

std::vector<ImageFitFeature> ImageFitFeaturesFor(const Entity *image,
                                                 const std::vector<hEntity> &chosen) {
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

    std::vector<ImageFitFeature> features;
    auto consider = [&](const Entity *e) {
        ImageFitFeature f = {};
        f.entity = e->h;
        switch(e->type) {
            case Entity::Type::LINE_SEGMENT:
                if(!inPlane(e->point[0]) || !inPlane(e->point[1])) return;
                f.kind = ImageFitFeature::Kind::LINE;
                f.a = at(e->point[0]);
                f.b = at(e->point[1]);
                break;

            case Entity::Type::CIRCLE:
            case Entity::Type::ARC_OF_CIRCLE: {
                double along = e->Normal()->NormalN().Dot(n);
                if(fabs(along) < 1 - 1e-6 || !inPlane(e->point[0])) return;
                f.center = at(e->point[0]);
                if(e->type == Entity::Type::CIRCLE) {
                    f.kind   = ImageFitFeature::Kind::CIRCLE;
                    f.radius = e->CircleGetRadiusNum();
                } else {
                    // Anticlockwise about its own normal; so, seen from the
                    // other side, from its end round to its start.
                    double ta, tb, dtheta;
                    e->ArcGetAngles(&ta, &tb, &dtheta);
                    hEntity from = (along > 0) ? e->point[1] : e->point[2];
                    Point2d d = at(from).Minus(f.center);
                    f.kind   = ImageFitFeature::Kind::ARC;
                    f.radius = d.Magnitude();
                    f.from   = atan2(d.y, d.x);
                    f.sweep  = dtheta;
                }
                break;
            }

            default:
                return;
        }
        features.push_back(f);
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
    imageFit.result   = FitImage(pm, features, from);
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
            ImagePlace by = ImagePlace::Through(q1, p[0], q2, p[2]);
            FitImageToSketch(imageFit.image, imageFit.chosen, &by);
            break;
        }
    }
    ScheduleShowTW();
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

void TextWindow::ScreenImageFit(int link, uint32_t v) {
    switch(link) {
        case 'l': SS.LockFittedImage(true); break;
        case 'u': SS.LockFittedImage(false); break;
        case 'a': SS.FitImageToSketch(SS.imageFit.image, SS.imageFit.chosen); break;
        case 't': SS.StartImageFitPicking(); break;
    }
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
        if(fit.byPoints) {
            Printf(false, "It's placed by the points picked.");
        } else {
            Printf(false, "Place it roughly over the sketch first,");
            Printf(false, "or place it by two pairs of points.");
        }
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
        Printf(false, "%Bd   %Ftturned%E         %.2f°", (fabs(turned) < 0.005) ? 0.0 : turned);
        if(r.unsure) {
            Printf(true, "%FxNot sure of %s:%E", r.unsureOf.c_str());
            Printf(false, "%Fxthe features matched don't spread far%E");
            Printf(false, "%Fxenough, or in enough directions.%E");
        }
    }
    if(fit.freed > 0) {
        Printf(true, "Took %d constraint%s off the image, to move it.",
               fit.freed, (fit.freed == 1) ? "" : "s");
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
                how = ssprintf("off by %s", SS.MmToString(f.miss).c_str());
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
    Printf(false, "%Fl%La%f[fit again]%E  %Fl%Lt%f[place by two points]%E",
           &ScreenImageFit, &ScreenImageFit);
    Printf(false, "Edit -> Undo puts the image back.");
    Printf(true, "(or %Fl%Ll%fback to home screen%E)", &ScreenHome);
}

}
