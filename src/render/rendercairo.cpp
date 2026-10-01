//-----------------------------------------------------------------------------
// A rendering backend that draws on a Cairo surface.
//
// Copyright 2016 whitequark
//-----------------------------------------------------------------------------
#include <cairo.h>
#include "solvespace.h"

namespace SolveSpace {

void CairoRenderer::Clear() {
    SurfaceRenderer::Clear();
    ForgetSurfaces();

    if(context != NULL) cairo_destroy(context);
    context = NULL;
}

void CairoRenderer::GetIdent(const char **vendor, const char **renderer, const char **version) {
    *vendor = "Cairo";
    *renderer = "Cairo";
    *version = cairo_version_string();
}

void CairoRenderer::FlushFrame() {
    CullOccludedStrokes();
    OutputInPaintOrder();

    cairo_surface_flush(cairo_get_target(context));
}

std::shared_ptr<Pixmap> CairoRenderer::ReadFrame() {
    ssassert(false, "generic Cairo renderer does not support pixmap readout");
}

void CairoRenderer::OutputStart() {
    cairo_save(context);

    RgbaColor bgColor = lighting.backgroundColor;
    cairo_rectangle(context, 0.0, 0.0, (double)camera.width, (double)camera.height);
    cairo_set_source_rgba(context, bgColor.redF(), bgColor.greenF(), bgColor.blueF(),
                          bgColor.alphaF());
    cairo_fill(context);

    cairo_translate(context, camera.width / 2.0, camera.height / 2.0);

    // Avoid pixel boundaries; when not using antialiasing, we would otherwise
    // get numerically unstable output.
    cairo_translate(context, 0.1, 0.1);

    cairo_set_line_join(context, CAIRO_LINE_JOIN_ROUND);
    cairo_set_line_cap(context, CAIRO_LINE_CAP_ROUND);
}

void CairoRenderer::OutputEnd() {
    FinishPath();

    cairo_restore(context);
    ForgetSurfaces();
}

void CairoRenderer::ForgetSurfaces() {
    for(auto &it : surfaces) cairo_surface_destroy(it.second);
    surfaces.clear();
}

// A pixmap as a Cairo surface: one of only alpha, to paint a colour through,
// or one of colour, its alpha premultiplied, as Cairo has it.
cairo_surface_t *CairoRenderer::SurfaceOf(const Pixmap &pm) {
    auto it = surfaces.find(&pm);
    if(it != surfaces.end()) return it->second;

    bool alpha = (pm.format == Pixmap::Format::A);
    cairo_format_t format = alpha ? CAIRO_FORMAT_A8 : CAIRO_FORMAT_ARGB32;
    cairo_surface_t *s = cairo_image_surface_create(format, (int)pm.width, (int)pm.height);
    cairo_surface_flush(s);
    uint8_t *data = cairo_image_surface_get_data(s);
    int stride = cairo_image_surface_get_stride(s);
    size_t bpp = pm.GetBytesPerPixel();
    for(size_t y = 0; y < pm.height; y++) {
        const uint8_t *in = &pm.data[y*pm.stride];
        uint8_t *out = data + y*stride;
        for(size_t x = 0; x < pm.width; x++, in += bpp) {
            if(alpha) {
                out[x] = in[0];
                continue;
            }
            uint8_t r = 0, g = 0, b = 0, a = 255;
            switch(pm.format) {
                case Pixmap::Format::RGBA: a = in[3]; // fall through
                case Pixmap::Format::RGB:  r = in[0]; g = in[1]; b = in[2]; break;
                case Pixmap::Format::BGRA: a = in[3]; // fall through
                case Pixmap::Format::BGR:  r = in[2]; g = in[1]; b = in[0]; break;
                case Pixmap::Format::A:    break;
            }
            // Little-endian 0xAARRGGBB.
            out[4*x + 0] = (uint8_t)(b*a/255);
            out[4*x + 1] = (uint8_t)(g*a/255);
            out[4*x + 2] = (uint8_t)(r*a/255);
            out[4*x + 3] = a;
        }
    }
    cairo_surface_mark_dirty(s);
    surfaces[&pm] = s;
    return s;
}

void CairoRenderer::OutputPixmap(const PixmapQuad &pq) {
    FinishPath();
    current.hcs = {};
    const Pixmap &pm = *pq.pixmap;
    if(pm.width == 0 || pm.height == 0) return;
    double w = (double)pm.width, h = (double)pm.height;
    double du = pq.tb.x - pq.ta.x, dv = pq.tb.y - pq.ta.y;
    if(fabs(du) < 1e-12 || fabs(dv) < 1e-12) return;

    // From the pixmap's pixels to the screen: texture coordinate ta at the
    // corner, tb across both sides.
    cairo_matrix_t m;
    cairo_matrix_init(&m,
        pq.u.x/(w*du), pq.u.y/(w*du),
        pq.v.x/(h*dv), pq.v.y/(h*dv),
        pq.o.x - pq.ta.x/du*pq.u.x - pq.ta.y/dv*pq.v.x,
        pq.o.y - pq.ta.x/du*pq.u.y - pq.ta.y/dv*pq.v.y);

    cairo_save(context);
    cairo_transform(context, &m);
    cairo_rectangle(context, std::min(pq.ta.x, pq.tb.x)*w, std::min(pq.ta.y, pq.tb.y)*h,
                    fabs(du)*w, fabs(dv)*h);
    cairo_clip(context);
    cairo_set_antialias(context, CAIRO_ANTIALIAS_NONE);

    Fill *fill = fills.FindByIdNoOops(pq.fill);
    RgbaColor color = fill ? fill->color : RgbaColor::From(255, 255, 255);
    cairo_surface_t *s = SurfaceOf(pm);
    cairo_pattern_t *pattern = cairo_pattern_create_for_surface(s);
    // Glyphs and icons, drawn a pixel for a pixel, as they are; images
    // scaled, smoothly.
    double perPixel = hypot(pq.u.x, pq.u.y)/(w*fabs(du));
    bool asIs = (pm.format == Pixmap::Format::A) || fabs(perPixel - 1) < 0.05;
    cairo_pattern_set_filter(pattern, asIs ? CAIRO_FILTER_NEAREST : CAIRO_FILTER_GOOD);
    if(pm.format == Pixmap::Format::A) {
        cairo_set_source_rgba(context, color.redF(), color.greenF(), color.blueF(),
                              color.alphaF());
        cairo_mask(context, pattern);
    } else {
        cairo_set_source(context, pattern);
        cairo_paint_with_alpha(context, color.alphaF());
    }
    cairo_pattern_destroy(pattern);
    cairo_restore(context);
}

void CairoRenderer::SelectStroke(hStroke hcs) {
    if(current.hcs == hcs) return;
    FinishPath();

    Stroke *stroke = strokes.FindById(hcs);
    current.hcs = hcs;

    RgbaColor color = stroke->color;
    std::vector<double> dashes = StipplePatternDashes(stroke->stipplePattern);
    for(double &dash : dashes) {
        dash *= stroke->StippleScalePx(camera);
    }
    cairo_set_line_width(context, stroke->WidthPx(camera));
    cairo_set_dash(context, dashes.data(), (int)dashes.size(), 0);
    cairo_set_source_rgba(context, color.redF(), color.greenF(), color.blueF(),
                          color.alphaF());
    if(antialias) {
        cairo_set_antialias(context, CAIRO_ANTIALIAS_GRAY);
    } else {
        cairo_set_antialias(context, CAIRO_ANTIALIAS_NONE);
    }
}

void CairoRenderer::MoveTo(Vector p) {
    Point2d pos;
    cairo_get_current_point(context, &pos.x, &pos.y);
    if(cairo_has_current_point(context) && pos.Equals(p.ProjectXy())) return;
    FinishPath();

    cairo_move_to(context, p.x, p.y);
}

void CairoRenderer::FinishPath() {
    if(!cairo_has_current_point(context)) return;

    cairo_stroke(context);
}

void CairoRenderer::OutputBezier(const SBezier &b, hStroke hcs) {
    SelectStroke(hcs);

    Vector c, n = {0, 0, 1};
    double r;
    if(b.deg == 1) {
        MoveTo(b.ctrl[0]);
        cairo_line_to(context,
            b.ctrl[1].x, b.ctrl[1].y);
    } else if(b.IsCircle(n, &c, &r)) {
        MoveTo(b.ctrl[0]);
        double theta0 = atan2(b.ctrl[0].y - c.y, b.ctrl[0].x - c.x),
               theta1 = atan2(b.ctrl[2].y - c.y, b.ctrl[2].x - c.x),
               dtheta = WRAP_SYMMETRIC(theta1 - theta0, 2*PI);
        if(dtheta > 0) {
            cairo_arc(context,
                c.x, c.y, r, theta0, theta1);
        } else {
            cairo_arc_negative(context,
                c.x, c.y, r, theta0, theta1);
        }
    } else if(b.deg == 3 && !b.IsRational()) {
        MoveTo(b.ctrl[0]);
        cairo_curve_to(context,
            b.ctrl[1].x, b.ctrl[1].y,
            b.ctrl[2].x, b.ctrl[2].y,
            b.ctrl[3].x, b.ctrl[3].y);
    } else {
        OutputBezierAsNonrationalCubic(b, hcs);
    }
}

void CairoRenderer::OutputTriangle(const STriangle &tr) {
    FinishPath();
    current.hcs = {};

    RgbaColor color = tr.meta.color;
    cairo_set_source_rgba(context, color.redF(), color.greenF(), color.blueF(),
                          color.alphaF());
    cairo_set_antialias(context, CAIRO_ANTIALIAS_NONE);
    cairo_move_to(context, tr.a.x, tr.a.y);
    cairo_line_to(context, tr.b.x, tr.b.y);
    cairo_line_to(context, tr.c.x, tr.c.y);
    cairo_fill(context);
}

void CairoPixmapRenderer::Init() {
    Clear();

    pixmap = std::make_shared<Pixmap>();
    pixmap->format = Pixmap::Format::BGRA;
    pixmap->width  = (size_t)camera.width;
    pixmap->height = (size_t)camera.height;
    pixmap->stride = cairo_format_stride_for_width(CAIRO_FORMAT_RGB24, (int)camera.width);
    pixmap->data   = std::vector<uint8_t>(pixmap->stride * pixmap->height);
    surface =
        cairo_image_surface_create_for_data(&pixmap->data[0], CAIRO_FORMAT_RGB24,
                                            pixmap->width, pixmap->height,
                                            pixmap->stride);
    context = cairo_create(surface);
}

void CairoPixmapRenderer::Clear() {
    CairoRenderer::Clear();

    if(surface != NULL) cairo_surface_destroy(surface);
    surface = NULL;
}

std::shared_ptr<Pixmap> CairoPixmapRenderer::ReadFrame() {
    std::shared_ptr<Pixmap> result = pixmap->Copy();
    result->ConvertTo(Pixmap::Format::RGBA);
    return result;
}

}
