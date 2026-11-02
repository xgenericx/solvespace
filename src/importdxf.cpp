#include <array>
#include "solvespace.h"
#include "libdxfrw.h"
#include "libdwgr.h"

namespace SolveSpace {

static void TakeAwayImportedSince(uint32_t lastRequest, uint32_t lastConstraint);

// A cubic spline is read as its first four control points, so one with fewer,
// as some DWGs have, is passed over.
static bool HasFourControlPoints(const DRW_Spline *data) {
    if(data->controllist.size() < 4) return false;
    for(int i = 0; i < 4; i++) {
        if(!data->controllist[i]) return false;
    }
    return true;
}

static std::string ToUpper(std::string str) {
    std::transform(str.begin(), str.end(), str.begin(), ::toupper);
    return str;
}

static Quaternion NormalFromExtPoint(Vector extPoint) {
    // DXF arbitrary axis algorithm for transforming a Z-vector into a rotated
    // coordinate system
    Vector ax, ay;
    Vector az = extPoint.WithMagnitude(1.0);

    if ((fabs(az.x) < 1/64.) && (fabs(az.y) < 1/64.)) {
        ax = Vector::From(0, 1, 0).Cross(az).WithMagnitude(1.0);
    } else {
        ax = Vector::From(0, 0, 1).Cross(az).WithMagnitude(1.0);
    }
    ay = az.Cross(ax).WithMagnitude(1.0);
    return Quaternion::From(ax, ay);
}

class DxfImport : public DRW_Interface {
public:
    Vector blockX;
    Vector blockY;
    Vector blockZ;
    Vector blockT;

    void invertXTransform() {
        blockX.x = -blockX.x;
        blockY.x = -blockY.x;
        blockT.x = -blockT.x;
    }

    void multBlockTransform(double x, double y, double sx, double sy, double angle) {
        Vector oldX = blockX;
        Vector oldY = blockY;
        Vector oldT = blockT;

        Vector newX = Vector::From(sx, 0.0, 0.0).RotatedAbout({0.0, 0.0, 1.0}, angle);
        Vector newY = Vector::From(0.0, sy, 0.0).RotatedAbout({0.0, 0.0, 1.0}, angle);
        Vector newT = {x, y, 0.0};

        blockX = oldX.ScaledBy(newX.x).Plus(
                 oldY.ScaledBy(newX.y));

        blockY = oldX.ScaledBy(newY.x).Plus(
                 oldY.ScaledBy(newY.y));

        blockT = oldX.ScaledBy(newT.x).Plus(
                 oldY.ScaledBy(newT.y)).Plus(oldT);
    }

    void clearBlockTransform() {
        blockX = {1.0, 0.0, 0.0};
        blockY = {0.0, 1.0, 0.0};
        blockZ = {0.0, 0.0, 1.0};
        blockT = {0.0, 0.0, 0.0};
    }

    Vector blockTransform(Vector v) {
        Vector r = blockT;
        r = r.Plus(blockX.ScaledBy(v.x));
        r = r.Plus(blockY.ScaledBy(v.y));
        r = r.Plus(blockZ.ScaledBy(v.z));
        return r;
    }

    void blockTransformArc(Vector *c, Vector *p0, Vector *p1) {
        bool oldSign = p0->Minus(*c).Cross(p1->Minus(*c)).z > 0.0;

        *c = blockTransform(*c);
        *p0 = blockTransform(*p0);
        *p1 = blockTransform(*p1);

        bool newSign = p0->Minus(*c).Cross(p1->Minus(*c)).z > 0.0;
        if(oldSign != newSign) std::swap(*p0, *p1);
    }

    Vector toVector(const DRW_Coord &c, bool transform = true) {
        Vector result = {c.x, c.y, c.z};
        if(transform) return blockTransform(result);
        return result;
    }

    Vector toVector(const DRW_Vertex2D &c) {
        Vector result = {c.x, c.y, 0.0};
        return blockTransform(result);
    }

    Vector toVector(const DRW_Vertex &c) {
        Vector result = {c.basePoint.x, c.basePoint.y, c.basePoint.z};
        return blockTransform(result);
    }

    double angleTo(Vector v0, Vector v1) {
        Vector d = v1.Minus(v0);
        double a = atan2(d.y, d.x);
        return M_PI + remainder(a - M_PI, 2 * M_PI);
    }

    Vector polar(double radius, double angle) {
        return {radius * cos(angle), radius * sin(angle), 0.0};
    }

    hRequest createBulge(Vector p0, Vector p1, double bulge) {
        bool reversed = bulge < 0.0;
        double alpha = atan(bulge) * 4.0;

        Vector middle = p1.Plus(p0).ScaledBy(0.5);
        double dist = p1.Minus(p0).Magnitude() / 2.0;
        double angle = angleTo(p0, p1);

        // alpha can't be 0.0 at this point
        double radius = fabs(dist / sin(alpha / 2.0));
        double wu = fabs(radius * radius - dist * dist);
        double h = sqrt(wu);

        if(bulge > 0.0) {
            angle += M_PI_2;
        } else {
            angle -= M_PI_2;
        }

        if (fabs(alpha) > M_PI) {
            h *= -1.0;
        }

        Vector center = polar(h, angle);
        center = center.Plus(middle);

        if(reversed) std::swap(p0, p1);
        blockTransformArc(&center, &p0, &p1);

        hRequest hr = SS.GW.AddRequest(Request::Type::ARC_OF_CIRCLE, /*rememberForUndo=*/false);
        SK.GetEntity(hr.entity(1))->PointForceTo(center);
        SK.GetEntity(hr.entity(2))->PointForceTo(p0);
        SK.GetEntity(hr.entity(3))->PointForceTo(p1);
        processPoint(hr.entity(1));
        processPoint(hr.entity(2));
        processPoint(hr.entity(3));
        return hr;
    }

    struct Block {
        std::vector<std::unique_ptr<DRW_Entity>> entities;
        DRW_Block data;
    };

    bool asConstruction = false;
    // As a rigid drawing: with nothing constrained, since it's all placed as
    // one.
    bool fixed = false;
    unsigned unknownEntities = 0;
    unsigned missingBlocks = 0;
    std::map<std::string, hStyle> styles;
    std::map<std::string, Block> blocks;
    std::map<std::string, DRW_Layer> layers;
    Block *readBlock = NULL;
    const DRW_Insert *insertInsert = NULL;

    template<class T>
    bool addPendingBlockEntity(const T &e) {
        if(readBlock == NULL) return false;
        readBlock->entities.emplace_back(new T(e));
        return true;
    }

    void addEntity(DRW_Entity *e) {
        switch(e->eType) {
            case DRW::POINT:
                addPoint(*static_cast<DRW_Point *>(e));
                break;
            case DRW::LINE:
                addLine(*static_cast<DRW_Line *>(e));
                break;
            case DRW::ARC:
                addArc(*static_cast<DRW_Arc *>(e));
                break;
            case DRW::CIRCLE:
                addCircle(*static_cast<DRW_Circle *>(e));
                break;
            case DRW::POLYLINE:
                addPolyline(*static_cast<DRW_Polyline *>(e));
                break;
            case DRW::LWPOLYLINE:
                addLWPolyline(*static_cast<DRW_LWPolyline *>(e));
                break;
            case DRW::SPLINE:
                addSpline(static_cast<DRW_Spline *>(e));
                break;
            case DRW::INSERT:
                addInsert(*static_cast<DRW_Insert *>(e));
                break;
            case DRW::TEXT:
                addText(*static_cast<DRW_Text *>(e));
                break;
            case DRW::MTEXT:
                addMText(*static_cast<DRW_MText *>(e));
                break;
            case DRW::DIMALIGNED:
                addDimAlign(static_cast<DRW_DimAligned *>(e));
                break;
            case DRW::DIMLINEAR:
                addDimLinear(static_cast<DRW_DimLinear *>(e));
                break;
            case DRW::DIMRADIAL:
                addDimRadial(static_cast<DRW_DimRadial *>(e));
                break;
            case DRW::DIMDIAMETRIC:
                addDimDiametric(static_cast<DRW_DimDiametric *>(e));
                break;
            case DRW::DIMANGULAR:
                addDimAngular(static_cast<DRW_DimAngular *>(e));
                break;
            default:
                unknownEntities++;
        }
    }

    Style::TextOrigin dxfAlignToOrigin(DRW_Text::HAlign alignH, DRW_Text::VAlign alignV) {
        uint32_t origin = 0;
        switch(alignH) {
            case DRW_Text::HLeft:
                origin |= (uint32_t)Style::TextOrigin::LEFT;
                break;

            case DRW_Text::HMiddle:
            case DRW_Text::HCenter:
                break;

            case DRW_Text::HRight:
                origin |= (uint32_t)Style::TextOrigin::RIGHT;
                break;

            case DRW_Text::HAligned:
            case DRW_Text::HFit:
            default:
                origin |= (uint32_t)Style::TextOrigin::LEFT;
                break;
        }

        switch(alignV) {
            case DRW_Text::VBaseLine:
            case DRW_Text::VBottom:
                origin |= (uint32_t)Style::TextOrigin::BOT;
                break;

            case DRW_Text::VMiddle:
                break;

            case DRW_Text::VTop:
                origin |= (uint32_t)Style::TextOrigin::TOP;
                break;

            default:
                origin |= (uint32_t)Style::TextOrigin::BOT;
                break;
        }

        return (Style::TextOrigin)origin;
    }

    DRW_Layer *getSourceLayer(const DRW_Entity *e) {
        DRW_Layer *layer = NULL;
        if(insertInsert != NULL) {
            std::string l = insertInsert->layer;
            auto bi = layers.find(l);
            if(bi != layers.end()) layer = &bi->second;
        } else {
            std::string l = e->layer;
            auto bi = layers.find(l);
            if(bi != layers.end()) layer = &bi->second;
        }
        return layer;
    }

    int getColor(const DRW_Entity *e) {
        int col = e->color;
        if(col == DRW::ColorByBlock) {
            if(insertInsert != NULL) {
                col = insertInsert->color;
            } else {
                col = 7;
            }
        }
        if(col == DRW::ColorByLayer) {
            DRW_Layer *layer = getSourceLayer(e);
            if(layer != NULL) {
                col = layer->color;
            } else {
                col = 7;
            }
        }
        return col;
    }

    DRW_LW_Conv::lineWidth getLineWidth(const DRW_Entity *e) {
        DRW_LW_Conv::lineWidth result = e->lWeight;
        if(result == DRW_LW_Conv::widthByBlock) {
            if(insertInsert != NULL) {
                result = insertInsert->lWeight;
            } else {
                result = DRW_LW_Conv::widthDefault;
            }
        }
        if(result == DRW_LW_Conv::widthByLayer) {
            DRW_Layer *layer = getSourceLayer(e);
            if(layer != NULL) {
                result = layer->lWeight;
            } else {
                result = DRW_LW_Conv::widthDefault;
            }
        }
        return result;
    }

    std::string getLineType(const DRW_Entity *e) {
        std::string  result = e->lineType;
        if(result == "BYBLOCK") {
            if(insertInsert != NULL) {
                result = ToUpper(insertInsert->lineType);
            } else {
                result = "CONTINUOUS";
            }
        }
        if(result == "BYLAYER") {
            DRW_Layer *layer = getSourceLayer(e);
            if(layer != NULL) {
                result = ToUpper(layer->lineType);
            } else {
                result = "CONTINUOUS";
            }
        }
        return result;
    }

    hStyle invisibleStyle() {
        std::string id = "@dxf-invisible";

        auto si = styles.find(id);
        if(si != styles.end()) {
            return si->second;
        }

        hStyle hs = { Style::CreateCustomStyle(/*rememberForUndo=*/false) };
        Style *s = Style::Get(hs);
        s->name = id;
        s->visible = false;

        styles.emplace(id, hs);
        return hs;
    }

    hStyle styleFor(const DRW_Entity *e) {
        // Color.
        //! @todo which color to choose: index or RGB one?
        int col = getColor(e);
        RgbaColor c = RgbaColor::From(DRW::dxfColors[col][0],
                                      DRW::dxfColors[col][1],
                                      DRW::dxfColors[col][2]);

        // Line width.
        DRW_LW_Conv::lineWidth lw = getLineWidth(e);
        double width = DRW_LW_Conv::lineWidth2dxfInt(e->lWeight) / 100.0;
        if(width < 0.0) width = 1.0;

        // Line stipple.
        //! @todo Probably, we can load default autocad patterns and match it with ours.
        std::string lineType = getLineType(e);
        StipplePattern stipple = StipplePattern::CONTINUOUS;
        for(uint32_t i = 0; i <= (uint32_t)StipplePattern::LAST; i++) {
            StipplePattern st = (StipplePattern)i;
            if(lineType == DxfFileWriter::lineTypeName(st)) {
                stipple = st;
                break;
            }
        }

        // Text properties.
        DRW_Text::HAlign alignH = DRW_Text::HLeft;
        DRW_Text::VAlign alignV = DRW_Text::VBaseLine;
        double textAngle = 0.0;
        double textHeight = Style::DefaultTextHeight();

        if(e->eType == DRW::TEXT || e->eType == DRW::MTEXT) {
            const DRW_Text *text = static_cast<const DRW_Text *>(e);
            alignH = text->alignH;
            alignV = text->alignV;
            textHeight = text->height;
            textAngle = text->angle;
            // I have no idea why, but works
            if(alignH == DRW_Text::HMiddle) {
                alignV = DRW_Text::VMiddle;
            }
        }

        // Unique identifier based on style properties.
        std::string id = "@dxf";
        if(lw != DRW_LW_Conv::widthDefault)
            id += ssprintf("-w%.4g", width);
        if(lineType != "CONTINUOUS")
            id += ssprintf("-%s", lineType.c_str());
        if(c.red != 0 || c.green != 0 || c.blue != 0)
            id += ssprintf("-#%02x%02x%02x", c.red, c.green, c.blue);
        if(textHeight != Style::DefaultTextHeight())
            id += ssprintf("-h%.4g", textHeight);
        if(textAngle != 0.0)
            id += ssprintf("-a%.5g", textAngle);
        if(alignH != DRW_Text::HLeft)
            id += ssprintf("-oh%d", alignH);
        if(alignV != DRW_Text::VBaseLine)
            id += ssprintf("-ov%d", alignV);

        auto si = styles.find(id);
        if(si != styles.end()) {
            return si->second;
        }

        hStyle hs = { Style::CreateCustomStyle(/*rememberForUndo=*/false) };
        Style *s = Style::Get(hs);
        if(lw != DRW_LW_Conv::widthDefault) {
            s->widthAs = Style::UnitsAs::MM;
            s->width = width;
            s->stippleScale = 1.0 + width * 2.0;
        }
        s->name = id;
        s->stippleType = stipple;
        if(c.red != 0 || c.green != 0 || c.blue != 0) s->color = c;
        s->textHeightAs = Style::UnitsAs::MM;
        s->textHeight = textHeight;
        s->textAngle = textAngle;
        s->textOrigin = dxfAlignToOrigin(alignH, alignV);

        styles.emplace(id, hs);
        return hs;
    }

    void configureRequest(hRequest hr, hStyle hs) {
        Request *r = SK.GetRequest(hr);
        r->construction = asConstruction;
        r->style = hs;
    }

    struct VectorHash {
        size_t operator()(const Vector &v) const {
            static const size_t size = std::numeric_limits<size_t>::max() / 2 - 1;
            static const double eps = (4.0 * LENGTH_EPS);

            double x = fabs(v.x) / eps;
            double y = fabs(v.y) / eps;

            size_t xs = size_t(fmod(x, double(size)));
            size_t ys = size_t(fmod(y, double(size)));

            return ys * size + xs;
        }
    };

    struct VectorPred {
        bool operator()(Vector a, Vector b) const {
            return a.Equals(b, LENGTH_EPS);
        }
    };

    std::unordered_map<Vector, hEntity, VectorHash, VectorPred> points;

    // The requests and constraints there were before: what's made after them
    // is the drawing's.
    uint32_t lastRequest = 0, lastConstraint = 0;

    // A request's entities and parameters have its handle shifted up, so from
    // this one on they'd have the handles of constraints' parameters, and then
    // of groups' entities; and as many as one element of a drawing makes.
    static const uint32_t REQUESTS_FIT     = 0x4000;
    static const uint32_t ELEMENT_REQUESTS = 8;

    // As a rigid drawing, what's made, as numbers, for its file: put by every
    // so many requests, and taken out of the sketch, so that however much
    // there is, the requests made for it are never so many. Since nothing in
    // it is constrained, the points in one place are made one, as are the
    // normals that are the same.
    std::vector<Entity> made;
    uint32_t lastMade = 0;
    std::unordered_map<Vector, uint32_t, VectorHash, VectorPred> madePoints;
    std::map<std::array<double, 4>, uint32_t> madeNormals;
    BBox madeBox = {};
    bool madeAny = false;
    // The elements of the drawing read, and those there wasn't room for.
    unsigned elements = 0, notMade = 0;

    // Whether there's room in the sketch for the requests of an element of the
    // drawing: as a rigid drawing, made by putting by what's made so far, if
    // there isn't already; to edit, there's none once the sketch is full.
    bool roomFor() {
        elements++;
        if(SK.request.MaximumId() + ELEMENT_REQUESTS < REQUESTS_FIT) return true;
        if(fixed && SK.request.MaximumId() > lastRequest) {
            putByMade();
            if(SK.request.MaximumId() + ELEMENT_REQUESTS < REQUESTS_FIT) return true;
        }
        notMade++;
        return false;
    }

    // What's been made since the last time, put by, as numbers, under handles
    // of their own, numbered on from those put by before; and taken out of the
    // sketch.
    void putByMade() {
        std::unordered_map<uint32_t, uint32_t> as;
        auto ofDrawing = [&](const Entity &e) {
            return e.h.isFromRequest() && e.h.request().v > lastRequest;
        };
        // What each is made as: a point where one's been made already, or a
        // normal the same as one, as that one; tagged, to leave out.
        for(Entity &e : SK.entity) {
            if(!ofDrawing(e)) continue;
            e.CalculateNumerical(/*forExport=*/false);
            e.tag = 0;
            if(e.IsPoint()) {
                if(!madeAny) madeBox = BBox::From(e.actPoint, e.actPoint);
                madeBox.Include(e.actPoint);
                madeAny = true;
                auto it = madePoints.find(e.actPoint);
                if(it != madePoints.end()) {
                    as[e.h.v] = it->second;
                    e.tag = 1;
                    continue;
                }
                madePoints.emplace(e.actPoint, lastMade + 1);
            } else if(e.IsNormal()) {
                Quaternion q = e.actNormal;
                std::array<double, 4> k = { q.w, q.vx, q.vy, q.vz };
                auto it = madeNormals.find(k);
                if(it != madeNormals.end()) {
                    as[e.h.v] = it->second;
                    e.tag = 1;
                    continue;
                }
                madeNormals.emplace(k, lastMade + 1);
            }
            as[e.h.v] = ++lastMade;
        }
        // And the rest, as they refer to those, in the style of what they're
        // of, which was given it after it was made.
        auto mapped = [&](hEntity he) {
            auto it = as.find(he.v);
            return (it == as.end()) ? he : hEntity{ it->second };
        };
        for(Entity &e : SK.entity) {
            if(!ofDrawing(e) || e.tag) continue;
            Entity m = e;
            m.h = mapped(e.h);
            for(hEntity &p : m.point) p = mapped(p);
            m.normal    = mapped(m.normal);
            m.distance  = mapped(m.distance);
            m.workplane = mapped(m.workplane);
            if(Request *r = SK.request.FindByIdNoOops(e.h.request())) m.style = r->style;
            made.push_back(m);
        }
        TakeAwayImportedSince(lastRequest, lastConstraint);
    }

    void processPoint(hEntity he, bool constrain = true) {
        // Points are only found again to constrain them to meet, or for
        // dimensions, which a rigid drawing has neither of.
        if(fixed) return;
        Entity *e = SK.GetEntity(he);
        Vector pos = e->PointGetNum();
        hEntity p = findPoint(pos);
        if(p == he) return;
        if(p != Entity::NO_ENTITY) {
            if(constrain && !fixed) {
                Constraint::ConstrainCoincident(he, p);
            }
            // We don't add point because we already
            // have point in this position
            return;
        }
        points.emplace(pos, he);
    }

    hEntity findPoint(const Vector &p) {
        auto it = points.find(p);
        if(it == points.end()) return Entity::NO_ENTITY;
        return it->second;
    }

    hEntity createOrGetPoint(const Vector &p) {
        hEntity he = findPoint(p);
        if(he != Entity::NO_ENTITY) return he;

        hRequest hr = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
        he = hr.entity(0);
        SK.GetEntity(he)->PointForceTo(p);
        points.emplace(p, he);
        return he;
    }

    hEntity createLine(Vector p0, Vector p1, hStyle style, bool constrainHV = false) {
        if(p0.Equals(p1)) return Entity::NO_ENTITY;
        hRequest hr = SS.GW.AddRequest(Request::Type::LINE_SEGMENT, /*rememberForUndo=*/false);
        SK.GetEntity(hr.entity(1))->PointForceTo(p0);
        SK.GetEntity(hr.entity(2))->PointForceTo(p1);
        processPoint(hr.entity(1));
        processPoint(hr.entity(2));

        if(constrainHV && !fixed && SS.GW.LockedInWorkplane()) {
            bool hasConstraint = false;
            Constraint::Type cType;
            if(fabs(p0.x - p1.x) < LENGTH_EPS) {
                hasConstraint = true;
                cType = Constraint::Type::VERTICAL;
            } else if(fabs(p0.y - p1.y) < LENGTH_EPS) {
                hasConstraint = true;
                cType = Constraint::Type::HORIZONTAL;
            }
            if(hasConstraint) {
                Constraint::Constrain(
                    cType,
                    Entity::NO_ENTITY,
                    Entity::NO_ENTITY,
                    hr.entity(0)
                );
            }
        }

        configureRequest(hr, style);
        return hr.entity(0);
    }

    hEntity createWorkplane(const Vector &p, const Quaternion &q) {
        hRequest hr = SS.GW.AddRequest(Request::Type::WORKPLANE, /*rememberForUndo=*/false);
        SK.GetEntity(hr.entity(1))->PointForceTo(p);
        processPoint(hr.entity(1));
        SK.GetEntity(hr.entity(32))->NormalForceTo(q);
        return hr.entity(0);
    }

    hEntity findOrCreateWorkplane(const Vector &p, const Quaternion &q) {
        Vector z = q.RotationN();
        for(auto &r : SK.request) {
            if((r.type == Request::Type::WORKPLANE) && (r.group == SS.GW.activeGroup)) {
                Vector wp = SK.GetEntity(r.h.entity(1))->PointGetNum();
                Vector wz = SK.GetEntity(r.h.entity(32))->NormalN();

                if ((p.DistanceToPlane(wz, wp) < LENGTH_EPS) && z.Equals(wz)) {
                   return r.h.entity(0);
                }
            }
        }

        return createWorkplane(p, q);
    }

    static void activateWorkplane(hEntity he) {
        Group *g = SK.GetGroup(SS.GW.activeGroup);
        g->activeWorkplane = he;
    }

    hEntity createCircle(const Vector &c, const Quaternion &q, double r, hStyle style) {
        hRequest hr = SS.GW.AddRequest(Request::Type::CIRCLE, /*rememberForUndo=*/false);
        SK.GetEntity(hr.entity(1))->PointForceTo(c);
        processPoint(hr.entity(1));
        SK.GetEntity(hr.entity(32))->NormalForceTo(q);
        SK.GetEntity(hr.entity(64))->DistanceForceTo(r);
        configureRequest(hr, style);
        return hr.entity(0);
    }

    void addLayer(const DRW_Layer &data) override {
        layers.emplace(data.name, data);
    }

    void addBlock(const DRW_Block &data) override {
        readBlock = &blocks[data.name];
        readBlock->data = data;
    }

    void endBlock() override {
        readBlock = NULL;
    }

    void addPoint(const DRW_Point &data) override {
        if(data.space != DRW::ModelSpace) return;
        if(addPendingBlockEntity<DRW_Point>(data)) return;
        if(!roomFor()) return;

        hRequest hr = SS.GW.AddRequest(Request::Type::DATUM_POINT, /*rememberForUndo=*/false);
        SK.GetEntity(hr.entity(0))->PointForceTo(toVector(data.basePoint));
        processPoint(hr.entity(0));
    }

    void addLine(const DRW_Line &data) override {
        if(data.space != DRW::ModelSpace) return;
        if(addPendingBlockEntity<DRW_Line>(data)) return;
        if(!roomFor()) return;

        createLine(toVector(data.basePoint), toVector(data.secPoint), styleFor(&data),
                   /*constrainHV=*/true);
    }

    void addArc(const DRW_Arc &data) override {
        if(data.space != DRW::ModelSpace) return;
        if(addPendingBlockEntity<DRW_Arc>(data)) return;
        if(!roomFor()) return;

        double r = data.radious;
        double sa = data.staangle;
        double ea = data.endangle;
        Vector c = toVector(data.basePoint);
        Vector nz = toVector(data.extPoint);
        Quaternion q = NormalFromExtPoint(nz);

        bool planar = q.RotationN().Equals({0, 0, 1});
        bool onPlane = c.z < LENGTH_EPS;

        hEntity oldWorkplane = SS.GW.ActiveWorkplane();
        if (!planar || !onPlane) {
            activateWorkplane(findOrCreateWorkplane(c, q));
        }

        hRequest hr = SS.GW.AddRequest(Request::Type::ARC_OF_CIRCLE, /*rememberForUndo=*/false);
        Vector u = q.RotationU(), v = q.RotationV();
        Vector rvs = c.Plus(u.ScaledBy(r * cos(sa))).Plus(v.ScaledBy(r * sin(sa)));
        Vector rve = c.Plus(u.ScaledBy(r * cos(ea))).Plus(v.ScaledBy(r * sin(ea)));

        if(data.extPoint.z == -1.0) {
            c.x = -c.x;
            rvs.x = - rvs.x;
            rve.x = - rve.x;
            std::swap(rvs, rve);
        }

        blockTransformArc(&c, &rvs, &rve);

        SK.GetEntity(hr.entity(1))->PointForceTo(c);
        SK.GetEntity(hr.entity(2))->PointForceTo(rvs);
        SK.GetEntity(hr.entity(3))->PointForceTo(rve);
        processPoint(hr.entity(1));
        processPoint(hr.entity(2));
        processPoint(hr.entity(3));
        configureRequest(hr, styleFor(&data));
        activateWorkplane(oldWorkplane);
    }

    void addCircle(const DRW_Circle &data) override {
        if(data.space != DRW::ModelSpace) return;
        if(addPendingBlockEntity<DRW_Circle>(data)) return;
        if(!roomFor()) return;

        Vector nz = toVector(data.extPoint);
        Quaternion normal = NormalFromExtPoint(nz);
        createCircle(toVector(data.basePoint), normal, data.radious, styleFor(&data));
    }

    void addLWPolyline(const DRW_LWPolyline &data)  override {
        if(data.space != DRW::ModelSpace) return;
        if(addPendingBlockEntity<DRW_LWPolyline>(data)) return;

        size_t vNum = data.vertlist.size();

        // Check for closed polyline.
        if((data.flags & 1) != 1) vNum--;

        // Correct coordinate system for the case where z=-1, as described in
        // http://paulbourke.net/dataformats/dxf/dxf10.html.
        bool needSwapX = data.extPoint.z == -1.0;

        for(size_t i = 0; i < vNum; i++) {
            if(!roomFor()) continue;
            DRW_Vertex2D c0 = *data.vertlist[i];
            DRW_Vertex2D c1 = *data.vertlist[(i + 1) % data.vertlist.size()];

            if(needSwapX) {
                c0.x = -c0.x;
                c1.x = -c1.x;
                c0.bulge = -c0.bulge;
            }

            Vector p0 = {c0.x, c0.y, 0.0};
            Vector p1 = {c1.x, c1.y, 0.0};
            hStyle hs = styleFor(&data);

            if(EXACT(data.vertlist[i]->bulge == 0.0)) {
                createLine(blockTransform(p0), blockTransform(p1), hs, /*constrainHV=*/true);
            } else {
                hRequest hr = createBulge(p0, p1, c0.bulge);
                configureRequest(hr, hs);
            }
        }
    }

    void addPolyline(const DRW_Polyline &data) override {
        if(data.space != DRW::ModelSpace) return;
        if(addPendingBlockEntity<DRW_Polyline>(data)) return;

        size_t vNum = data.vertlist.size();

        // Check for closed polyline.
        if((data.flags & 1) != 1) vNum--;

        // Correct coordinate system for the case where z=-1, as described in
        // http://paulbourke.net/dataformats/dxf/dxf10.html.
        bool needSwapX = (data.extPoint.z == -1.0);

        for(size_t i = 0; i < vNum; i++) {
            if(!roomFor()) continue;
            DRW_Coord c0 = data.vertlist[i]->basePoint;
            DRW_Coord c1 = data.vertlist[(i + 1) % data.vertlist.size()]->basePoint;

            double bulge = data.vertlist[i]->bulge;
            if(needSwapX) {
                c0.x = -c0.x;
                c1.x = -c1.x;
                bulge = -bulge;
            }

            Vector p0 = {c0.x, c0.y, c0.z};
            Vector p1 = {c1.x, c1.y, c1.z};
            hStyle hs = styleFor(&data);

            if(EXACT(bulge == 0.0)) {
                createLine(blockTransform(p0), blockTransform(p1), hs, /*constrainHV=*/true);
            } else {
                hRequest hr = createBulge(p0, p1, bulge);
                configureRequest(hr, hs);
            }
        }
    }

    void addSpline(const DRW_Spline *data) override {
        if(data->space != DRW::ModelSpace) return;
        if(data->degree != 3 || !HasFourControlPoints(data)) return;
        if(addPendingBlockEntity<DRW_Spline>(*data)) return;
        if(!roomFor()) return;

        hRequest hr = SS.GW.AddRequest(Request::Type::CUBIC, /*rememberForUndo=*/false);
        for(int i = 0; i < 4; i++) {
            SK.GetEntity(hr.entity(i + 1))->PointForceTo(toVector(*data->controllist[i]));
            processPoint(hr.entity(i + 1));
        }
        configureRequest(hr, styleFor(data));
    }

    void addInsert(const DRW_Insert &data) override {
        if(data.space != DRW::ModelSpace) return;
        if(addPendingBlockEntity<DRW_Insert>(data)) return;

        // A block the file doesn't have, as some DWGs insert, is passed over.
        auto bi = blocks.find(data.name);
        if(bi == blocks.end()) {
            missingBlocks++;
            return;
        }
        Block *block = &bi->second;

        // Push transform.
        Vector x = blockX;
        Vector y = blockY;
        Vector t = blockT;

        const DRW_Insert *oldInsert = insertInsert;
        insertInsert = &data;

        if(data.extPoint.z == -1.0) invertXTransform();
        multBlockTransform(data.basePoint.x, data.basePoint.y, data.xscale, data.yscale,
                           data.angle);
        for(auto &e : block->entities) {
            addEntity(&*e);
        }

        insertInsert = oldInsert;

        // Pop transform.
        blockX = x;
        blockY = y;
        blockT = t;
    }

    void addMText(const DRW_MText &data) override {
        if(data.space != DRW::ModelSpace) return;
        if(addPendingBlockEntity<DRW_MText>(data)) return;

        DRW_MText text = data;
        text.secPoint = text.basePoint;
        addText(text);
    }

    void addText(const DRW_Text &data) override {
        if(data.space != DRW::ModelSpace) return;
        if(addPendingBlockEntity<DRW_Text>(data)) return;
        // Text is a comment, a constraint; a rigid drawing has none.
        if(fixed) return;

        Constraint c = {};
        c.group         = SS.GW.activeGroup;
        c.workplane     = SS.GW.ActiveWorkplane();
        c.type          = Constraint::Type::COMMENT;
        if(data.alignH == DRW_Text::HLeft && data.alignV == DRW_Text::VBaseLine) {
            c.disp.offset   = toVector(data.basePoint);
        } else {
            c.disp.offset   = toVector(data.secPoint);
        }
        c.comment       = data.text;
        c.disp.style    = styleFor(&data);
        Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
    }

    void addDimAlign(const DRW_DimAligned *data) override {
        if(data->space != DRW::ModelSpace) return;
        if(addPendingBlockEntity<DRW_DimAligned>(*data)) return;
        // Dimensions are constraints too.
        if(fixed || !roomFor()) return;

        Vector p0 = toVector(data->getDef1Point());
        Vector p1 = toVector(data->getDef2Point());
        Vector p2 = toVector(data->getTextPoint());
        hConstraint hc = Constraint::Constrain(
            Constraint::Type::PT_PT_DISTANCE,
            createOrGetPoint(p0),
            createOrGetPoint(p1),
            Entity::NO_ENTITY
        );

        Constraint *c = SK.GetConstraint(hc);
        if(data->hasActualMeasurement()) {
            c->valA = data->getActualMeasurement();
        } else {
            c->ModifyToSatisfy();
        }
        c->disp.offset = p2.Minus(p0.Plus(p1).ScaledBy(0.5));
    }

    void addDimLinear(const DRW_DimLinear *data) override {
        if(data->space != DRW::ModelSpace) return;
        if(addPendingBlockEntity<DRW_DimLinear>(*data)) return;
        if(fixed || !roomFor()) return;

        Vector p0 = toVector(data->getDef1Point(), /*transform=*/false);
        Vector p1 = toVector(data->getDef2Point(), /*transform=*/false);
        Vector p2 = toVector(data->getTextPoint(), /*transform=*/false);

        double angle = data->getAngle() * PI / 180.0;
        Vector dir = {cos(angle), sin(angle), 0.0};
        Vector p3 = p1.Minus(p1.ClosestPointOnLine(p2, dir)).Plus(p1);
        if(p1.Minus(p3).Magnitude() < LENGTH_EPS) {
            p3 = p0.Minus(p0.ClosestPointOnLine(p2, dir)).Plus(p1);
        }

        Vector p4 = p0.ClosestPointOnLine(p1, p3.Minus(p1)).Plus(p0).ScaledBy(0.5);

        p0 = blockTransform(p0);
        p1 = blockTransform(p1);
        p2 = blockTransform(p2);
        p3 = blockTransform(p3);
        p4 = blockTransform(p4);

        hConstraint hc = Constraint::Constrain(
            Constraint::Type::PT_LINE_DISTANCE,
            createOrGetPoint(p0),
            Entity::NO_ENTITY,
            createLine(p1, p3, invisibleStyle())
        );

        Constraint *c = SK.GetConstraint(hc);
        if(data->hasActualMeasurement()) {
            c->valA = data->getActualMeasurement();
        } else {
            c->ModifyToSatisfy();
        }
        c->disp.offset = p2.Minus(p4);
    }

    void addDimAngular(const DRW_DimAngular *data) override {
        if(data->space != DRW::ModelSpace) return;
        if(addPendingBlockEntity<DRW_DimAngular>(*data)) return;
        if(fixed || !roomFor()) return;

        Vector l0p0 = toVector(data->getFirstLine1());
        Vector l0p1 = toVector(data->getFirstLine2());
        Vector l1p0 = toVector(data->getSecondLine1());
        Vector l1p1 = toVector(data->getSecondLine2());

        hConstraint hc = Constraint::Constrain(
            Constraint::Type::ANGLE,
            Entity::NO_ENTITY,
            Entity::NO_ENTITY,
            createLine(l0p0, l0p1, invisibleStyle()),
            createLine(l1p1, l1p0, invisibleStyle()),
            /*other=*/false,
            /*other2=*/false
        );

        Constraint *c = SK.GetConstraint(hc);
        c->ModifyToSatisfy();
        if(data->hasActualMeasurement()) {
            double actual = data->getActualMeasurement() / PI * 180.0;
            if(fabs(180.0 - actual - c->valA) < fabs(actual - c->valA)) {
                c->other = true;
            }
            c->valA = actual;
        }

        bool skew = false;
        Vector pi = Vector::AtIntersectionOfLines(l0p0, l0p1, l1p0, l1p1, &skew);
        if(!skew) {
            c->disp.offset = toVector(data->getTextPoint()).Minus(pi);
        }
    }

    hConstraint createDiametric(Vector cp, Quaternion q, double r, Vector tp,
                                double actual, bool asRadius = false) {
        hEntity he = createCircle(cp, q, r, invisibleStyle());

        hConstraint hc = Constraint::Constrain(
            Constraint::Type::DIAMETER,
            Entity::NO_ENTITY,
            Entity::NO_ENTITY,
            he
        );

        Constraint *c = SK.GetConstraint(hc);
        if(actual > 0.0) {
            c->valA = asRadius ? actual * 2.0 : actual;
        } else {
            c->ModifyToSatisfy();
        }
        c->disp.offset = tp.Minus(cp);
        if(asRadius) c->other = true;
        return hc;
    }

    void addDimRadial(const DRW_DimRadial *data) override {
        if(data->space != DRW::ModelSpace) return;
        if(addPendingBlockEntity<DRW_DimRadial>(*data)) return;
        if(fixed || !roomFor()) return;

        Vector cp = toVector(data->getCenterPoint());
        Vector dp = toVector(data->getDiameterPoint());
        Vector tp = toVector(data->getTextPoint());
        double actual = -1.0;
        if(data->hasActualMeasurement()) {
            actual = data->getActualMeasurement();
        }

        Vector nz = toVector(data->getExtrusion());
        Quaternion q = NormalFromExtPoint(nz);
        createDiametric(cp, q, cp.Minus(dp).Magnitude(), tp, actual, /*asRadius=*/true);
    }

    void addDimDiametric(const DRW_DimDiametric *data) override {
        if(data->space != DRW::ModelSpace) return;
        if(addPendingBlockEntity<DRW_DimRadial>(*data)) return;
        if(fixed || !roomFor()) return;

        Vector dp1 = toVector(data->getDiameter1Point());
        Vector dp2 = toVector(data->getDiameter2Point());

        Vector cp = dp1.Plus(dp2).ScaledBy(0.5);
        Vector tp = toVector(data->getTextPoint());
        double actual = -1.0;
        if(data->hasActualMeasurement()) {
            actual = data->getActualMeasurement();
        }

        Vector nz = toVector(data->getExtrusion());
        Quaternion q = NormalFromExtPoint(nz);
        createDiametric(cp, q, cp.Minus(dp1).Magnitude(), tp, actual, /*asRadius=*/false);
    }

    void addDimAngular3P(const DRW_DimAngular3p *data) override {
        if(data->space != DRW::ModelSpace) return;
        if(addPendingBlockEntity<DRW_DimAngular3p>(*data)) return;

        DRW_DimAngular dim = *static_cast<const DRW_Dimension *>(data);
        dim.setFirstLine1(data->getVertexPoint());
        dim.setFirstLine2(data->getFirstLine());
        dim.setSecondLine1(data->getVertexPoint());
        dim.setSecondLine2(data->getSecondLine());
        addDimAngular(&dim);
    }
};

class DxfCheck3D : public DRW_Interface {
public:
    bool is3d;

    void addEntity(DRW_Entity *e) {
        switch(e->eType) {
            case DRW::POINT:
                addPoint(*static_cast<DRW_Point *>(e));
                break;
            case DRW::LINE:
                addLine(*static_cast<DRW_Line *>(e));
                break;
            case DRW::ARC:
                addArc(*static_cast<DRW_Arc *>(e));
                break;
            case DRW::CIRCLE:
                addCircle(*static_cast<DRW_Circle *>(e));
                break;
            case DRW::POLYLINE:
                addPolyline(*static_cast<DRW_Polyline *>(e));
                break;
            case DRW::LWPOLYLINE:
                addLWPolyline(*static_cast<DRW_LWPolyline *>(e));
                break;
            case DRW::SPLINE:
                addSpline(static_cast<DRW_Spline *>(e));
                break;
            case DRW::INSERT:
                addInsert(*static_cast<DRW_Insert *>(e));
                break;
            case DRW::TEXT:
                addText(*static_cast<DRW_Text *>(e));
                break;
            case DRW::MTEXT:
                addMText(*static_cast<DRW_MText *>(e));
                break;
            case DRW::DIMALIGNED:
                addDimAlign(static_cast<DRW_DimAligned *>(e));
                break;
            case DRW::DIMLINEAR:
                addDimLinear(static_cast<DRW_DimLinear *>(e));
                break;
            case DRW::DIMRADIAL:
                addDimRadial(static_cast<DRW_DimRadial *>(e));
                break;
            case DRW::DIMDIAMETRIC:
                addDimDiametric(static_cast<DRW_DimDiametric *>(e));
                break;
            case DRW::DIMANGULAR:
                addDimAngular(static_cast<DRW_DimAngular *>(e));
                break;
            default:
                break;
        }
    }

    void addPoint(const DRW_Point &data) override {
        if(data.space != DRW::ModelSpace) return;
        checkCoord(data.basePoint);
    }

    void addLine(const DRW_Line &data) override {
        if(data.space != DRW::ModelSpace) return;
        checkCoord(data.basePoint);
        checkCoord(data.secPoint);
    }

    void addArc(const DRW_Arc &data) override {
        if(data.space != DRW::ModelSpace) return;
        checkCoord(data.basePoint);
        checkExt(data.extPoint);
    }

    void addCircle(const DRW_Circle &data) override {
        if(data.space != DRW::ModelSpace) return;
        checkCoord(data.basePoint);
        checkExt(data.extPoint);
    }

    void addPolyline(const DRW_Polyline &data) override {
        if(data.space != DRW::ModelSpace) return;
        for(size_t i = 0; i < data.vertlist.size(); i++) {
            checkCoord(data.vertlist[i]->basePoint);
        }
    }

    void addSpline(const DRW_Spline *data) override {
        if(data->space != DRW::ModelSpace) return;
        if(data->degree != 3 || !HasFourControlPoints(data)) return;
        for(int i = 0; i < 4; i++) {
            checkCoord(*data->controllist[i]);
        }
    }

    void addInsert(const DRW_Insert &data) override {
        if(data.space != DRW::ModelSpace) return;
        checkCoord(data.basePoint);
    }

    void addMText(const DRW_MText &data) override {
        if(data.space != DRW::ModelSpace) return;

        DRW_MText text = data;
        text.secPoint = text.basePoint;
        addText(text);
    }

    void addText(const DRW_Text &data) override {
        if(data.space != DRW::ModelSpace) return;
        checkCoord(data.basePoint);
        checkCoord(data.secPoint);
    }

    void addDimAlign(const DRW_DimAligned *data) override {
        if(data->space != DRW::ModelSpace) return;
        checkCoord(data->getDef1Point());
        checkCoord(data->getDef2Point());
        checkCoord(data->getTextPoint());
    }

    void addDimLinear(const DRW_DimLinear *data) override {
        if(data->space != DRW::ModelSpace) return;
        checkCoord(data->getDef1Point());
        checkCoord(data->getDef2Point());
        checkCoord(data->getTextPoint());
    }

    void addDimAngular(const DRW_DimAngular *data) override {
        if(data->space != DRW::ModelSpace) return;
        checkCoord(data->getFirstLine1());
        checkCoord(data->getFirstLine2());
        checkCoord(data->getSecondLine1());
        checkCoord(data->getSecondLine2());
        checkCoord(data->getTextPoint());
    }

    void addDimRadial(const DRW_DimRadial *data) override {
        if(data->space != DRW::ModelSpace) return;
        checkCoord(data->getCenterPoint());
        checkCoord(data->getDiameterPoint());
        checkCoord(data->getTextPoint());
        checkExt(data->getExtrusion());
    }

    void addDimDiametric(const DRW_DimDiametric *data) override {
        if(data->space != DRW::ModelSpace) return;
        checkCoord(data->getDiameter1Point());
        checkCoord(data->getDiameter2Point());
        checkCoord(data->getTextPoint());
        checkExt(data->getExtrusion());
    }

    void addDimAngular3P(const DRW_DimAngular3p *data) override {
        if(data->space != DRW::ModelSpace) return;
        DRW_DimAngular dim = *static_cast<const DRW_Dimension *>(data);

        dim.setFirstLine1(data->getVertexPoint());
        dim.setFirstLine2(data->getFirstLine());
        dim.setSecondLine1(data->getVertexPoint());
        dim.setSecondLine2(data->getSecondLine());
        addDimAngular(&dim);
    }

    void checkCoord(const DRW_Coord &coord) {
        if(fabs(coord.z) > LENGTH_EPS) {
            is3d = true;
        }
    }

    void checkExt(const DRW_Coord &coord) {
        if ((fabs(coord.x) > 1/64.) || (fabs(coord.y) > 1/64.)) {
            is3d = true;
        }
    }
};

// What's read, given to both: the check for whether it's 3d, and the import.
class DxfCheckAndImport : public DRW_Interface {
public:
    DxfCheck3D *check;
    DxfImport  *import;
    DxfCheckAndImport(DxfCheck3D *c, DxfImport *i) : check(c), import(i) {}

#define BOTH(name, arg)                                                        \
    void name(arg data) override { check->name(data); import->name(data); }
    BOTH(addLayer, const DRW_Layer &)
    BOTH(addBlock, const DRW_Block &)
    BOTH(addPoint, const DRW_Point &)
    BOTH(addLine, const DRW_Line &)
    BOTH(addArc, const DRW_Arc &)
    BOTH(addCircle, const DRW_Circle &)
    BOTH(addLWPolyline, const DRW_LWPolyline &)
    BOTH(addPolyline, const DRW_Polyline &)
    BOTH(addSpline, const DRW_Spline *)
    BOTH(addInsert, const DRW_Insert &)
    BOTH(addMText, const DRW_MText &)
    BOTH(addText, const DRW_Text &)
    BOTH(addDimAlign, const DRW_DimAligned *)
    BOTH(addDimLinear, const DRW_DimLinear *)
    BOTH(addDimAngular, const DRW_DimAngular *)
    BOTH(addDimRadial, const DRW_DimRadial *)
    BOTH(addDimDiametric, const DRW_DimDiametric *)
    BOTH(addDimAngular3P, const DRW_DimAngular3p *)
#undef BOTH
    void endBlock() override {
        check->endBlock();
        import->endBlock();
    }
};

// What was imported since: the requests and constraints made, and their
// entities and parameters, whose handles any made again will have.
static void TakeAwayImportedSince(uint32_t lastRequest, uint32_t lastConstraint) {
    SK.request.ClearTags();
    for(Request &r : SK.request) r.tag = (r.h.v > lastRequest) ? 1 : 0;
    SK.request.RemoveTagged();
    SK.constraint.ClearTags();
    for(Constraint &c : SK.constraint) c.tag = (c.h.v > lastConstraint) ? 1 : 0;
    SK.constraint.RemoveTagged();
    SK.entity.ClearTags();
    for(Entity &e : SK.entity) {
        e.tag = (e.h.isFromRequest() && e.h.request().v > lastRequest) ? 1 : 0;
    }
    SK.entity.RemoveTagged();
    SK.param.ClearTags();
    for(Param &p : SK.param) {
        p.tag = (!(p.h.v & 0xc0000000) && p.h.request().v > lastRequest) ? 1 : 0;
    }
    SK.param.RemoveTagged();
}

// A workplane of a group before the given place in the order that the one
// given lies in, to hold a drawing drawn in that one in it; the latest, if
// several are; none, if none is.
static hEntity CoplanarWorkplaneBefore(hEntity wrkpl, int order) {
    Entity *w = SK.entity.FindByIdNoOops(wrkpl);
    if(!w || !w->IsWorkplane()) return Entity::NO_ENTITY;
    Vector n = w->Normal()->NormalN(), o = w->WorkplaneGetOffset();
    hEntity found = Entity::NO_ENTITY;
    int foundOrder = -1;
    for(Entity &e : SK.entity) {
        if(!e.IsWorkplane()) continue;
        Group *g = SK.group.FindByIdNoOops(e.group);
        if(!g || g->order >= order || g->order <= foundOrder) continue;
        Vector en = e.Normal()->NormalN();
        if(fabs(fabs(en.Dot(n)) - 1) > 1e-9) continue;
        if(fabs(o.Minus(e.WorkplaneGetOffset()).Dot(en)) > LENGTH_EPS) continue;
        found = e.h;
        foundOrder = g->order;
    }
    return found;
}

// What was just imported, as a rigid body: what the import made, as numbers,
// written to a file of its own beside the sketch, as a part is; and that file
// linked into a group of its own just before the active group. All of it is
// then placed by that group's position and rotation alone, from where it was
// drawn, however much of it there is; and it can be dragged, and constrained
// to what's in groups before it, as what's after can be to it. Drawn in a
// workplane, it's held in that plane, as one before it has it, by three points
// of its own, its origin and a way along each of its axes, so that it only
// slides and turns in it.
static void LinkAsRigidDrawing(const Platform::Path &filename, DxfImport *importer,
                               hEntity wrkpl) {
    hGroup active = SS.GW.activeGroup;
    importer->putByMade();
    std::vector<Entity> &entities = importer->made;
    BBox box = importer->madeBox;
    if(entities.empty()) {
        Message(_("There was nothing in the file to import."));
        return;
    }

    // Its origin, and its axes, as the workplane's, if it was drawn in one.
    Vector o = Vector::From(0, 0, 0), u = Vector::From(1, 0, 0), v = Vector::From(0, 1, 0);
    if(Entity *w = SK.entity.FindByIdNoOops(wrkpl)) {
        o = w->WorkplaneGetOffset();
        u = w->Normal()->NormalU();
        v = w->Normal()->NormalV();
    }
    Vector size = box.maxp.Minus(box.minp);
    double along = max(1.0, max(size.x, max(size.y, size.z)) / 4);
    Vector at[3] = { o, o.Plus(u.ScaledBy(along)), o.Plus(v.ScaledBy(along)) };
    // Last, so that they're the last as the file's loaded.
    for(int i = 0; i < 3; i++) {
        Entity e = {};
        e.type = Entity::Type::POINT_IN_3D;
        e.h = hEntity{ importer->lastMade + 1 + (uint32_t)i };
        e.actPoint = at[i];
        e.actVisible = true;
        entities.push_back(e);
    }

    // Beside the sketch, if it's been saved, or else the drawing; named as no
    // file there is.
    Platform::Path dir = SS.saveFile.IsEmpty() ? filename.Parent() : SS.saveFile.Parent();
    std::string stem = filename.FileStem() + " (rigid drawing)";
    Platform::Path path = dir.Join(stem + ".slvs");
    for(int k = 2; FileExists(path); k++) path = dir.Join(stem + ssprintf(" %d", k) + ".slvs");
    if(!SS.SaveEntitiesToFile(path, entities)) return;

    Group g = {};
    g.visible = true;
    g.scale = 1;
    g.color = RGBi(100, 100, 100);
    g.type = Group::Type::LINKED;
    g.meshCombine = Group::CombineAs::ASSEMBLE;
    g.linkFile = path;
    g.fixedDrawing = 1;
    g.name = filename.FileStem();
    for(char &ch : g.name) {
        if(!(isalnum((unsigned char)ch) || (unsigned char)ch >= 0x80)) ch = '-';
    }
    int order = SK.GetGroup(active)->order;
    for(hGroup h : SK.groupOrder) {
        Group *gi = SK.GetGroup(h);
        if(gi->order >= order) gi->order += 1;
    }
    g.order = order;
    SK.AddGroupAndAssignId(&g);
    hGroup hg = g.h;
    SS.ReloadAllLinked(SS.saveFile);
    // As many as there's room for the handles of, after the last group's,
    // which is far more than would ever be drawn; if not, it was said why as
    // it was loaded.
    if(SK.GetGroup(hg)->impEntity.IsEmpty()) {
        SK.group.RemoveById(hg);
        RemoveFile(path);
        SS.GenerateAll(SolveSpaceUI::Generate::ALL);
        return;
    }
    SS.GW.activeGroup = hg;
    SK.GetGroup(hg)->clean = false;
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);

    hEntity plane = CoplanarWorkplaneBefore(wrkpl, order);
    if(plane.v) {
        for(int i = 0; i < 3; i++) {
            Constraint c = {};
            c.group = hg;
            c.workplane = Entity::FREE_IN_3D;
            c.type = Constraint::Type::PT_IN_PLANE;
            c.ptA = SK.GetGroup(hg)->DrawingDatum(i);
            c.entityA = plane;
            Constraint::AddConstraint(&c, /*rememberForUndo=*/false);
        }
    } else if(wrkpl.v != Entity::FREE_IN_3D.v) {
        Message(_("No workplane before the drawing lies in its plane, to hold it there; it's "
                  "free in 3d, to constrain as a part is."));
    }
    SS.MarkGroupDirty(hg);
    SS.GenerateAll(SolveSpaceUI::Generate::ALL);
    SK.GetGroup(hg)->Activate();
    if(SS.GW.window) TextWindow::ScreenSelectGroup(0, hg.v);
}

static void
ImportDwgDxf(const Platform::Path &filename,
             const std::function<bool(const std::string &data, DRW_Interface *intf)> &read,
             bool rigid) {
    std::string fileType = ToUpper(filename.Extension());

    std::string data;
    if(!ReadFile(filename, &data)) {
        Error("Couldn't read from '%s'", filename.raw.c_str());
        return;
    }

    SS.UndoRemember();

    // In the workplane, if there's one, checking as it's read whether it's 3d,
    // so that it's read just the once, as it almost always is 2d. If it is,
    // what was made of it is taken away, and it's read again, in 3d, as
    // construction.
    uint32_t lastRequest = 0, lastConstraint = 0;
    for(const Request &r : SK.request) lastRequest = max(lastRequest, r.h.v);
    for(const Constraint &c : SK.constraint) lastConstraint = max(lastConstraint, c.h.v);
    bool inWorkplane = SS.GW.LockedInWorkplane();
    hEntity wrkpl = inWorkplane ? SS.GW.ActiveWorkplane() : Entity::FREE_IN_3D;
    DxfImport importer = {};
    importer.asConstruction = !inWorkplane;
    importer.fixed = rigid;
    importer.lastRequest = lastRequest;
    importer.lastConstraint = lastConstraint;
    importer.clearBlockTransform();
    DxfCheck3D checker = {};
    DxfCheckAndImport both(&checker, &importer);
    if(!read(data, inWorkplane ? (DRW_Interface *)&both : &importer)) {
        if(rigid) TakeAwayImportedSince(lastRequest, lastConstraint);
        Error("Corrupted %s file.", fileType.c_str());
        return;
    }
    if(inWorkplane && checker.is3d) {
        TakeAwayImportedSince(lastRequest, lastConstraint);
        Message("This %s file contains entities with non-zero Z coordinate; "
                "the entire file will be imported as construction entities in 3d.",
                fileType.c_str());
        SS.GW.SetWorkplaneFreeIn3d();
        SS.GW.EnsureValidActives();
        wrkpl = Entity::FREE_IN_3D;
        importer = {};
        importer.asConstruction = true;
        importer.fixed = rigid;
        importer.lastRequest = lastRequest;
        importer.lastConstraint = lastConstraint;
        importer.clearBlockTransform();
        if(!read(data, &importer)) {
            if(rigid) TakeAwayImportedSince(lastRequest, lastConstraint);
            Error("Corrupted %s file.", fileType.c_str());
            return;
        }
    }
    // What there wasn't room for: to edit, more than a sketch can hold; as a
    // rigid drawing, only when the sketch is that full already.
    if(importer.notMade > 0) {
        TakeAwayImportedSince(lastRequest, lastConstraint);
        if(rigid) {
            Error(_("This sketch has so many lines and curves already that there's no room "
                    "to import a drawing into it."));
        } else {
            Error(_("The drawing has %u lines, curves and points; to edit, there's room "
                    "for %u in this sketch. Import it as a rigid drawing, which can hold "
                    "many times more."),
                  importer.elements, importer.elements - importer.notMade);
        }
        return;
    }
    if(importer.unknownEntities > 0) {
        Message("%u %s entities of unknown type were ignored.",
                importer.unknownEntities, fileType.c_str());
    }
    if(importer.missingBlocks > 0) {
        Message(_("%u inserts of blocks the %s file doesn't have were ignored."),
                importer.missingBlocks, fileType.c_str());
    }
    if(rigid) LinkAsRigidDrawing(filename, &importer, wrkpl);
}

void ImportDxf(const Platform::Path &filename, bool rigid) {
    ImportDwgDxf(filename, [](const std::string &data, DRW_Interface *intf) {
        std::stringstream stream(data);
        return dxfRW().read(stream, intf, /*ext=*/true);
    }, rigid);
}

void ImportDwg(const Platform::Path &filename, bool rigid) {
    ImportDwgDxf(filename, [](const std::string &data, DRW_Interface *intf) {
        std::stringstream stream(data);
        return dwgR().read(stream, intf, /*ext=*/true);
    }, rigid);
}

}
