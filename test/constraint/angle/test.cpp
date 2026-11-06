#include "solvespace.h"
#include "harness.h"

TEST_CASE(normal_roundtrip) {
    CHECK_LOAD("normal.slvs");
    CHECK_RENDER("normal.png");
    CHECK_SAVE("normal.slvs");
}

TEST_CASE(normal_migrate_from_v20) {
    CHECK_LOAD("normal_v20.slvs");
    CHECK_SAVE("normal.slvs");
}

TEST_CASE(normal_migrate_from_v22) {
    CHECK_LOAD("normal_v22.slvs");
    CHECK_SAVE("normal.slvs");
}

TEST_CASE(free_in_3d_roundtrip) {
    CHECK_LOAD("free_in_3d.slvs");
    CHECK_RENDER("free_in_3d.png");
    CHECK_SAVE("free_in_3d.slvs");
}

TEST_CASE(free_in_3d_migrate_from_v20) {
    CHECK_LOAD("free_in_3d_v20.slvs");
    CHECK_SAVE("free_in_3d.slvs");
}

TEST_CASE(free_in_3d_migrate_from_v22) {
    CHECK_LOAD("free_in_3d_v22.slvs");
    CHECK_SAVE("free_in_3d.slvs");
}

TEST_CASE(reference_roundtrip) {
    CHECK_LOAD("reference.slvs");
    CHECK_RENDER("reference.png");
    CHECK_SAVE("reference.slvs");
}

TEST_CASE(reference_migrate_from_v20) {
    CHECK_LOAD("reference_v20.slvs");
    CHECK_SAVE("reference.slvs");
}

TEST_CASE(reference_migrate_from_v22) {
    CHECK_LOAD("reference_v22.slvs");
    CHECK_SAVE("reference.slvs");
}

TEST_CASE(reference_free_in_3d_roundtrip) {
    CHECK_LOAD("reference_free_in_3d.slvs");
    CHECK_RENDER("reference_free_in_3d.png");
    CHECK_SAVE("reference_free_in_3d.slvs");
}

TEST_CASE(reference_free_in_3d_migrate_from_v20) {
    CHECK_LOAD("reference_free_in_3d_v20.slvs");
    CHECK_SAVE("reference_free_in_3d.slvs");
}

TEST_CASE(reference_free_in_3d_migrate_from_v22) {
    CHECK_LOAD("reference_free_in_3d_v22.slvs");
    CHECK_SAVE("reference_free_in_3d.slvs");
}

TEST_CASE(skew_render) {
    CHECK_LOAD("skew.slvs");
    CHECK_RENDER("skew.png");
}

// Measured between two lines parallel, or parallel the other way, an angle is
// 0 or 180, wherever they point; not, rounded a little past either end, not a
// number at all, which a pose taught then kept, and the moves, walked a bit
// at a time, could never tell were the same as before. Nor along a line of no
// length, which leaves it as it was.
TEST_CASE(reference_between_parallel_lines) {
    CHECK_LOAD("reference.slvs");
    std::vector<hConstraint> angles;
    for(const Constraint &c : SK.constraint) {
        if(c.type == Constraint::Type::ANGLE) angles.push_back(c.h);
    }
    CHECK_TRUE(angles.size() == 2);
    Constraint *first = SK.GetConstraint(angles[0]);
    hEntity a0 = SK.GetEntity(first->entityA)->point[0], a1 = SK.GetEntity(first->entityA)->point[1],
            b0 = SK.GetEntity(first->entityB)->point[0], b1 = SK.GetEntity(first->entityB)->point[1];
    int pastAnEnd = 0, tried = 0;
    for(int i = 1; i <= 300; i++) {
        double t = i * 0.0317, length = 1 + i * 0.13;
        Vector d = Vector::From(cos(t), sin(t), 0);
        for(double way : { 1.0, -1.0 }) {
            SK.GetEntity(a0)->PointForceTo(Vector::From(0, 0, 0));
            SK.GetEntity(a1)->PointForceTo(d.ScaledBy(3.7));
            SK.GetEntity(b0)->PointForceTo(Vector::From(1, 2, 0));
            SK.GetEntity(b1)->PointForceTo(Vector::From(1, 2, 0).Plus(d.ScaledBy(way * length)));
            for(hConstraint hc : angles) {
                Constraint *c = SK.GetConstraint(hc);
                Vector a = SK.GetEntity(c->entityA)->VectorGetNum(),
                       b = SK.GetEntity(c->entityB)->VectorGetNum();
                if(c->other) a = a.ScaledBy(-1);
                double cosine = a.Dot(b) / (a.Magnitude() * b.Magnitude());
                if(fabs(cosine) > 1) pastAnEnd++;
                c->ModifyToSatisfy();
                tried++;
                CHECK_TRUE(std::isfinite(c->valA));
                CHECK_TRUE(fabs(c->valA) < 1e-5 || fabs(c->valA - 180) < 1e-5);
            }
        }
    }
    // Some of them were rounded past an end, or this tried nothing.
    CHECK_TRUE(pastAnEnd > 0 && tried == 1200);

    // A line of no length: as it was.
    SK.GetEntity(a1)->PointForceTo(Vector::From(0, 0, 0));
    Constraint *c = SK.GetConstraint(angles[0]);
    c->valA = 42;
    c->ModifyToSatisfy();
    CHECK_TRUE(c->valA == 42);
}

// A value within rounding of a whole number of degrees is shown as that,
// whichever side of it it's on; and 0 as 0.
TEST_CASE(label_of_whole_degrees) {
    int decimals = SS.afterDecimalDegree;
    SS.afterDecimalDegree = 2;
    CHECK_TRUE(SS.DegreeToString(90) == "90");
    CHECK_TRUE(SS.DegreeToString(90 + 1e-12) == "90");
    CHECK_TRUE(SS.DegreeToString(90 - 1e-12) == "90");
    CHECK_TRUE(SS.DegreeToString(-40 + 1e-12) == "-40");
    CHECK_TRUE(SS.DegreeToString(-40 - 1e-12) == "-40");
    CHECK_TRUE(SS.DegreeToString(-1e-12) == "0");
    CHECK_TRUE(SS.DegreeToString(45.5) == "45.50");
    CHECK_TRUE(SS.DegreeToString(89.999) == "90.00");
    SS.afterDecimalDegree = decimals;
}
