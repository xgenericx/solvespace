#ifndef SOLVESPACE_UTIL_H
#define SOLVESPACE_UTIL_H

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <string>

// The few floating-point equality comparisons in SolveSpace have been
// carefully considered, so we disable the -Wfloat-equal warning for them
#ifdef __clang__
#   define EXACT(expr) \
        (_Pragma("clang diagnostic push") \
         _Pragma("clang diagnostic ignored \"-Wfloat-equal\"") \
         (expr) \
         _Pragma("clang diagnostic pop"))
#else
#   define EXACT(expr) (expr)
#endif

// Debugging functions
#if defined(__GNUC__)
#define ssassert(condition, message) \
    do { \
        if(__builtin_expect((condition), true) == false) { \
            SolveSpace::AssertFailure(__FILE__, __LINE__, __func__, #condition, message); \
            __builtin_unreachable(); \
        } \
    } while(0)
#else
#define ssassert(condition, message) \
    do { \
        if((condition) == false) { \
            SolveSpace::AssertFailure(__FILE__, __LINE__, __func__, #condition, message); \
            std::abort(); \
        } \
    } while(0)
#endif

#define CO(v) (v).x, (v).y, (v).z

#define dbp SolveSpace::Platform::DebugPrint

namespace SolveSpace {

namespace Platform {

// Debug print function.
void DebugPrint(const char *fmt, ...);

} // namespace Platform

[[noreturn]]
void AssertFailure(const char *file, unsigned line, const char *function,
                   const char *condition, const char *message);

#if defined(__GNUC__)
__attribute__((__format__ (__printf__, 1, 2)))
#endif
std::string ssprintf(const char *fmt, ...);
// The same, onto the end of a string, for the formats a file's written with:
// %s, %c, %d, %x, %08x, %.20f, %20.20f, %.17g and %.12g, each written
// exactly as printf would, and much faster.
#if defined(__GNUC__)
__attribute__((__format__ (__printf__, 2, 3)))
#endif
void ssappendf(std::string *s, const char *fmt, ...);
// Numbers, so: as "%.<precision>f" and "%.<precision>g" print them.
void AppendFixed(std::string *s, double v, int precision);
void AppendGeneral(std::string *s, double v, int precision);

inline bool IsReasonable(double x) {
    return std::isnan(x) || x > 1e11 || x < -1e11;
}

inline int WRAP(int v, int n) {
    // Clamp it to the range [0, n)
    while(v >= n) v -= n;
    while(v < 0) v += n;
    return v;
}
inline double WRAP_NOT_0(double v, double n) {
    // Clamp it to the range (0, n]
    while(v > n) v -= n;
    while(v <= 0) v += n;
    return v;
}
inline double WRAP_SYMMETRIC(double v, double n) {
    // Clamp it to the range (-n/2, n/2]
    while(v >   n/2) v -= n;
    while(v <= -n/2) v += n;
    return v;
}

template<class T, size_t N>
inline constexpr size_t arraylen(const T (&)[N]) {
    return N;
}

// Something set aside, an empty one in its place, for as long as this lasts;
// put back however that ends, as by an exception.
template<class T>
class SetAside {
public:
    explicit SetAside(T &kept) : kept(kept), aside() { std::swap(aside, kept); }
    ~SetAside() { std::swap(aside, kept); }
    SetAside(const SetAside &) = delete;
    SetAside &operator=(const SetAside &) = delete;
private:
    T &kept;
    T  aside;
};

void MakeMatrix(double *mat, double a11, double a12, double a13, double a14,
                             double a21, double a22, double a23, double a24,
                             double a31, double a32, double a33, double a34,
                             double a41, double a42, double a43, double a44);
void MultMatrix(double *mata, double *matb, double *matr);

int64_t GetMilliseconds();
void Message(const char *fmt, ...);
void MessageAndRun(std::function<void()> onDismiss, const char *fmt, ...);
void Error(const char *fmt, ...);

} // namespace SolveSpace

#endif // !SOLVESPACE_UTIL_H
