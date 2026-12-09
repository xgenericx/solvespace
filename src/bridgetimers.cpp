//-----------------------------------------------------------------------------
// The bridge: timers, headless. See developer_docs/bridge-protocol.md.
//-----------------------------------------------------------------------------
#include <chrono>
#include <thread>
#include "solvespace.h"
#include "bridge.h"

namespace SolveSpace {
namespace ForTool {

// What's scheduled, done as it comes due, until nothing's due soon, or for
// as long as was asked.
bool VerbSettle(const Args &args, std::string *result, std::string *why) {
    const int64_t SOON = 50, MOST = 600000;
    int64_t most = 5000;
    if(args.size() == 1) {
        char *end;
        most = strtoll(args[0].c_str(), &end, 10);
        if(*end != '\0' || args[0].empty() || most < 0) most = -1;
    }
    if(args.size() > 1 || most < 0) {
        *why = "settle [<ms>]";
        return false;
    }
    most = std::min(most, MOST);
    int64_t started = GetMilliseconds();
    bool settled = false;
    for(;;) {
        Platform::RunDueTimers();
        int64_t next = Platform::MillisecondsTillNextTimer();
        if(next < 0 || next > SOON) {
            settled = true;
            break;
        }
        int64_t left = most - (GetMilliseconds() - started);
        if(left <= 0) break;
        if(next > 0) std::this_thread::sleep_for(std::chrono::milliseconds(std::min(next, left)));
    }
    *result = Object()
        .Add("settled", Boolean(settled))
        .Add("ms", Number((double)(GetMilliseconds() - started)))
        .Done();
    return true;
}

const Verb timersList[] = {
    { "settle",          true,  true,  VerbSettle },
};
const Verbs timersVerbs = { timersList, sizeof(timersList) / sizeof(timersList[0]) };

}
}
