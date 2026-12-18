//-----------------------------------------------------------------------------
// What the program's doing just now, said along the lower edge of the
// graphics window, and not in rows that come and go in the other windows.
//-----------------------------------------------------------------------------
#include "solvespace.h"

namespace SolveSpace {

void SolveSpaceUI::SetStatus(const std::string &key, const std::string &text) {
    for(size_t i = 0; i < status.size(); i++) {
        if(status[i].key != key) continue;
        if(status[i].text == text) return;
        if(text.empty()) {
            status.erase(status.begin() + i);
        } else {
            status[i].text  = text;
            status[i].stamp = ++statusStamp;
        }
        GW.Invalidate();
        return;
    }
    if(text.empty()) return;
    status.push_back({ key, text, ++statusStamp });
    GW.Invalidate();
}

std::vector<std::string> SolveSpaceUI::StatusShown() const {
    // Of the lines set, the STATUS_SHOWN changed last; in the order they were
    // first set, so that one doesn't swap places with another as it changes.
    std::vector<size_t> pick;
    for(size_t i = 0; i < status.size(); i++) pick.push_back(i);
    std::sort(pick.begin(), pick.end(), [&](size_t a, size_t b) {
        return status[a].stamp > status[b].stamp;
    });
    if(pick.size() > STATUS_SHOWN) pick.resize(STATUS_SHOWN);
    std::sort(pick.begin(), pick.end());
    std::vector<std::string> lines;
    for(size_t i : pick) lines.push_back(status[i].text);
    return lines;
}

} // namespace SolveSpace
