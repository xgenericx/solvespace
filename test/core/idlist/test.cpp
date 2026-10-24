#include <map>
#include <random>
#include "solvespace.h"

#include "harness.h"

// What an IdList holds: a handle, a tag, and something to tell them apart by.
struct hItem {
    uint32_t v;
};

struct Item {
    hItem   h;
    int     tag;
    int     value;
    bool    cleared;

    void Clear() { cleared = true; }
};

typedef IdList<Item, hItem> ItemList;

static void AddItem(ItemList *list, uint32_t v, int value) {
    Item it = {};
    it.h.v  = v;
    it.value = value;
    list->Add(&it);
}

// The handles in the list, in its order, as text.
static std::string Handles(ItemList *list) {
    std::string s;
    for(Item &it : *list) s += ssprintf("%s%u", s.empty() ? "" : " ", it.h.v);
    return s;
}

TEST_CASE(add_keeps_order) {
    ItemList list = {};
    for(uint32_t v : { 5, 1, 9, 3, 7 }) AddItem(&list, v, (int)(10 * v));
    CHECK_EQ_STR(Handles(&list), "1 3 5 7 9");
    CHECK_TRUE(list.n == 5);
    for(Item &it : list) CHECK_TRUE(it.value == (int)(10 * it.h.v));
    CHECK_TRUE(list.FindByIdNoOops(hItem{ 4 }) == nullptr);
    CHECK_TRUE(list.FindByIdNoOops(hItem{ 10 }) == nullptr);
    CHECK_TRUE(list.FindById(hItem{ 7 })->value == 70);
    CHECK_TRUE(list.MaximumId() == 9);
    list.Clear();
}

TEST_CASE(remove_by_id) {
    ItemList list = {};
    for(uint32_t v = 1; v <= 6; v++) AddItem(&list, v, (int)v);
    // The others keep their tags, which only RemoveTagged looks at.
    list.FindById(hItem{ 2 })->tag = 1;
    Item *was = list.FindById(hItem{ 4 });
    list.RemoveById(hItem{ 4 });
    CHECK_TRUE(was->cleared);
    CHECK_EQ_STR(Handles(&list), "1 2 3 5 6");
    CHECK_TRUE(list.n == 5);
    CHECK_TRUE(list.FindByIdNoOops(hItem{ 4 }) == nullptr);
    CHECK_TRUE(list.FindById(hItem{ 2 })->tag == 1);
    list.RemoveById(hItem{ 1 });
    list.RemoveById(hItem{ 6 });
    CHECK_EQ_STR(Handles(&list), "2 3 5");
    // What was taken away is used again, the last first, wherever the new
    // element goes in the order.
    AddItem(&list, 4, 44);
    CHECK_TRUE(list.FindById(hItem{ 4 }) == was - 3 + 5);
    CHECK_EQ_STR(Handles(&list), "2 3 4 5");
    list.Clear();
}

TEST_CASE(remove_tagged_then_reuse) {
    ItemList list = {};
    for(uint32_t v = 1; v <= 8; v++) AddItem(&list, v, (int)v);
    Item *first = list.FindById(hItem{ 1 });
    list.ClearTags();
    for(uint32_t v : { 2, 5, 6 }) list.Tag(hItem{ v }, 1);
    list.RemoveTagged();
    CHECK_EQ_STR(Handles(&list), "1 3 4 7 8");
    CHECK_TRUE(list.n == 5);
    // They're freed in the list's order, so used again backwards from that.
    AddItem(&list, 20, 20);
    AddItem(&list, 0, 0);
    AddItem(&list, 10, 10);
    CHECK_TRUE(list.FindById(hItem{ 20 }) == first + 5);
    CHECK_TRUE(list.FindById(hItem{ 0 }) == first + 4);
    CHECK_TRUE(list.FindById(hItem{ 10 }) == first + 1);
    // And with none left to use again, new ones are added after.
    AddItem(&list, 9, 9);
    CHECK_EQ_STR(Handles(&list), "0 1 3 4 7 8 9 10 20");
    for(Item &it : list) CHECK_TRUE(it.value == (int)it.h.v && !it.cleared);
    list.Clear();
}

// Many adds and removes in no order, the list checked against a map that
// does the same.
TEST_CASE(random_against_map) {
    std::mt19937 rng(1234);
    ItemList list = {};
    std::map<uint32_t, int> ref;
    for(int step = 0; step < 20000; step++) {
        uint32_t v = rng() % 500 + 1;
        int what = (int)(rng() % 10);
        if(what < 5) {
            if(ref.count(v)) continue;
            int value = (int)rng();
            AddItem(&list, v, value);
            ref[v] = value;
        } else if(what < 8) {
            if(!ref.count(v)) continue;
            list.RemoveById(hItem{ v });
            ref.erase(v);
        } else if(what == 8) {
            // Take away about one in five.
            list.ClearTags();
            for(Item &it : list) it.tag = (rng() % 5 == 0);
            for(Item &it : list) if(it.tag) ref.erase(it.h.v);
            list.RemoveTagged();
        } else {
            Item *it = list.FindByIdNoOops(hItem{ v });
            CHECK_TRUE((it != nullptr) == (ref.count(v) != 0));
            if(it) CHECK_TRUE(it->value == ref[v]);
        }
        if(step % 97 != 0) continue;
        CHECK_TRUE(list.n == (int)ref.size());
        auto r = ref.begin();
        for(Item &it : list) {
            CHECK_TRUE(r != ref.end() && it.h.v == r->first && it.value == r->second);
            ++r;
        }
    }
    list.Clear();
}
