// The options menu: the LEFT controller's menu button opens and closes it. It appears in front of
// the head; point either controller at a row and pull its trigger to select (thumbstick left/right
// steps a choice backwards/forwards). While it is open the app tells the Mac (frame "menu": true),
// which then leaves the arms alone.
//
// Any overlay adds entries from its init():
//
//     int p = menu::page("Assembly guide");                 // a page of its own
//     menu::link(menu::kRoot, "Assembly guide", p, 30, "assembly");   // from the root page, with its icon
//     menu::action(p, "Next step", [] { ... });
//     menu::choice(p, "Ghosts", [] { return std::string(on ? "on" : "off"); }, [](int dir) { ... });
//     menu::toggle(p, "Show labels", [] { return on; }, [](bool v) { on = v; opt::set("x.labels", v); });
//
// `order` sorts the rows of a page (lower first; ties keep the order they were added). Root rows
// in use: 10 camera views, 20-22 the cell's actions, 1000 Close. A non-root page gets a Back row.
#pragma once

#include <functional>
#include <string>

namespace menu {
constexpr int kRoot = 0;
int page(const std::string& title);
// `icon`: a name from menu_icons.h (scripts/quest_icons.py: camera views layout size distance crop
// source place parts replace reset home assembly close back), drawn left of the label; null for none.
void action(int page, const std::string& label, std::function<void()> fn, int order = 50, const char* icon = nullptr);
void choice(int page, const std::string& label, std::function<std::string()> value, std::function<void(int dir)> step,
            int order = 50, const char* icon = nullptr);
void toggle(int page, const std::string& label, std::function<bool()> get, std::function<void(bool)> set,
            int order = 50, const char* icon = nullptr);
void link(int page, const std::string& label, int target, int order = 50, const char* icon = nullptr);
void refresh();   // values changed from outside: redraw
bool is_open();
void close();
void send(const std::string& json);   // one datagram to the Mac (for actions the Mac carries out)
}  // namespace menu
