#include "autonomous/auton_selector.hpp"

#include <algorithm>

namespace brain_ui {

AutonSelector::AutonSelector(const int routeCount, const int initialIndex)
    : routeCount_(std::max(0, routeCount)),
      selectedIndex_(routeCount_ == 0 ? -1 : std::clamp(initialIndex, 0, routeCount_ - 1)),
      confirmedIndex_(selectedIndex_),
      editingAllowed_(true) {}

bool AutonSelector::select(const int index) {
    if (!editingAllowed_ || index < 0 || index >= routeCount_) return false;
    selectedIndex_ = index;
    return true;
}

bool AutonSelector::confirm() {
    if (!editingAllowed_ || selectedIndex_ < 0 || selectedIndex_ >= routeCount_) return false;
    confirmedIndex_ = selectedIndex_;
    return true;
}

void AutonSelector::setEditingAllowed(const bool allowed) {
    editingAllowed_ = allowed;
    if (!allowed) selectedIndex_ = confirmedIndex_;
}

int AutonSelector::routeCount() const { return routeCount_; }

int AutonSelector::selectedIndex() const { return selectedIndex_; }

int AutonSelector::confirmedIndex() const { return confirmedIndex_; }

bool AutonSelector::editingAllowed() const { return editingAllowed_; }

bool AutonSelector::hasPendingSelection() const { return selectedIndex_ != confirmedIndex_; }

}  // namespace brain_ui
