#include "autonomous/auton_selector.hpp"

#include <algorithm>

namespace brain_ui {

AutonSelector::AutonSelector(const int routeCount, const int initialIndex)
    : routeCount_(std::max(0, routeCount)),
      selectedIndex_(routeCount_ == 0 ? -1 : std::clamp(initialIndex, 0, routeCount_ - 1)),
      editingAllowed_(true) {}

bool AutonSelector::select(const int index) {
    if (!editingAllowed_ || confirmed_ || index < 0 || index >= routeCount_) return false;
    selectedIndex_ = index;
    return true;
}

bool AutonSelector::toggleConfirmation() {
    if (!editingAllowed_ || selectedIndex_ < 0) return false;
    confirmed_ = !confirmed_;
    return true;
}

void AutonSelector::setEditingAllowed(const bool allowed) {
    editingAllowed_ = allowed;
}

int AutonSelector::routeCount() const { return routeCount_; }

int AutonSelector::selectedIndex() const { return selectedIndex_; }

bool AutonSelector::editingAllowed() const { return editingAllowed_; }

bool AutonSelector::isConfirmed() const { return confirmed_; }

}  // namespace brain_ui
