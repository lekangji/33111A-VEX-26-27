#include "autonomous/auton_selector.hpp"

#include <cassert>

int main() {
    using brain_ui::AutonSelector;

    AutonSelector model(6, 3);
    assert(model.confirmedIndex() == 3);
    assert(model.selectedIndex() == 3);
    assert(!model.hasPendingSelection());
    assert(model.editingAllowed());

    assert(model.select(1));
    assert(model.selectedIndex() == 1);
    assert(model.confirmedIndex() == 3);
    assert(model.hasPendingSelection());

    assert(model.confirm());
    assert(model.confirmedIndex() == 1);
    assert(!model.hasPendingSelection());

    assert(!model.select(-1));
    assert(!model.select(6));
    assert(model.selectedIndex() == 1);

    assert(model.select(4));
    model.setEditingAllowed(false);
    assert(!model.editingAllowed());
    assert(model.selectedIndex() == 1);
    assert(model.confirmedIndex() == 1);
    assert(!model.hasPendingSelection());
    assert(!model.select(2));
    assert(!model.confirm());

    model.setEditingAllowed(true);
    assert(model.select(2));
    assert(model.confirm());
    assert(model.confirmedIndex() == 2);

    AutonSelector clamped(3, 99);
    assert(clamped.confirmedIndex() == 2);

    AutonSelector empty(0, 0);
    assert(empty.confirmedIndex() == -1);
    assert(empty.selectedIndex() == -1);
    assert(!empty.select(0));
    assert(!empty.confirm());
}
