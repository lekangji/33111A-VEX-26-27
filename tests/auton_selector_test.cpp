#include "autonomous/auton_selector.hpp"

#include <cassert>

int main() {
    using brain_ui::AutonSelector;

    AutonSelector model(6, 3);
    assert(model.selectedIndex() == 3);
    assert(!model.isConfirmed());
    assert(model.editingAllowed());

    assert(model.select(1));
    assert(model.selectedIndex() == 1);

    assert(!model.select(-1));
    assert(!model.select(6));
    assert(model.selectedIndex() == 1);

    model.setEditingAllowed(false);
    assert(!model.editingAllowed());
    assert(model.selectedIndex() == 1);
    assert(!model.isConfirmed());
    assert(!model.select(2));
    assert(!model.toggleConfirmation());

    model.setEditingAllowed(true);
    assert(model.toggleConfirmation());
    assert(model.isConfirmed());
    assert(!model.select(4));
    assert(model.selectedIndex() == 1);

    model.setEditingAllowed(false);
    assert(!model.toggleConfirmation());
    model.setEditingAllowed(true);
    assert(model.isConfirmed());
    assert(!model.select(2));
    assert(model.toggleConfirmation());
    assert(!model.isConfirmed());
    assert(model.selectedIndex() == 1);
    assert(model.select(2));
    assert(model.selectedIndex() == 2);

    AutonSelector clamped(3, 99);
    assert(clamped.selectedIndex() == 2);

    AutonSelector empty(0, 0);
    assert(empty.selectedIndex() == -1);
    assert(!empty.select(0));
    assert(!empty.toggleConfirmation());
}
