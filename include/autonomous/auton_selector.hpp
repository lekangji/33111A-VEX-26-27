#pragma once

namespace brain_ui {

class AutonSelector {
  public:
    AutonSelector(int routeCount, int initialIndex);

    bool select(int index);
    bool confirm();
    void setEditingAllowed(bool allowed);

    int routeCount() const;
    int selectedIndex() const;
    int confirmedIndex() const;
    bool editingAllowed() const;
    bool hasPendingSelection() const;

  private:
    int routeCount_;
    int selectedIndex_;
    int confirmedIndex_;
    bool editingAllowed_;
};

}  // namespace brain_ui
