#pragma once

namespace brain_ui {

class AutonSelector {
  public:
    AutonSelector(int routeCount, int initialIndex);

    bool select(int index);
    bool toggleConfirmation();
    void setEditingAllowed(bool allowed);

    int routeCount() const;
    int selectedIndex() const;
    bool editingAllowed() const;
    bool isConfirmed() const;

  private:
    int routeCount_;
    int selectedIndex_;
    bool confirmed_ = false;
    bool editingAllowed_;
};

}  // namespace brain_ui
