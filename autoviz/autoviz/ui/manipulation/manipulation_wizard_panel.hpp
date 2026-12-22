/******************************************************************************
 * Copyright 2026 The Openbot Authors (duyongquan)
 *****************************************************************************/

/**
 * @file manipulation_wizard_panel.hpp
 * @brief Dockable MotionPlanning-style automanip panel (Planning / Scene /
 *        Context).
 */

#pragma once

#include <functional>
#include <memory>

#include <QPointer>
#include <QString>
#include <QWidget>

#include <automsgs/task/manipulation.pb.h>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QListWidget;
class QProgressBar;
class QPushButton;
class QSpinBox;
class QStackedWidget;
class QTimer;

namespace autoviz {

class PanelDockWidget;

namespace common {
class VisualizationManager;
}

namespace widget {
class CollapsiblePanel;
class InfoBar;
class SegmentedControl;
class StatusBadge;
}

namespace manipulation {

/**
 * @class ManipulationWizardPanel
 * @brief Operator surface aligned with the MoveIt2 RViz MotionPlanning plugin.
 *
 * Tabs: Planning (query + Plan / Execute), Scene (collision objects),
 * Context (pipeline / 3D). Footer: Plan, Execute, Plan & Execute, Stop.
 */
class ManipulationWizardPanel : public QWidget {
  Q_OBJECT

 public:
  explicit ManipulationWizardPanel(common::VisualizationManager* manager,
                                   QWidget* parent = nullptr);
  ~ManipulationWizardPanel() override;

  void installTitleBarTools(PanelDockWidget* dock);

 private slots:
  void onTabChanged(int index);
  void onProbe();
  void onApplyView();
  void onPlan();
  void onExecute();
  void onPlanAndExecute();
  void onStop();
  void onAddBox();
  void onRemoveObject();

 private:
  struct Impl;

  void buildUi();
  void ensureClient();
  void fillPlanGoal(autonomy::task::proto::ManipulationAction::Goal* goal,
                    bool execute) const;
  void sendGoal(autonomy::task::proto::ManipulationAction::Goal goal);
  void queryStatus(bool force);
  void applyStatusResult();
  void applyViewDisplays();
  void setBusy(bool busy);
  void setNote(const QString& text, bool error);
  void runOnUi(std::function<void()> fn);

  common::VisualizationManager* manager_ = nullptr;
  QPointer<PanelDockWidget> dock_;
  std::unique_ptr<Impl> impl_;

  widget::StatusBadge* server_badge_ = nullptr;
  widget::StatusBadge* ready_badge_ = nullptr;
  widget::StatusBadge* loopback_badge_ = nullptr;
  widget::StatusBadge* exec_badge_ = nullptr;
  QLabel* group_chip_ = nullptr;
  QLabel* planner_chip_ = nullptr;
  QLabel* duration_chip_ = nullptr;
  QLabel* objects_chip_ = nullptr;
  QProgressBar* progress_ = nullptr;
  widget::InfoBar* note_bar_ = nullptr;
  widget::SegmentedControl* tab_segment_ = nullptr;
  QStackedWidget* stack_ = nullptr;

  QComboBox* group_combo_ = nullptr;
  QComboBox* goal_combo_ = nullptr;
  QComboBox* pipeline_combo_ = nullptr;
  QComboBox* planner_combo_ = nullptr;
  QDoubleSpinBox* time_spin_ = nullptr;
  QSpinBox* attempts_spin_ = nullptr;
  QDoubleSpinBox* vel_spin_ = nullptr;
  QDoubleSpinBox* acc_spin_ = nullptr;
  QCheckBox* replace_check_ = nullptr;
  QLabel* joints_label_ = nullptr;

  QListWidget* object_list_ = nullptr;
  QLineEdit* box_id_edit_ = nullptr;
  QDoubleSpinBox* box_x_ = nullptr;
  QDoubleSpinBox* box_y_ = nullptr;
  QDoubleSpinBox* box_z_ = nullptr;
  QDoubleSpinBox* box_sx_ = nullptr;
  QDoubleSpinBox* box_sy_ = nullptr;
  QDoubleSpinBox* box_sz_ = nullptr;

  QLineEdit* action_edit_ = nullptr;
  QLineEdit* frame_edit_ = nullptr;
  QLabel* view_detail_ = nullptr;

  QPushButton* plan_button_ = nullptr;
  QPushButton* execute_button_ = nullptr;
  QPushButton* plan_exec_button_ = nullptr;
  QPushButton* stop_button_ = nullptr;
  QTimer* probe_timer_ = nullptr;
};

}  // namespace manipulation
}  // namespace autoviz
