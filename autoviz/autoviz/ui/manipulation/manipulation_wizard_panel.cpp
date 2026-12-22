/******************************************************************************
 * Copyright 2026 The Openbot Authors (duyongquan)
 *****************************************************************************/

#include "autoviz/ui/manipulation/manipulation_wizard_panel.hpp"

#ifdef forever
#undef forever
#endif

#include <algorithm>
#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMetaObject>
#include <QProgressBar>
#include <QPointer>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSpinBox>
#include <QStackedWidget>
#include <QThread>
#include <QTimer>
#include <QVBoxLayout>

#include <glog/logging.h>

#include <autolink/action/client.hpp>
#include <autolink/node/node.hpp>
#include <automsgs/msgs/moveit_msgs/collision_object.pb.h>
#include <automsgs/msgs/shape_msgs/solid_primitive.pb.h>
#include <automsgs/task/common.pb.h>

#include "autoviz/common/session_config.hpp"
#include "autoviz/common/visualization_manager.hpp"
#include "autoviz/common/widget/display/status_badge.hpp"
#include "autoviz/common/widget/feedback/info_bar.hpp"
#include "autoviz/common/widget/input/segmented_control.hpp"
#include "autoviz/common/widget/layout/collapsible_panel.hpp"
#include "autoviz/plugins/displays/display.hpp"
#include "autoviz/ui/panel/dock.hpp"
#include "autoviz/ui/theme/panel.hpp"
#include "autoviz/ui/theme/style.hpp"

namespace autoviz {
namespace manipulation {
namespace {

constexpr char kDefaultAction[] = "/automanip/move";
constexpr char kDefaultFrame[] = "base_link";
constexpr char kRobotDescription[] = "/robot_description";
constexpr char kJointStates[] = "/joint_states";
constexpr char kDisplayPath[] = "/automanip/display_planned_path";

using ManipulationAction = autonomy::task::proto::ManipulationAction;
using ManipClient = autolink::action::Client<ManipulationAction>;

QFrame* MakeMetricChip(const QString& caption, QLabel** value_out,
                       QWidget* parent) {
  auto* chip = new QFrame(parent);
  chip->setObjectName(QStringLiteral("ManipulationMetricChip"));
  chip->setAttribute(Qt::WA_StyledBackground, true);
  chip->setStyleSheet(style::sheet(QStringLiteral("manipulation/metric_chip")));
  auto* layout = new QVBoxLayout(chip);
  layout->setContentsMargins(8, 6, 8, 6);
  layout->setSpacing(0);
  auto* caption_label = new QLabel(caption, chip);
  caption_label->setStyleSheet(
      style::sheet(QStringLiteral("manipulation/metric_caption")));
  auto* value = new QLabel(QStringLiteral("—"), chip);
  value->setStyleSheet(style::sheet(QStringLiteral("manipulation/metric_value")));
  value->setTextInteractionFlags(Qt::TextSelectableByMouse);
  layout->addWidget(caption_label);
  layout->addWidget(value);
  chip->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  *value_out = value;
  return chip;
}

QDoubleSpinBox* MakeSpin(QWidget* parent, double min, double max, int decimals,
                         double step, const QString& suffix, double value) {
  auto* spin = new QDoubleSpinBox(parent);
  spin->setRange(min, max);
  spin->setDecimals(decimals);
  spin->setSingleStep(step);
  spin->setSuffix(suffix);
  spin->setValue(value);
  StyleCompactSettingsField(spin);
  return spin;
}

void FillCombo(QComboBox* combo, const QStringList& items) {
  if (combo == nullptr) {
    return;
  }
  const QString current = combo->currentText();
  QSignalBlocker block(combo);
  combo->clear();
  QStringList seen;
  for (const QString& text : items) {
    if (text.isEmpty() || seen.contains(text)) {
      continue;
    }
    seen.push_back(text);
    combo->addItem(text);
  }
  if (combo->count() == 0 && !current.isEmpty()) {
    combo->addItem(current);
  }
  const int idx = combo->findText(current);
  if (idx >= 0) {
    combo->setCurrentIndex(idx);
  } else if (!current.isEmpty()) {
    combo->setEditText(current);
  }
}

QStringList ToStringList(
    const google::protobuf::RepeatedPtrField<std::string>& items) {
  QStringList out;
  out.reserve(items.size());
  for (const auto& item : items) {
    out.push_back(QString::fromStdString(item));
  }
  return out;
}

bool ChannelPresent(const std::vector<std::string>& names, const char* want) {
  const std::string slash = want;
  const std::string bare =
      slash.size() > 1 && slash.front() == '/' ? slash.substr(1) : slash;
  return std::find(names.begin(), names.end(), slash) != names.end() ||
         std::find(names.begin(), names.end(), bare) != names.end();
}

automsgs::msgs::moveit_msgs::CollisionObject MakeBox(
    const std::string& id, const std::string& frame, double x, double y,
    double z, double sx, double sy, double sz) {
  automsgs::msgs::moveit_msgs::CollisionObject obj;
  obj.set_id(id);
  obj.set_operation(automsgs::msgs::moveit_msgs::CollisionObject::ADD);
  obj.mutable_header()->set_frame_id(frame);
  auto* prim = obj.add_primitives();
  prim->set_type(automsgs::msgs::shape_msgs::SolidPrimitive::BOX);
  prim->add_dimensions(sx);
  prim->add_dimensions(sy);
  prim->add_dimensions(sz);
  auto* pose = obj.add_primitive_poses();
  pose->mutable_position()->set_x(x);
  pose->mutable_position()->set_y(y);
  pose->mutable_position()->set_z(z);
  pose->mutable_orientation()->set_w(1.0);
  *obj.mutable_pose() = *pose;
  return obj;
}

}  // namespace

struct ManipulationWizardPanel::Impl {
  std::shared_ptr<ManipClient> client;
  std::string action_name = kDefaultAction;
  std::shared_ptr<ManipClient::GoalHandle> handle;
  ManipulationAction::Result last;
  bool last_valid = false;
  bool query_in_flight = false;
  bool command_in_flight = false;
  bool have_plan = false;
  std::chrono::steady_clock::time_point last_query{};
};

ManipulationWizardPanel::ManipulationWizardPanel(
    common::VisualizationManager* manager, QWidget* parent)
    : QWidget(parent), manager_(manager), impl_(std::make_unique<Impl>()) {
  ApplyPanelShell(this);
  setObjectName(QStringLiteral("ManipulationWizardPanelContent"));
  setStyleSheet(style::sheet(QStringLiteral("manipulation/panel_root")));
  setMinimumWidth(260);
  buildUi();
  probe_timer_ = new QTimer(this);
  probe_timer_->setInterval(500);
  connect(probe_timer_, &QTimer::timeout, this,
          &ManipulationWizardPanel::onProbe);
  probe_timer_->start();
  onProbe();
}

ManipulationWizardPanel::~ManipulationWizardPanel() = default;

void ManipulationWizardPanel::installTitleBarTools(PanelDockWidget* dock) {
  dock_ = dock;
}

void ManipulationWizardPanel::buildUi() {
  auto* root = new QVBoxLayout(this);
  root->setContentsMargins(0, 0, 0, 0);
  root->setSpacing(0);

  auto* scroll = new QScrollArea(this);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  auto* content = new QWidget(scroll);
  scroll->setWidget(content);
  root->addWidget(scroll, 1);

  auto* layout = new QVBoxLayout(content);
  layout->setContentsMargins(10, 10, 10, 10);
  layout->setSpacing(10);

  auto* status = new QFrame(content);
  status->setObjectName(QStringLiteral("ManipulationStatusCard"));
  status->setAttribute(Qt::WA_StyledBackground, true);
  status->setStyleSheet(style::sheet(QStringLiteral("manipulation/status_card")));
  auto* status_layout = new QVBoxLayout(status);
  status_layout->setContentsMargins(10, 10, 10, 10);
  status_layout->setSpacing(8);

  auto* badge_row = new QHBoxLayout();
  badge_row->setSpacing(6);
  server_badge_ = new widget::StatusBadge(
      tr("Server"), widget::StatusBadge::Status::kNeutral, status);
  ready_badge_ = new widget::StatusBadge(
      tr("Ready"), widget::StatusBadge::Status::kNeutral, status);
  loopback_badge_ = new widget::StatusBadge(
      tr("Loopback"), widget::StatusBadge::Status::kNeutral, status);
  exec_badge_ = new widget::StatusBadge(tr("Idle"),
                                        widget::StatusBadge::Status::kNeutral,
                                        status);
  badge_row->addWidget(server_badge_);
  badge_row->addWidget(ready_badge_);
  badge_row->addWidget(loopback_badge_);
  badge_row->addWidget(exec_badge_);
  badge_row->addStretch(1);
  status_layout->addLayout(badge_row);

  auto* metrics = new QGridLayout();
  metrics->setHorizontalSpacing(6);
  metrics->setVerticalSpacing(6);
  metrics->addWidget(MakeMetricChip(tr("Group"), &group_chip_, status), 0, 0);
  metrics->addWidget(MakeMetricChip(tr("Planner"), &planner_chip_, status), 0,
                     1);
  metrics->addWidget(MakeMetricChip(tr("Plan"), &duration_chip_, status), 1, 0);
  metrics->addWidget(MakeMetricChip(tr("Scene"), &objects_chip_, status), 1, 1);
  status_layout->addLayout(metrics);

  progress_ = new QProgressBar(status);
  progress_->setRange(0, 100);
  progress_->setValue(0);
  progress_->setTextVisible(false);
  progress_->setFixedHeight(4);
  progress_->hide();
  status_layout->addWidget(progress_);

  note_bar_ = new widget::InfoBar(status);
  note_bar_->SetTitle(tr("Manipulation"));
  note_bar_->SetClosable(false);
  note_bar_->SetTone(style::Tone::Shell);
  note_bar_->hide();
  status_layout->addWidget(note_bar_);
  layout->addWidget(status);

  tab_segment_ = new widget::SegmentedControl(content);
  tab_segment_->SetTone(style::Tone::Frost);
  tab_segment_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  tab_segment_->AddSegment(tr("Planning"));
  tab_segment_->AddSegment(tr("Scene"));
  tab_segment_->AddSegment(tr("Context"));
  tab_segment_->SetCurrentIndex(0);
  tab_segment_->setToolTip(
      tr("MoveIt MotionPlanning tabs: query & plan, collision objects, "
         "pipeline / 3D"));
  connect(tab_segment_, &widget::SegmentedControl::CurrentIndexChanged, this,
          &ManipulationWizardPanel::onTabChanged);
  layout->addWidget(tab_segment_);

  stack_ = new QStackedWidget(content);

  auto* planning_page = new QWidget(stack_);
  auto* planning_layout = new QVBoxLayout(planning_page);
  planning_layout->setContentsMargins(0, 2, 0, 0);
  planning_layout->setSpacing(8);
  auto* query_hint = new QLabel(
      tr("Query: start is the current robot. Goal is an SRDF named state."),
      planning_page);
  StyleHintLabel(query_hint);
  query_hint->setWordWrap(true);
  planning_layout->addWidget(query_hint);

  auto* query = new QFormLayout();
  ApplyCompactForm(query);
  group_combo_ = new QComboBox(planning_page);
  group_combo_->setEditable(true);
  group_combo_->setInsertPolicy(QComboBox::NoInsert);
  group_combo_->addItem(QStringLiteral("arm"));
  StyleCompactSettingsField(group_combo_);
  goal_combo_ = new QComboBox(planning_page);
  goal_combo_->setEditable(true);
  goal_combo_->setInsertPolicy(QComboBox::NoInsert);
  goal_combo_->addItem(QStringLiteral("ready"));
  goal_combo_->addItem(QStringLiteral("home"));
  StyleCompactSettingsField(goal_combo_);
  query->addRow(MakeSettingsFormLabel(tr("Planning group"), planning_page),
                group_combo_);
  query->addRow(MakeSettingsFormLabel(tr("Goal state"), planning_page),
                goal_combo_);
  planning_layout->addLayout(query);

  joints_label_ = new QLabel(tr("Joints: —"), planning_page);
  StyleHintLabel(joints_label_);
  joints_label_->setWordWrap(true);
  planning_layout->addWidget(joints_label_);

  auto* options = new widget::CollapsiblePanel(planning_page);
  options->SetTitle(tr("Planning options"));
  options->SetTone(style::Tone::Frost);
  options->SetExpanded(false);
  options->SetAnimationEnabled(false);
  auto* options_body = new QWidget();
  auto* options_form = new QFormLayout(options_body);
  ApplyCompactForm(options_form);
  pipeline_combo_ = new QComboBox(options_body);
  pipeline_combo_->setEditable(true);
  pipeline_combo_->setInsertPolicy(QComboBox::NoInsert);
  pipeline_combo_->addItem(QStringLiteral("pilz"));
  pipeline_combo_->addItem(QStringLiteral("ompl"));
  StyleCompactSettingsField(pipeline_combo_);
  planner_combo_ = new QComboBox(options_body);
  planner_combo_->setEditable(true);
  planner_combo_->setInsertPolicy(QComboBox::NoInsert);
  for (const char* id : {"pilz_ptp", "lin", "circ", "ompl", "chomp", "stomp"}) {
    planner_combo_->addItem(QString::fromLatin1(id));
  }
  StyleCompactSettingsField(planner_combo_);
  time_spin_ = MakeSpin(options_body, 0.1, 60.0, 1, 0.5, tr(" s"), 2.0);
  attempts_spin_ = new QSpinBox(options_body);
  attempts_spin_->setRange(1, 20);
  attempts_spin_->setValue(1);
  StyleCompactSettingsField(attempts_spin_);
  vel_spin_ = MakeSpin(options_body, 0.05, 1.0, 2, 0.05, {}, 1.0);
  acc_spin_ = MakeSpin(options_body, 0.05, 1.0, 2, 0.05, {}, 1.0);
  replace_check_ = new QCheckBox(tr("Replace in-flight execution"), options_body);
  options_form->addRow(MakeSettingsFormLabel(tr("Pipeline"), options_body),
                       pipeline_combo_);
  options_form->addRow(MakeSettingsFormLabel(tr("Planner"), options_body),
                       planner_combo_);
  options_form->addRow(MakeSettingsFormLabel(tr("Planning time"), options_body),
                       time_spin_);
  options_form->addRow(MakeSettingsFormLabel(tr("Attempts"), options_body),
                       attempts_spin_);
  options_form->addRow(MakeSettingsFormLabel(tr("Velocity scale"), options_body),
                       vel_spin_);
  options_form->addRow(
      MakeSettingsFormLabel(tr("Acceleration scale"), options_body), acc_spin_);
  options_form->addRow(replace_check_);
  options->SetContentWidget(options_body);
  planning_layout->addWidget(options);
  planning_layout->addStretch(1);
  stack_->addWidget(planning_page);

  auto* scene_page = new QWidget(stack_);
  auto* scene_layout = new QVBoxLayout(scene_page);
  scene_layout->setContentsMargins(0, 2, 0, 0);
  scene_layout->setSpacing(8);
  auto* scene_title = new QLabel(tr("Collision objects"), scene_page);
  StyleSectionTitle(scene_title);
  scene_layout->addWidget(scene_title);
  object_list_ = new QListWidget(scene_page);
  object_list_->setMinimumHeight(88);
  object_list_->setAlternatingRowColors(false);
  StyleFrostedPanelList(object_list_);
  scene_layout->addWidget(object_list_, 1);
  auto* scene_form = new QFormLayout();
  ApplyCompactForm(scene_form);
  box_id_edit_ = new QLineEdit(QStringLiteral("wizard_wall"), scene_page);
  StyleCompactSettingsField(box_id_edit_);
  scene_form->addRow(MakeSettingsFormLabel(tr("ID"), scene_page), box_id_edit_);
  auto* xyz = new QHBoxLayout();
  box_x_ = MakeSpin(scene_page, -5.0, 5.0, 3, 0.05, {}, 0.50);
  box_y_ = MakeSpin(scene_page, -5.0, 5.0, 3, 0.05, {}, 0.00);
  box_z_ = MakeSpin(scene_page, -5.0, 5.0, 3, 0.05, {}, 0.10);
  xyz->addWidget(box_x_);
  xyz->addWidget(box_y_);
  xyz->addWidget(box_z_);
  scene_form->addRow(MakeSettingsFormLabel(tr("xyz"), scene_page), xyz);
  auto* size = new QHBoxLayout();
  box_sx_ = MakeSpin(scene_page, 0.01, 5.0, 3, 0.01, {}, 0.05);
  box_sy_ = MakeSpin(scene_page, 0.01, 5.0, 3, 0.01, {}, 0.20);
  box_sz_ = MakeSpin(scene_page, 0.01, 5.0, 3, 0.01, {}, 0.20);
  size->addWidget(box_sx_);
  size->addWidget(box_sy_);
  size->addWidget(box_sz_);
  scene_form->addRow(MakeSettingsFormLabel(tr("Size"), scene_page), size);
  scene_layout->addLayout(scene_form);
  auto* scene_buttons = new QHBoxLayout();
  auto* add_box = MakePrimaryActionButton(tr("Add box"), scene_page);
  auto* remove = MakeDestructiveFlatActionButton(tr("Remove"), scene_page);
  add_box->setMinimumHeight(28);
  remove->setMinimumHeight(28);
  connect(add_box, &QPushButton::clicked, this,
          &ManipulationWizardPanel::onAddBox);
  connect(remove, &QPushButton::clicked, this,
          &ManipulationWizardPanel::onRemoveObject);
  scene_buttons->addWidget(add_box, 1);
  scene_buttons->addWidget(remove);
  scene_layout->addLayout(scene_buttons);
  stack_->addWidget(scene_page);

  auto* context_page = new QWidget(stack_);
  auto* context_layout = new QVBoxLayout(context_page);
  context_layout->setContentsMargins(0, 2, 0, 0);
  context_layout->setSpacing(8);
  auto* context_form = new QFormLayout();
  ApplyCompactForm(context_form);
  action_edit_ =
      new QLineEdit(QString::fromLatin1(kDefaultAction), context_page);
  StyleCompactSettingsField(action_edit_);
  frame_edit_ = new QLineEdit(QString::fromLatin1(kDefaultFrame), context_page);
  StyleCompactSettingsField(frame_edit_);
  context_form->addRow(MakeSettingsFormLabel(tr("Action"), context_page),
                       action_edit_);
  context_form->addRow(MakeSettingsFormLabel(tr("Fixed frame"), context_page),
                       frame_edit_);
  context_layout->addLayout(context_form);
  auto* apply = MakeFlatActionButton(tr("Apply 3D setup"), context_page);
  apply->setMinimumHeight(28);
  apply->setToolTip(
      tr("Set the fixed frame and add a RobotModel display on "
         "/robot_description + /joint_states"));
  connect(apply, &QPushButton::clicked, this,
          &ManipulationWizardPanel::onApplyView);
  context_layout->addWidget(apply);
  view_detail_ = new QLabel(
      tr("Planned path is JointTrajectory on %1. Arm pose follows "
         "/joint_states, not a nav Path display.")
          .arg(QString::fromLatin1(kDisplayPath)),
      context_page);
  StyleHintLabel(view_detail_);
  view_detail_->setWordWrap(true);
  context_layout->addWidget(view_detail_);
  auto* refresh = MakeFlatActionButton(tr("Refresh status"), context_page);
  refresh->setMinimumHeight(28);
  connect(refresh, &QPushButton::clicked, this,
          [this]() { queryStatus(true); });
  context_layout->addWidget(refresh);
  context_layout->addStretch(1);
  stack_->addWidget(context_page);

  layout->addWidget(stack_, 1);

  auto* footer = new QFrame(this);
  footer->setObjectName(QStringLiteral("ManipulationFooter"));
  footer->setAttribute(Qt::WA_StyledBackground, true);
  footer->setStyleSheet(style::sheet(QStringLiteral("manipulation/footer")));
  auto* footer_grid = new QGridLayout(footer);
  footer_grid->setContentsMargins(10, 8, 10, 10);
  footer_grid->setHorizontalSpacing(8);
  footer_grid->setVerticalSpacing(8);
  plan_button_ = MakeFlatActionButton(tr("Plan"), footer);
  execute_button_ = MakeFlatActionButton(tr("Execute"), footer);
  plan_exec_button_ = MakePrimaryActionButton(tr("Plan & Execute"), footer);
  stop_button_ = MakeDestructiveFlatActionButton(tr("Stop"), footer);
  for (QPushButton* button :
       {plan_button_, execute_button_, plan_exec_button_, stop_button_}) {
    button->setMinimumHeight(32);
  }
  plan_button_->setToolTip(tr("Plan to the goal named state (no motion)"));
  execute_button_->setToolTip(
      tr("Plan and execute the current goal (MoveIt Execute)"));
  plan_exec_button_->setToolTip(tr("Plan to the named state and execute"));
  stop_button_->setToolTip(
      tr("Cancel motion. Commands stop; this is not a certified e-stop."));
  execute_button_->setEnabled(false);
  connect(plan_button_, &QPushButton::clicked, this,
          &ManipulationWizardPanel::onPlan);
  connect(execute_button_, &QPushButton::clicked, this,
          &ManipulationWizardPanel::onExecute);
  connect(plan_exec_button_, &QPushButton::clicked, this,
          &ManipulationWizardPanel::onPlanAndExecute);
  connect(stop_button_, &QPushButton::clicked, this,
          &ManipulationWizardPanel::onStop);
  footer_grid->addWidget(plan_button_, 0, 0);
  footer_grid->addWidget(execute_button_, 0, 1);
  footer_grid->addWidget(plan_exec_button_, 1, 0);
  footer_grid->addWidget(stop_button_, 1, 1);
  root->addWidget(footer);
}

void ManipulationWizardPanel::onTabChanged(int index) {
  if (stack_ != nullptr) {
    stack_->setCurrentIndex(std::clamp(index, 0, stack_->count() - 1));
  }
}

void ManipulationWizardPanel::ensureClient() {
  if (manager_ == nullptr) {
    return;
  }
  auto node = manager_->autolinkNode();
  if (!node) {
    return;
  }
  const std::string name = action_edit_ != nullptr
                               ? action_edit_->text().trimmed().toStdString()
                               : std::string(kDefaultAction);
  if (name.empty()) {
    return;
  }
  if (!impl_->client || impl_->action_name != name) {
    impl_->action_name = name;
    impl_->handle.reset();
    impl_->client = std::make_shared<ManipClient>(node, name);
  }
}

void ManipulationWizardPanel::setBusy(bool busy) {
  impl_->command_in_flight = busy;
  const bool enable = !busy;
  if (plan_button_ != nullptr) {
    plan_button_->setEnabled(enable);
    plan_exec_button_->setEnabled(enable);
    execute_button_->setEnabled(enable && impl_->have_plan);
  }
}

void ManipulationWizardPanel::setNote(const QString& text, bool error) {
  if (note_bar_ == nullptr) {
    return;
  }
  if (text.isEmpty()) {
    note_bar_->hide();
    return;
  }
  note_bar_->SetLevel(error ? widget::FeedbackLevel::kError
                            : widget::FeedbackLevel::kInformation);
  note_bar_->SetMessage(text);
  note_bar_->show();
}

void ManipulationWizardPanel::runOnUi(std::function<void()> fn) {
  if (!fn) {
    return;
  }
  if (QThread::currentThread() == thread()) {
    fn();
    return;
  }
  QPointer<ManipulationWizardPanel> guard(this);
  QMetaObject::invokeMethod(
      this,
      [guard, fn = std::move(fn)]() {
        if (!guard) {
          return;
        }
        fn();
      },
      Qt::QueuedConnection);
}

void ManipulationWizardPanel::onProbe() {
  ensureClient();
  const bool ready =
      impl_->client && impl_->client->ActionServerIsReady();
  server_badge_->SetStatus(ready ? widget::StatusBadge::Status::kSuccess
                                 : widget::StatusBadge::Status::kNeutral);
  server_badge_->setToolTip(
      ready ? tr("Action server is ready")
            : tr("Waiting for %1").arg(action_edit_->text()));
  if (!ready) {
    ready_badge_->SetStatus(widget::StatusBadge::Status::kNeutral);
    loopback_badge_->SetStatus(widget::StatusBadge::Status::kNeutral);
    exec_badge_->SetText(tr("Idle"));
    exec_badge_->SetStatus(widget::StatusBadge::Status::kNeutral);
    setNote(tr("Waiting for %1").arg(action_edit_->text()), false);
    return;
  }
  if (!impl_->command_in_flight) {
    queryStatus(false);
  }
}

void ManipulationWizardPanel::queryStatus(bool force) {
  ensureClient();
  if (!impl_->client || !impl_->client->ActionServerIsReady()) {
    return;
  }
  if (impl_->command_in_flight && !force) {
    return;
  }
  const auto now = std::chrono::steady_clock::now();
  if (!force && impl_->query_in_flight) {
    return;
  }
  if (!force && impl_->last_query.time_since_epoch().count() != 0 &&
      now - impl_->last_query < std::chrono::seconds(2)) {
    return;
  }
  impl_->query_in_flight = true;
  impl_->last_query = now;
  ManipulationAction::Goal goal;
  goal.set_capability("query_status");
  sendGoal(std::move(goal));
}

void ManipulationWizardPanel::applyStatusResult() {
  if (!impl_->last_valid) {
    return;
  }
  const auto& r = impl_->last;
  ready_badge_->SetStatus(r.ready() ? widget::StatusBadge::Status::kSuccess
                                    : widget::StatusBadge::Status::kWarning);
  ready_badge_->setToolTip(r.ready() ? tr("Joints are fresh")
                                     : tr("Joints stale — execute will fail"));
  loopback_badge_->SetStatus(r.loopback()
                                 ? widget::StatusBadge::Status::kInformation
                                 : widget::StatusBadge::Status::kNeutral);
  if (r.executing()) {
    exec_badge_->SetText(tr("Exec"));
    exec_badge_->SetStatus(widget::StatusBadge::Status::kWarning);
  } else {
    exec_badge_->SetText(tr("Idle"));
    exec_badge_->SetStatus(widget::StatusBadge::Status::kSuccess);
  }
  group_chip_->setText(r.group().empty() ? QStringLiteral("—")
                                         : QString::fromStdString(r.group()));
  planner_chip_->setText(r.planner_id().empty()
                             ? QStringLiteral("—")
                             : QString::fromStdString(r.planner_id()));
  if (r.last_plan_duration_seconds() > 0.0) {
    duration_chip_->setText(
        QStringLiteral("%1 s").arg(r.last_plan_duration_seconds(), 0, 'f', 2));
  }
  objects_chip_->setText(QString::number(r.object_ids_size()));

  if (r.named_states_size() > 0) {
    FillCombo(goal_combo_, ToStringList(r.named_states()));
  }
  if (r.pipelines_size() > 0) {
    FillCombo(pipeline_combo_, ToStringList(r.pipelines()));
  }
  if (!r.group().empty()) {
    const QString group = QString::fromStdString(r.group());
    if (group_combo_->findText(group) < 0) {
      group_combo_->addItem(group);
    }
    const int idx = group_combo_->findText(group);
    if (idx >= 0) {
      QSignalBlocker block(group_combo_);
      group_combo_->setCurrentIndex(idx);
    }
  }
  if (!r.planner_id().empty() &&
      planner_combo_->findText(QString::fromStdString(r.planner_id())) < 0) {
    planner_combo_->addItem(QString::fromStdString(r.planner_id()));
  }

  {
    QSignalBlocker block(object_list_);
    object_list_->clear();
    for (const auto& id : r.object_ids()) {
      object_list_->addItem(QString::fromStdString(id));
    }
  }

  if (r.joints().name_size() > 0) {
    QStringList parts;
    const int n = std::min(r.joints().name_size(), r.joints().position_size());
    for (int i = 0; i < n && i < 6; ++i) {
      parts.push_back(QStringLiteral("%1=%2")
                          .arg(QString::fromStdString(r.joints().name(i)),
                               QString::number(r.joints().position(i), 'f', 2)));
    }
    joints_label_->setText(tr("Start (current): %1").arg(parts.join(QStringLiteral("  "))));
  }

  if (!r.error().empty()) {
    setNote(QString::fromStdString(r.error()), true);
  } else if (r.ready()) {
    setNote(r.loopback() ? tr("Ready (loopback)") : tr("Ready"), false);
  } else {
    setNote(tr("Server up; joints not ready"), true);
  }
}

void ManipulationWizardPanel::fillPlanGoal(ManipulationAction::Goal* goal,
                                           bool execute) const {
  if (goal == nullptr) {
    return;
  }
  const QString named = goal_combo_->currentText().trimmed();
  goal->set_named_state(named.toStdString());
  goal->set_group(group_combo_->currentText().trimmed().toStdString());
  goal->set_planner(planner_combo_->currentText().trimmed().toStdString());
  goal->set_execute(execute);
  goal->set_replace_execution(replace_check_->isChecked());
  auto* motion = goal->mutable_motion_plan();
  motion->set_group_name(goal->group());
  motion->set_planner_id(goal->planner());
  motion->set_pipeline_id(
      pipeline_combo_->currentText().trimmed().toStdString());
  motion->set_allowed_planning_time(time_spin_->value());
  motion->set_num_planning_attempts(attempts_spin_->value());
  motion->set_max_velocity_scaling_factor(vel_spin_->value());
  motion->set_max_acceleration_scaling_factor(acc_spin_->value());
}

void ManipulationWizardPanel::sendGoal(ManipulationAction::Goal goal) {
  ensureClient();
  if (!impl_->client || !impl_->client->ActionServerIsReady()) {
    setNote(tr("Action server is not ready"), true);
    impl_->query_in_flight = false;
    impl_->command_in_flight = false;
    return;
  }
  const bool is_query = goal.capability() == "query_status";
  if (!is_query) {
    setBusy(true);
    progress_->setValue(5);
    progress_->show();
  }
  ManipClient::SendGoalOptions options;
  options.feedback_callback =
      [this](std::shared_ptr<ManipClient::GoalHandle>,
             std::shared_ptr<const ManipulationAction::Feedback> feedback) {
        if (!feedback) {
          return;
        }
        const bool executing = feedback->executing();
        const QString phase = QString::fromStdString(feedback->phase());
        const int progress = static_cast<int>(feedback->progress() * 100.0f);
        runOnUi([this, executing, phase, progress]() {
          exec_badge_->SetText(executing ? tr("Exec") : (phase.isEmpty()
                                                             ? tr("Plan")
                                                             : phase));
          exec_badge_->SetStatus(widget::StatusBadge::Status::kWarning);
          progress_->setValue(std::clamp(progress, 0, 100));
          progress_->show();
          if (!phase.isEmpty()) {
            setNote(phase, false);
          }
        });
      };
  options.result_callback = [this, is_query](
                                const ManipClient::WrappedResult& wrapped) {
    runOnUi([this, is_query, wrapped]() {
      impl_->handle.reset();
      impl_->query_in_flight = false;
      if (!is_query) {
        setBusy(false);
        progress_->setValue(wrapped.result && wrapped.result->error().empty()
                                ? 100
                                : 0);
        if (!wrapped.result || !wrapped.result->executing()) {
          progress_->hide();
        }
      }
      if (!wrapped.result) {
        if (!is_query) {
          setNote(tr("Empty result"), true);
        }
        return;
      }
      impl_->last = *wrapped.result;
      impl_->last_valid = true;
      applyStatusResult();
      if (is_query) {
        return;
      }
      const bool ok = wrapped.result->error().empty();
      if (ok && !wrapped.result->motion_stopped()) {
        impl_->have_plan = true;
        execute_button_->setEnabled(!impl_->command_in_flight);
      }
      QString text;
      if (!ok) {
        text = QString::fromStdString(wrapped.result->error());
        if (!wrapped.result->detail().empty()) {
          text += QStringLiteral(" · ") +
                  QString::fromStdString(wrapped.result->detail());
        }
        setNote(text, true);
      } else if (wrapped.result->motion_stopped()) {
        setNote(tr("Commands stopped (not e-stop)"), false);
      } else {
        setNote(tr("Succeeded"), false);
      }
    });
  };
  options.goal_response_callback =
      [this, is_query](std::shared_ptr<ManipClient::GoalHandle> handle) {
        runOnUi([this, is_query, handle]() {
          impl_->handle = handle;
          if (!handle && !is_query) {
            setBusy(false);
            progress_->hide();
            setNote(tr("Goal was rejected"), true);
          }
        });
      };
  impl_->client->AsyncSendGoal(goal, options);
}

void ManipulationWizardPanel::onApplyView() { applyViewDisplays(); }

void ManipulationWizardPanel::applyViewDisplays() {
  if (manager_ == nullptr) {
    return;
  }
  const std::string frame = frame_edit_->text().trimmed().toStdString();
  if (!frame.empty()) {
    manager_->setFixedFrame(frame);
  }
  bool have_robot = false;
  for (const display::Display* display : manager_->displays()) {
    if (display != nullptr && display->typeId() == "RobotModel" &&
        (display->name() == "Arm" || display->channel() == kJointStates)) {
      have_robot = true;
      break;
    }
  }
  if (!have_robot) {
    common::DisplayConfig config;
    config.type = "RobotModel";
    config.name = "Arm";
    config.channel = kJointStates;
    config.enabled = true;
    config.properties["description_source"] = "Topic";
    config.properties["description_channel"] = kRobotDescription;
    config.properties["visual_enabled"] = "true";
    config.properties["collision_enabled"] = "true";
    manager_->addDisplay(config);
  }
  const auto names = manager_->channelNames();
  const bool joints = ChannelPresent(names, kJointStates);
  const bool urdf = ChannelPresent(names, kRobotDescription);
  view_detail_->setText(
      tr("Fixed frame %1. RobotModel %2. Joints %3. Path topic %4 is "
         "JointTrajectory.")
          .arg(QString::fromStdString(manager_->fixedFrame()),
               urdf ? tr("description seen") : tr("waiting for URDF"),
               joints ? tr("seen") : tr("waiting"),
               QString::fromLatin1(kDisplayPath)));
}

void ManipulationWizardPanel::onPlan() {
  ManipulationAction::Goal goal;
  fillPlanGoal(&goal, false);
  if (goal.named_state().empty()) {
    setNote(tr("Pick a goal named state"), true);
    return;
  }
  sendGoal(std::move(goal));
}

void ManipulationWizardPanel::onExecute() { onPlanAndExecute(); }

void ManipulationWizardPanel::onPlanAndExecute() {
  ManipulationAction::Goal goal;
  fillPlanGoal(&goal, true);
  if (goal.named_state().empty()) {
    setNote(tr("Pick a goal named state"), true);
    return;
  }
  sendGoal(std::move(goal));
}

void ManipulationWizardPanel::onStop() {
  ManipulationAction::Goal goal;
  goal.set_cmd(::autonomy::task::proto::CANCEL);
  sendGoal(std::move(goal));
}

void ManipulationWizardPanel::onAddBox() {
  const std::string id = box_id_edit_->text().trimmed().toStdString();
  if (id.empty()) {
    setNote(tr("Box id is empty"), true);
    return;
  }
  ManipulationAction::Goal goal;
  *goal.mutable_collision_object() = MakeBox(
      id, frame_edit_->text().trimmed().toStdString(), box_x_->value(),
      box_y_->value(), box_z_->value(), box_sx_->value(), box_sy_->value(),
      box_sz_->value());
  sendGoal(std::move(goal));
}

void ManipulationWizardPanel::onRemoveObject() {
  QString id = box_id_edit_->text().trimmed();
  if (object_list_->currentItem() != nullptr) {
    id = object_list_->currentItem()->text();
  }
  if (id.isEmpty()) {
    setNote(tr("Select an object to remove"), true);
    return;
  }
  ManipulationAction::Goal goal;
  auto* object = goal.mutable_collision_object();
  object->set_id(id.toStdString());
  object->set_operation(automsgs::msgs::moveit_msgs::CollisionObject::REMOVE);
  sendGoal(std::move(goal));
}

}  // namespace manipulation
}  // namespace autoviz
