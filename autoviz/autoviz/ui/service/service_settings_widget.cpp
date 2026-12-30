/******************************************************************************
 * Copyright 2026 The Openbot Authors (duyongquan)
 *****************************************************************************/

#include "autoviz/ui/service/service_settings_widget.hpp"

#include <algorithm>
#include <QColorDialog>
#include <QComboBox>
#include <QFormLayout>
#include <QLineEdit>
#include <QPushButton>
#include <QSpinBox>
#include <QVBoxLayout>

#include "autoviz/ui/theme/panel.hpp"

namespace autoviz {
namespace service_panel {

ServiceSettingsWidget::ServiceSettingsWidget(QWidget* parent)
    : config_(DefaultServiceCallPanelConfig()), QWidget(parent) {
  ApplyCompactSettingsShell(this);
  auto* outer = new QVBoxLayout(this);
  outer->setContentsMargins(PanelSettingsLayout::OuterMargin(), PanelSettingsLayout::OuterMargin(),
                            PanelSettingsLayout::OuterMargin(), PanelSettingsLayout::OuterMargin());
  outer->setSpacing(PanelSettingsLayout::OuterSpacing());
  outer->setAlignment(Qt::AlignTop);

  auto* general_body = new QWidget(this);
  auto* general_form = new QFormLayout(general_body);
  ApplyCompactForm(general_form);
  title_edit_ = new QLineEdit(config_.title, general_body);
  timeout_spin_ = new QSpinBox(general_body);
  timeout_spin_->setRange(1, 300);
  timeout_spin_->setValue(config_.timeout_sec);
  layout_combo_ = new QComboBox(general_body);
  layout_combo_->addItem(tr("Vertical"), true);
  layout_combo_->addItem(tr("Horizontal"), false);
  general_form->addRow(tr("Title"), title_edit_);
  general_form->addRow(tr("Timeout (s)"), timeout_spin_);
  general_form->addRow(tr("Layout"), layout_combo_);
  outer->addWidget(
      MakeCollapsibleSection(this, tr("General"), general_body, true));

  auto* button_body = new QWidget(this);
  auto* form = new QFormLayout(button_body);
  ApplyCompactForm(form);
  button_label_edit_ = new QLineEdit(config_.button_label, button_body);
  button_tooltip_edit_ = new QLineEdit(config_.button_tooltip, button_body);
  button_color_button_ = new QPushButton(button_body);
  button_color_button_->setCursor(Qt::PointingHandCursor);
  UpdateColorButton(button_color_button_,
                    config_.button_color.isValid() ? config_.button_color
                                                   : QColor(70, 120, 200));
  form->addRow(tr("Label"), button_label_edit_);
  form->addRow(tr("Tooltip"), button_tooltip_edit_);
  form->addRow(tr("Color"), button_color_button_);
  outer->addWidget(
      MakeCollapsibleSection(this, tr("Call button"), button_body, true));
  outer->addStretch();

  connect(title_edit_, &QLineEdit::textChanged, this,
          &ServiceSettingsWidget::emitConfigChanged);
  connect(timeout_spin_, qOverload<int>(&QSpinBox::valueChanged), this,
          &ServiceSettingsWidget::emitConfigChanged);
  connect(layout_combo_, qOverload<int>(&QComboBox::currentIndexChanged), this,
          &ServiceSettingsWidget::emitConfigChanged);
  connect(button_label_edit_, &QLineEdit::textChanged, this,
          &ServiceSettingsWidget::emitConfigChanged);
  connect(button_tooltip_edit_, &QLineEdit::textChanged, this,
          &ServiceSettingsWidget::emitConfigChanged);
  connect(button_color_button_, &QPushButton::clicked, this,
          &ServiceSettingsWidget::pickButtonColor);

  setConfig(config_);
}

ServiceCallPanelConfig ServiceSettingsWidget::config() const {
  ServiceCallPanelConfig out = config_;
  out.title = title_edit_->text().trimmed();
  out.timeout_sec = timeout_spin_->value();
  out.vertical_layout = layout_combo_->currentData().toBool();
  out.button_label = button_label_edit_->text().trimmed();
  out.button_tooltip = button_tooltip_edit_->text().trimmed();
  return out;
}

void ServiceSettingsWidget::setConfig(const ServiceCallPanelConfig& config) {
  config_ = config;
  title_edit_->setText(config_.title);
  timeout_spin_->setValue(std::max(1, config_.timeout_sec));
  const int layout_index = layout_combo_->findData(config_.vertical_layout);
  if (layout_index >= 0) {
    layout_combo_->setCurrentIndex(layout_index);
  }
  button_label_edit_->setText(config_.button_label);
  button_tooltip_edit_->setText(config_.button_tooltip);
  UpdateColorButton(button_color_button_,
                    config_.button_color.isValid() ? config_.button_color
                                                   : QColor(70, 120, 200));
}

void ServiceSettingsWidget::pickButtonColor() {
  const QColor chosen = QColorDialog::getColor(
      config_.button_color.isValid() ? config_.button_color : QColor(70, 120, 200),
      this, tr("Call button color"));
  if (!chosen.isValid()) {
    return;
  }
  config_.button_color = chosen;
  UpdateColorButton(button_color_button_, chosen);
  emitConfigChanged();
}

void ServiceSettingsWidget::emitConfigChanged() { emit configChanged(); }

}  // namespace service_panel
}  // namespace autoviz
